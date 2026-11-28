#include "gait_estimator.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define EXO_GAIT_PHASE_MAX 0.999999f

static bool config_is_valid(const exo_gait_estimator_config_t *config) {
    return config != NULL && isfinite(config->filter_alpha) && config->filter_alpha > 0.0f &&
           config->filter_alpha <= 1.0f && isfinite(config->trend_velocity_threshold_deg_s) &&
           config->trend_velocity_threshold_deg_s > 0.0f &&
           isfinite(config->motion_velocity_threshold_deg_s) &&
           config->motion_velocity_threshold_deg_s > 0.0f &&
           isfinite(config->minimum_excursion_deg) && config->minimum_excursion_deg > 0.0f &&
           isfinite(config->minimum_period_s) && isfinite(config->maximum_period_s) &&
           config->minimum_period_s > 0.0f && config->maximum_period_s > config->minimum_period_s &&
           config->maximum_period_s <= 10.0f && isfinite(config->minimum_event_interval_s) &&
           config->minimum_event_interval_s > 0.0f &&
           config->minimum_event_interval_s < config->minimum_period_s &&
           isfinite(config->period_ewma_alpha) && config->period_ewma_alpha > 0.0f &&
           config->period_ewma_alpha <= 1.0f && isfinite(config->unstable_period_fraction) &&
           config->unstable_period_fraction > 0.0f && config->unstable_period_fraction <= 1.0f &&
           isfinite(config->bilateral_period_tolerance_fraction) &&
           config->bilateral_period_tolerance_fraction > 0.0f &&
           config->bilateral_period_tolerance_fraction <= 1.0f &&
           isfinite(config->minimum_bilateral_phase_separation) &&
           config->minimum_bilateral_phase_separation > 0.0f &&
           config->minimum_bilateral_phase_separation < 0.5f && config->standing_timeout_us > 0U &&
           config->standing_timeout_us <= 60000000U &&
           config->phase_timeout_margin_us <= 10000000U && config->lock_period_count > 0U;
}

static uint32_t next_nonzero(uint32_t value) {
    ++value;
    return value == 0U ? 1U : value;
}

/* 清除某侧所有周期历史；滤波器也清空，避免旧零位污染新坐标系。 */
static void clear_side(exo_gait_side_state_t *side) { memset(side, 0, sizeof(*side)); }

/* 进入稳定站立时保留当前位置滤波值，但丢弃所有“上一周期”记忆。 */
static void clear_side_cycle_history(exo_gait_side_state_t *side) {
    const bool filter_initialized = side->filter_initialized;
    const float position = side->filtered_position_deg;
    const float velocity = side->filtered_velocity_deg_s;
    const float raw_position = side->previous_position_deg;
    const uint64_t source_timestamp_us = side->last_source_timestamp_us;
    const uint32_t source_feedback_count = side->last_source_feedback_count;
    clear_side(side);
    side->filter_initialized = filter_initialized;
    side->filtered_position_deg = position;
    side->filtered_velocity_deg_s = velocity;
    side->interval_min_deg = position;
    side->interval_max_deg = position;
    side->previous_position_deg = raw_position;
    side->interval_min_us = side->interval_max_us = (int64_t)source_timestamp_us;
    side->last_source_timestamp_us = source_timestamp_us;
    side->last_source_feedback_count = source_feedback_count;
}

bool exo_gait_estimator_init(exo_gait_estimator_t *estimator,
                             const exo_gait_estimator_config_t *config) {
    if (estimator == NULL || !config_is_valid(config)) {
        return false;
    }
    memset(estimator, 0, sizeof(*estimator));
    estimator->config = *config;
    estimator->state = EXO_GAIT_STATE_RESET;
    estimator->initialized = true;
    return true;
}

void exo_gait_estimator_reset(exo_gait_estimator_t *estimator, uint32_t source_reset_epoch) {
    if (estimator == NULL || !estimator->initialized) {
        return;
    }
    const exo_gait_estimator_config_t config = estimator->config;
    const uint32_t output_sequence = estimator->output_sequence;
    memset(estimator, 0, sizeof(*estimator));
    estimator->config = config;
    estimator->output_sequence = output_sequence;
    estimator->last_reset_epoch = source_reset_epoch;
    estimator->state = EXO_GAIT_STATE_RESET;
    estimator->initialized = true;
}

static void initialize_output(const exo_gait_estimator_t *estimator,
                              const exo_sensor_snapshot_t *snapshot,
                              exo_gait_estimate_t *estimate) {
    memset(estimate, 0, sizeof(*estimate));
    estimate->estimator_id = EXO_GAIT_ESTIMATOR_HIP_EVENT_TBE;
    estimate->state = estimator->state;
    estimate->phase_origin = EXO_GAIT_PHASE_ORIGIN_INITIAL_CONTACT_ESTIMATE;
    estimate->quality_flags = EXO_GAIT_QUALITY_CONTACT_INFERRED;
    estimate->sequence = estimator->output_sequence;
    estimate->source_snapshot_sequence = snapshot->sequence;
    estimate->timestamp_us = snapshot->captured_us;
    estimate->source_reset_epoch = snapshot->reset_epoch;
}

/*
 * 根据速度滞环更新运动方向：速度位于 +/-threshold 中间时保持旧方向，这样噪声在
 * 零附近来回抖动不会重复制造极值事件。
 */
static int8_t trend_from_velocity(float velocity_deg_s, float threshold, int8_t previous) {
    if (velocity_deg_s >= threshold) {
        return 1;
    }
    if (velocity_deg_s <= -threshold) {
        return -1;
    }
    return previous;
}

typedef struct {
    uint16_t event_flags;
    uint32_t quality_flags;
    bool motion_detected;
} side_update_result_t;

/* Phase-quality estimate for telemetry only; product torque does not use the score. */
static float unit(float x) { return fmaxf(0, fminf(1, x)); }
static float smooth(float x) {
    x = unit(x);
    return x * x * (3 - 2 * x);
}
static float stop_seconds(const exo_gait_side_state_t *s) {
    return s->period_s > 0 ? fmaxf(.3f, fminf(1.f, .6f * s->period_s)) : .6f;
}
static bool moving_recently(const exo_gait_side_state_t *s, int64_t now) {
    return s->last_motion_us > 0 && now >= s->last_motion_us &&
           (float)(now - s->last_motion_us) * 1e-6f < stop_seconds(s);
}
static void observe_period(exo_gait_side_state_t *s, const exo_gait_estimator_config_t *c,
                           float period, bool origin, side_update_result_t *result) {
    float reference = s->period_s; /* Prediction BEFORE this event updates it. */
    float error = reference > 0 ? fabsf(period - reference) / reference : 0;
    /* Both same-kind event intervals update the period predictor. A plausible
     * cadence change updates timing quality once, without erasing readiness. */
    bool unstable = error > c->unstable_period_fraction;
    if (unstable) {
        result->quality_flags |= EXO_GAIT_QUALITY_PERIOD_UNSTABLE;
    }
    /* Cadence adaptation is not loss of already acquired cycle evidence. */
    if (origin && s->accepted_period_count < UINT8_MAX)
        s->accepted_period_count++;
    s->last_period_error_fraction += c->period_ewma_alpha *
        (error - s->last_period_error_fraction);
    float alpha = unstable ? fmaxf(.6f, c->period_ewma_alpha) : c->period_ewma_alpha;
    s->period_s = s->period_s > 0 ? s->period_s + alpha * (period - s->period_s) : period;
    /* Keep a provisional phase through a plausible cadence change. Timing
     * quality follows the residual; acquired cycle evidence is retained until
     * a real timeout, stop or invalid input clears it. */
    s->phase_ready = true;
}
static side_update_result_t update_side(exo_gait_side_state_t *s,
                                        const exo_gait_estimator_config_t *c,
                                        const exo_sensor_joint_snapshot_t *joint,
                                        uint32_t period_flag) {
    side_update_result_t result = {0};
    float q = joint->joint_sample.position_deg;
    uint64_t source = joint->source_timestamp_us;
    if (s->filter_initialized && source <= s->last_source_timestamp_us) {
        result.motion_detected =
            fabsf(s->filtered_velocity_deg_s) >= c->motion_velocity_threshold_deg_s;
        return result;
    }
    int64_t now = (int64_t)source;
    float dt =
        s->last_source_timestamp_us ? (float)(source - s->last_source_timestamp_us) * 1e-6f : .01f;
    if (!s->filter_initialized) {
        s->filter_initialized = true;
        s->filtered_position_deg = q;
        s->previous_position_deg = q;
        s->interval_min_deg = s->interval_max_deg = q;
        s->interval_min_us = s->interval_max_us = now;
        s->last_source_timestamp_us = source;
        s->last_source_feedback_count = joint->source_feedback_count;
        return result;
    }
    /* Match the old filter at 100 Hz, preserve its time constant for async or
     * downsampled input. Angle displacement, not reported velocity alone,
     * supplies motion evidence. No stale-frame refiltering. */
    float tau = .01f * (1 - c->filter_alpha) / c->filter_alpha;
    float alpha = dt / (tau + dt), derived = (q - s->previous_position_deg) / dt;
    s->previous_position_deg = q;
    s->filtered_position_deg += alpha * (q - s->filtered_position_deg);
    s->filtered_velocity_deg_s += alpha * (derived - s->filtered_velocity_deg_s);
    s->last_source_timestamp_us = source;
    s->last_source_feedback_count = joint->source_feedback_count;
    result.motion_detected =
        fabsf(s->filtered_velocity_deg_s) >= c->motion_velocity_threshold_deg_s;
    if (result.motion_detected)
        s->last_motion_us = now;
    if (q < s->interval_min_deg) {
        s->interval_min_deg = q;
        s->interval_min_us = now;
    }
    if (q > s->interval_max_deg) {
        s->interval_max_deg = q;
        s->interval_max_us = now;
    }
    int8_t trend = trend_from_velocity(s->filtered_velocity_deg_s,
                                       c->trend_velocity_threshold_deg_s, s->trend);
    if (s->trend == 0) {
        s->trend = trend;
        return result;
    }
    if (trend == s->trend)
        return result;
    float excursion = s->interval_max_deg - s->interval_min_deg;
    float reversal = s->trend > 0 ? s->interval_max_deg - q : q - s->interval_min_deg;
    if (excursion < c->minimum_excursion_deg ||
        reversal < fmaxf(.75f, fminf(2, .15f * c->minimum_excursion_deg)))
        return result;
    bool flex = s->trend > 0;
    int64_t event = flex ? s->interval_max_us : s->interval_min_us;
    /* Even a rejected cadence event is an observed direction change.
     * Consume its extrema before debounce: retaining an old, deeper trough
     * can otherwise keep its timestamp inside the refractory interval for
     * every later stride, permanently starving just this leg of events. */
    s->trend = trend;
    s->interval_min_deg = s->interval_max_deg = q;
    s->interval_min_us = s->interval_max_us = now;
    if (s->last_event_us &&
        event - s->last_event_us < (int64_t)(c->minimum_event_interval_s * 1e6f))
        return result;
    float period =
        flex ? (s->last_origin_us > 0 ? (float)(event - s->last_origin_us) * 1e-6f : 0)
             : (s->last_extension_us > 0 ? (float)(event - s->last_extension_us) * 1e-6f : 0);
    /* A rebound must not replace the previous full-stride anchor. */
    bool short_period = period > 0 && (period < c->minimum_period_s ||
                                       (s->period_s > 0 && period < .55f * s->period_s));
    if (short_period) {
        result.quality_flags |= period_flag;
        return result;
    }
    result.event_flags = flex ? EXO_GAIT_EVENT_HIP_FLEXION_PEAK : EXO_GAIT_EVENT_HIP_EXTENSION_PEAK;
    s->last_event_us = event;
    s->last_excursion_deg = excursion;
    if (period >= c->minimum_period_s && period <= c->maximum_period_s)
        observe_period(s, c, period, flex, &result);
    else if (period > c->maximum_period_s) {
        result.quality_flags |= period_flag;
        s->period_s = 0;
        s->accepted_period_count = 0;
        s->phase_ready = false;
    }
    if (flex) {
        s->last_origin_us = event;
        if (s->phase_ready)
            result.event_flags |= EXO_GAIT_EVENT_PHASE_WRAP;
    } else
        s->last_extension_us = event;
    return result;
}
/* Reference is the measured peak timestamp, not its later confirmation time.
 * A late event never causes a free-running wrap. Within an anchored cycle the
 * displayed phase is monotonic, even while period estimates adapt. */
static bool side_phase(exo_gait_side_state_t *s, const exo_gait_estimator_config_t *c, int64_t now,
                       float *phase, uint32_t *quality, uint32_t timeout) {
    *phase = 0;
    if (!s->phase_ready || s->period_s <= 0 || s->last_origin_us <= 0 || now < s->last_origin_us)
        return false;
    float elapsed = (float)(now - s->last_origin_us) * 1e-6f;
    if (s->output_origin_us != s->last_origin_us) {
        s->output_origin_us = s->last_origin_us;
        s->output_period_s = s->period_s;
        s->last_output_phase = 0;
    }
    /* A peak is confirmed only after reversal. Allow bounded cadence jitter
     * and confirmation delay; never invent another cycle or extend a deadline
     * using mid-cycle period updates. Hard stale-input/stop guards still apply. */
    const float grace = fminf(c->phase_timeout_margin_us * 1e-6f,
                              .25f * s->output_period_s);
    if (elapsed >= s->output_period_s + grace) {
        *quality |= timeout;
        s->accepted_period_count = 0; /* Actual tracking loss requires reacquisition. */
        return false;
    }
    if (!moving_recently(s, now)) {
        *quality |= EXO_GAIT_QUALITY_LOW_MOTION;
        s->accepted_period_count = 0;
        return false;
    }
    float current = elapsed / s->output_period_s;
    /* Identity through 90%, then a continuous monotone tail below 100%.
     * This is an uncertain late-cycle prediction, not a measured contact. */
    if (current > .9f) current = 1.f - .1f * expf(-10.f * (current - .9f));
    current = fminf(EXO_GAIT_PHASE_MAX, current);
    if (s->output_origin_us == s->last_origin_us)
        current = fmaxf(current, s->last_output_phase);
    s->output_origin_us = s->last_origin_us;
    s->last_output_phase = current;
    *phase = current;
    return true;
}
/* Pure timing quality. Amplitude, motion and source validity have their own
 * gates/gains; never multiply their penalties into this score again.
 * 5% good / configured 35% bad are engineering thresholds, not calibration. */
static float side_confidence(const exo_gait_side_state_t *s, const exo_gait_estimator_config_t *c,
                             bool valid, int64_t now, exo_gait_side_diagnostic_t *d) {
    d->origin_timestamp_us = s->last_origin_us;
    d->excursion_deg = s->last_excursion_deg;
    d->accepted_period_count = s->accepted_period_count;
    d->prediction_error = s->last_period_error_fraction;
    d->period_s = s->output_period_s;
    d->event_age_s = s->last_origin_us > 0 ? (float)(now-s->last_origin_us)*1e-6f : 0;
    if (!valid) return 0;
    float good = fminf(.05f, .25f*c->unstable_period_fraction);
    d->prediction_quality = 1-smooth((d->prediction_error-good)/
                                    (c->unstable_period_fraction-good));
    float grace = fminf(c->phase_timeout_margin_us*1e-6f, .25f*s->output_period_s);
    d->waiting_quality = 1-smooth((d->event_age_s-s->output_period_s)/fmaxf(.001f,grace));
    return fminf(d->prediction_quality, d->waiting_quality);
}
static bool input_valid(const exo_sensor_joint_snapshot_t *s, int64_t now) {
    return now > 0 && s->source_timestamp_us > 0 && s->source_timestamp_us <= (uint64_t)now &&
           (uint64_t)now - s->source_timestamp_us <= 50000 &&
           isfinite(s->joint_sample.position_deg) && isfinite(s->joint_sample.velocity_deg_s);
}
bool exo_gait_estimator_update(exo_gait_estimator_t *e, const exo_sensor_snapshot_t *snapshot,
                               exo_gait_estimate_t *out) {
    if (!e || !snapshot || !out || !e->initialized)
        return false;
    e->output_sequence = next_nonzero(e->output_sequence);
    initialize_output(e, snapshot, out);
    bool rollback = (e->last_timestamp_us > 0 && snapshot->captured_us <= e->last_timestamp_us) ||
                    (e->last_snapshot_sequence && snapshot->sequence <= e->last_snapshot_sequence);
    bool reset = e->last_reset_epoch && snapshot->reset_epoch != e->last_reset_epoch;
    if (rollback || reset) {
        exo_gait_estimator_reset(e, snapshot->reset_epoch);
        e->output_sequence = out->sequence;
        initialize_output(e, snapshot, out);
        if (rollback)
            out->quality_flags |= EXO_GAIT_QUALITY_TIME_OR_SEQUENCE_ROLLBACK;
        if (reset)
            out->quality_flags |= EXO_GAIT_QUALITY_COORDINATE_RESET;
    }
    bool valid[2] = {(snapshot->valid_sensor_mask & EXO_SENSOR_LEFT_HIP_KINEMATICS) &&
                         input_valid(&snapshot->left, snapshot->captured_us),
                     (snapshot->valid_sensor_mask & EXO_SENSOR_RIGHT_HIP_KINEMATICS) &&
                         input_valid(&snapshot->right, snapshot->captured_us)};
    exo_gait_side_state_t *side[2] = {&e->left, &e->right};
    const exo_sensor_joint_snapshot_t *joint[2] = {&snapshot->left, &snapshot->right};
    float *phase[2] = {&out->left_phase_01, &out->right_phase_01};
    float *confidence[2] = {&out->left_confidence_01, &out->right_confidence_01};
    float *period[2] = {&out->left_period_s, &out->right_period_s};
    uint16_t *events[2] = {&out->left_event_flags, &out->right_event_flags};
    bool pv[2] = {false, false};
    for (unsigned i = 0; i < 2; i++) {
        exo_gait_side_diagnostic_t *d = &out->side[i];
        d->data_valid = valid[i];
        d->source_age_us = joint[i]->source_timestamp_us > 0 &&
            joint[i]->source_timestamp_us <= (uint64_t)snapshot->captured_us
            ? (uint32_t)fmin((double)UINT32_MAX,
                (double)((uint64_t)snapshot->captured_us-joint[i]->source_timestamp_us)) : UINT32_MAX;
        d->motion = EXO_GAIT_MOTION_NO_DATA;
        if (!valid[i]) {
            out->quality_flags |=
                i ? EXO_GAIT_QUALITY_RIGHT_INPUT_INVALID : EXO_GAIT_QUALITY_LEFT_INPUT_INVALID;
            clear_side(side[i]);
            continue;
        }
        side_update_result_t r = update_side(side[i], &e->config, joint[i],
                                             i ? EXO_GAIT_QUALITY_RIGHT_PERIOD_OUT_OF_RANGE
                                               : EXO_GAIT_QUALITY_LEFT_PERIOD_OUT_OF_RANGE);
        *events[i] = r.event_flags;
        out->quality_flags |= r.quality_flags;
        out->motion_detected |= r.motion_detected;
        if (side[i]->last_period_error_fraction > e->config.unstable_period_fraction)
            out->quality_flags |= EXO_GAIT_QUALITY_PERIOD_UNSTABLE;
        pv[i] = side_phase(
            side[i], &e->config, snapshot->captured_us, phase[i], &out->quality_flags,
            i ? EXO_GAIT_QUALITY_RIGHT_PHASE_TIMEOUT : EXO_GAIT_QUALITY_LEFT_PHASE_TIMEOUT);
        if (pv[i]) {
            out->valid_flags |= i ? EXO_GAIT_VALID_RIGHT_PHASE : EXO_GAIT_VALID_LEFT_PHASE;
            *period[i] = side[i]->period_s;
        } else
            out->quality_flags |=
                i ? EXO_GAIT_QUALITY_RIGHT_WAITING_EVENT : EXO_GAIT_QUALITY_LEFT_WAITING_EVENT;
        d->phase_valid = pv[i];
        d->motion = !moving_recently(side[i],snapshot->captured_us) ? EXO_GAIT_MOTION_STILL :
            pv[i] ? (side[i]->accepted_period_count >= e->config.lock_period_count ?
                EXO_GAIT_MOTION_TRACKING : EXO_GAIT_MOTION_ACQUIRING) :
            side[i]->last_origin_us > 0 && side[i]->period_s > 0 ? EXO_GAIT_MOTION_LOST :
                EXO_GAIT_MOTION_ACQUIRING;
        *confidence[i] = side_confidence(side[i], &e->config, pv[i], snapshot->captured_us, d);
        /* Valid input with no established phase has a real zero quality score;
         * missing input is absent, not a mirrored score from the other leg. */
        out->valid_flags |= i ? EXO_GAIT_VALID_RIGHT_CONFIDENCE : EXO_GAIT_VALID_LEFT_CONFIDENCE;
    }
    if (out->motion_detected)
        e->last_motion_us = snapshot->captured_us;
    else if (!e->last_motion_us)
        e->last_motion_us = snapshot->captured_us;
    bool standing = valid[0] && valid[1] &&
                    snapshot->captured_us - e->last_motion_us >= e->config.standing_timeout_us;
    if (standing) {
        if (e->state != EXO_GAIT_STATE_STANDING) {
            clear_side_cycle_history(&e->left);
            clear_side_cycle_history(&e->right);
        }
        out->quality_flags |= EXO_GAIT_QUALITY_LOW_MOTION;
        out->left_phase_01 = out->right_phase_01 = 0;
        out->left_period_s = out->right_period_s = 0;
        out->left_confidence_01 = out->right_confidence_01 = 0;
        out->valid_flags &= ~(EXO_GAIT_VALID_LEFT_PHASE | EXO_GAIT_VALID_RIGHT_PHASE);
        pv[0] = pv[1] = false;
        for (unsigned i=0;i<2;i++) {
            out->side[i].phase_valid=false;
            out->side[i].motion=EXO_GAIT_MOTION_STILL;
            out->side[i].prediction_quality=out->side[i].waiting_quality=0;
        }
    }
    if (pv[0] || pv[1]) {
        out->cadence_spm = pv[0] && pv[1] ? 60 / e->left.period_s + 60 / e->right.period_s
                                          : 120 / (pv[0] ? e->left.period_s : e->right.period_s);
        out->valid_flags |= EXO_GAIT_VALID_CADENCE;
    }
    if (valid[0] || valid[1]) {
        out->valid_flags |= EXO_GAIT_VALID_CONFIDENCE;
        out->confidence_01 = pv[0] && pv[1]
                                 ? fminf(out->left_confidence_01, out->right_confidence_01)
                                 : .5f * fmaxf(out->left_confidence_01, out->right_confidence_01);
    }
    if (pv[0] != pv[1])
        out->quality_flags |= EXO_GAIT_QUALITY_SINGLE_SIDE_ONLY;
    if (pv[0] && pv[1]) {
        float mismatch = fabsf(e->left.period_s - e->right.period_s) /
                         fmaxf(e->left.period_s, e->right.period_s);
        float distance = fabsf(out->left_phase_01 - out->right_phase_01);
        distance = fminf(distance, 1 - distance);
        float tolerance = e->config.bilateral_period_tolerance_fraction;
        float separation = e->config.minimum_bilateral_phase_separation;
        if (mismatch > tolerance || distance < separation) {
            out->quality_flags |= EXO_GAIT_QUALITY_BILATERAL_INCONSISTENT;
            float pair = .35f + .65f * smooth(distance / separation);
            pair *= 1 - .65f * smooth((mismatch - tolerance) / tolerance);
            out->confidence_01 *= pair;
        }
    }
    if (snapshot->quality_flags & EXO_SENSOR_QUALITY_PAIR_SKEW_HIGH) {
        out->quality_flags |= EXO_GAIT_QUALITY_PAIR_SKEW_HIGH;
        out->confidence_01 *= .5f;
    }
    bool stable = pv[0] && pv[1] && e->left.accepted_period_count >= e->config.lock_period_count &&
                  e->right.accepted_period_count >= e->config.lock_period_count;
    out->valid = stable && valid[0] && valid[1] && !standing;
    e->state = standing                 ? EXO_GAIT_STATE_STANDING
               : !valid[0] || !valid[1] ? EXO_GAIT_STATE_DEGRADED
               : stable                 ? EXO_GAIT_STATE_LOCKED
                                        : EXO_GAIT_STATE_ACQUIRING;
    out->state = e->state;
    e->last_snapshot_sequence = snapshot->sequence;
    e->last_reset_epoch = snapshot->reset_epoch;
    e->last_timestamp_us = snapshot->captured_us;
    return true;
}

const char *exo_gait_estimator_state_name(exo_gait_estimator_state_t state) {
    switch (state) {
    case EXO_GAIT_STATE_RESET:
        return "RESET";
    case EXO_GAIT_STATE_STANDING:
        return "STANDING";
    case EXO_GAIT_STATE_ACQUIRING:
        return "ACQUIRING";
    case EXO_GAIT_STATE_LOCKED:
        return "LOCKED";
    case EXO_GAIT_STATE_DEGRADED:
        return "DEGRADED";
    default:
        return "UNKNOWN";
    }
}

const char *exo_gait_phase_origin_name(exo_gait_phase_origin_t origin) {
    switch (origin) {
    case EXO_GAIT_PHASE_ORIGIN_INITIAL_CONTACT_ESTIMATE:
        return "INITIAL_CONTACT_ESTIMATE";
    case EXO_GAIT_PHASE_ORIGIN_HIP_FLEXION_PEAK:
        return "HIP_FLEXION_PEAK";
    case EXO_GAIT_PHASE_ORIGIN_HIP_EXTENSION_PEAK:
        return "HIP_EXTENSION_PEAK";
    case EXO_GAIT_PHASE_ORIGIN_UNKNOWN:
    default:
        return "UNKNOWN";
    }
}
