/* Deterministic observer validation, directly linked to the firmware C core.
 * Phase truth is synthetic hip-flexion-peak time, NOT heel strike or measured
 * human gait. Build with -DGAIT_BASELINE for the unmodified 0.11.25 snapshot. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "gait_estimator.h"
#define PI 3.14159265358979323846
#define CHECK(x)                                                                                   \
    do {                                                                                           \
        if (!(x)) {                                                                                \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #x);                           \
            exit(1);                                                                               \
        }                                                                                          \
    } while (0)
static const exo_gait_estimator_config_t config = {.filter_alpha = .25f,
                                                   .trend_velocity_threshold_deg_s = 5,
                                                   .motion_velocity_threshold_deg_s = 4,
                                                   .minimum_excursion_deg = 6,
                                                   .minimum_period_s = .5f,
                                                   .maximum_period_s = 3,
                                                   .minimum_event_interval_s = .15f,
                                                   .period_ewma_alpha = .25f,
                                                   .unstable_period_fraction = .35f,
                                                   .bilateral_period_tolerance_fraction = .25f,
                                                   .minimum_bilateral_phase_separation = .15f,
                                                   .standing_timeout_us = 1500000,
                                                   .phase_timeout_margin_us = 300000,
                                                   .lock_period_count = 2};
typedef struct {
    const char *name;
    double hz, offset;
    int shape, source_ms;
} scenario;
static double frac(double x) { return x - floor(x); }
static double cycles(double t, const scenario *s) {
    if (s->shape == 2)
        return t < 5 ? t : 5 + (t - 5) / .6;
    if (s->shape == 3)
        return .6 * t + .025 * t * t;
    return t * s->hz;
}
static double position(double t, const scenario *s, int leg) {
    double p = frac(cycles(t, s) + s->offset + .5 * leg), a = s->shape == 5 ? 1 : 20;
    if (s->shape == 4)
        return 0;
    /* Asymmetric walking proxy: extension 30%, dwell 25%, flexion 45%. */
    if (s->shape == 1) {
        if (p < .3)
            return a * cos(PI * p / .3);
        if (p < .55)
            return -a;
        return -a * cos(PI * (p - .55) / .45);
    }
    double q = a * cos(2 * PI * p);
    if (s->shape == 6)
        q += .25 * sin(2 * PI * 17 * t + leg);
    return q;
}
static exo_sensor_snapshot_t snapshot(double t, const scenario *s, unsigned seq) {
    exo_sensor_snapshot_t x = {.sequence = seq,
                               .reset_epoch = 1,
                               .captured_us = 1000000 + (int64_t)llround(t * 1e6),
                               .valid_sensor_mask = EXO_SENSOR_LEFT_HIP_KINEMATICS |
                                                    EXO_SENSOR_RIGHT_HIP_KINEMATICS};
    for (int leg = 0; leg < 2; leg++) {
        double ts = floor((t + 1e-8) * 1000 / s->source_ms) * s->source_ms / 1000.;
        double motion = ts < 12 ? ts : ts < 16 ? 12 : ts - 4;
        exo_sensor_joint_snapshot_t *j = leg ? &x.right : &x.left;
        j->joint_sample.position_deg = (float)position(motion, s, leg);
        j->joint_sample.velocity_deg_s =
            (ts >= 12 && ts < 16)
                ? 0
                : (float)((position(motion + .0001, s, leg) - position(motion - .0001, s, leg)) /
                          .0002);
        if (s->shape == 4)
            j->joint_sample.velocity_deg_s = (float)(150 * sin(2 * PI * ts));
        j->source_timestamp_us = 1000000 + (uint64_t)llround(ts * 1e6);
        j->source_feedback_count = (uint32_t)llround(ts * 1000 / s->source_ms) + 1;
    }
    return x;
}
static void run(scenario s) {
    exo_gait_estimator_t e;
    exo_gait_estimate_t g;
    CHECK(exo_gait_estimator_init(&e, &config));
    double first = -1, mae = 0, stop = -1, coverage = 0, total = 0, conf = 0;
    unsigned active = 0;
    double previous = 0;
    int64_t origin = 0;
    for (unsigned i = 1; i <= 2200; i++) {
        double t = i * .01;
        exo_sensor_snapshot_t x = snapshot(t, &s, i);
        CHECK(exo_gait_estimator_update(&e, &x, &g));
        CHECK(isfinite(g.left_phase_01) && g.left_phase_01 >= 0 && g.left_phase_01 < 1);
        CHECK(isfinite(g.confidence_01) && g.confidence_01 >= 0 && g.confidence_01 <= 1);
        bool pv = (g.valid_flags & EXO_GAIT_VALID_LEFT_PHASE) != 0;
        if (pv && first < 0)
            first = t;
        if (t >= 6 && t < 12) {
            total++;
            if (pv) {
                double error = fabs(g.left_phase_01 - frac(cycles(t, &s) + s.offset));
                mae += fmin(error, 1 - error);
                coverage++;
            }
            conf += g.confidence_01;
        }
        if (t >= 12 && t < 16 && stop < 0 && !pv)
            stop = t - 12;
        if (t >= 14 && t < 16)
            CHECK(!pv);
        if (pv)
            active++;
#ifndef GAIT_BASELINE
        CHECK(isfinite(g.left_confidence_01) && g.left_confidence_01 >= 0 &&
              g.left_confidence_01 <= 1);
        if (pv && origin == e.left.last_origin_us)
            CHECK(g.left_phase_01 + 1e-6 >= previous);
#endif
        previous = g.left_phase_01;
        origin = pv ? e.left.last_origin_us : 0;
    }
#ifndef GAIT_BASELINE
    if (s.shape == 4 || s.shape == 5)
        CHECK(active == 0);
    else {
        CHECK(first > 0 && first < 4.2);
        CHECK(coverage / total > .90);
        CHECK(mae / coverage < .12);
        CHECK(stop >= 0 && stop <= 1.3);
    }
#else
    (void)previous;
    (void)origin;
    (void)active;
#endif
    printf("%s,%.3f,%.3f,%.2f,%.3f,%.3f\n", s.name, first, coverage ? 100 * mae / coverage : 0,
           100 * coverage / total, conf / total, stop);
}
#ifndef GAIT_BASELINE
static void independent_inputs(void) {
    scenario s = {"independent", 1, 0, 0, 10};
    exo_gait_estimator_t e;
    exo_gait_estimate_t g;
    CHECK(exo_gait_estimator_init(&e, &config));
    for (unsigned i = 1; i <= 825; i++) {
        exo_sensor_snapshot_t x = snapshot(i * .01, &s, i);
        if (i > 600)
            x.right.joint_sample.velocity_deg_s = 0;
        CHECK(exo_gait_estimator_update(&e, &x, &g));
    }
    /* Motor velocity disagreement belongs to the motion/output gate, not a
     * second phase-quality multiplier. Angle-derived event timing is unchanged. */
    CHECK(g.left_confidence_01 > .9f && g.right_confidence_01 > .9f);
    exo_sensor_snapshot_t x = snapshot(8.26, &s, 826);
    x.valid_sensor_mask = EXO_SENSOR_LEFT_HIP_KINEMATICS;
    CHECK(exo_gait_estimator_update(&e, &x, &g));
    CHECK(!g.valid && (g.valid_flags & EXO_GAIT_VALID_LEFT_PHASE));
    CHECK(!(g.valid_flags & (EXO_GAIT_VALID_RIGHT_PHASE | EXO_GAIT_VALID_RIGHT_CONFIDENCE)));
    x = snapshot(8.27, &s, 827);
    x.left.source_timestamp_us = 1;
    CHECK(exo_gait_estimator_update(&e, &x, &g));
    CHECK(!(g.valid_flags & EXO_GAIT_VALID_LEFT_PHASE));
    x = snapshot(8.28, &s, 828);
    x.reset_epoch = 2;
    CHECK(exo_gait_estimator_update(&e, &x, &g));
    CHECK(!(g.valid_flags & (EXO_GAIT_VALID_LEFT_PHASE | EXO_GAIT_VALID_RIGHT_PHASE)));
    x = snapshot(8.27, &s, 827);
    CHECK(exo_gait_estimator_update(&e, &x, &g));
    CHECK(g.quality_flags & EXO_GAIT_QUALITY_TIME_OR_SEQUENCE_ROLLBACK);
}
#endif
int main(void) {
    puts("scenario,first_phase_s,circular_mae_percent,coverage_percent,global_quality,stop_invalid_"
         "s");
    scenario cases[] = {{"in_place_1Hz", 1, 0, 0, 10},
                        {"slow_0.5Hz", .5, 0, 0, 10},
                        {"fast_1.8Hz", 1.8, 0, 0, 10},
                        {"start_mid_cycle", 1, .25, 0, 10},
                        {"start_extension", 1, .5, 0, 10},
                        {"walking_asymmetric", 1, 0, 1, 10},
                        {"cadence_jump", 1, 0, 2, 10},
                        {"cadence_ramp", 1, 0, 3, 10},
                        {"stationary_false_velocity", 1, 0, 4, 10},
                        {"small_slack_2deg", 1, 0, 5, 10},
                        {"angle_noise", 1, 0, 6, 10},
                        {"feedback_20ms", 1, 0, 0, 20},
                        {"feedback_40ms", 1, 0, 0, 40}};
    for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++)
        run(cases[i]);
#ifndef GAIT_BASELINE
    independent_inputs();
#endif
    return 0;
}
