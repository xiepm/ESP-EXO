#include "exo_motion_observation.h"
#include <limits.h>
#include <math.h>
#include <string.h>

void exo_motion_observation_default_config(exo_geometry_config_t *c) {
    exo_geometry_default_config(c);
    c->mode = EXO_GEOMETRY_SHADOW;
    c->calibrate_events = false; /* Layer 2 owns online event phase anchoring. */
    c->model_filter_time = true;
}

bool exo_motion_observer_init(exo_motion_observer_t *s, const exo_geometry_config_t *c) {
    if (!s || !c || c->calibrate_events || !c->model_filter_time || c->mode!=EXO_GEOMETRY_SHADOW) return false;
    s->last_sequence = 0;
    s->last_captured_us = 0;
    return exo_geometry_observer_init(&s->geometry, c);
}

static exo_observed_phase_t phase(float value, float period, float quality, bool valid,
                                  int64_t observed, int64_t captured) {
    exo_observed_phase_t p = {.phase_01=NAN, .period_s=NAN, .age_us=UINT32_MAX};
    p.observed_us = observed;
    if (observed > 0 && captured >= observed) {
        uint64_t age = (uint64_t)(captured-observed);
        p.age_us = age > UINT32_MAX ? UINT32_MAX : (uint32_t)age;
        p.valid = valid && isfinite(value) && value >= 0 && value < 1 &&
            isfinite(period) && period > 0 && isfinite(quality) && quality >= 0 && quality <= 1;
    }
    if (p.valid) {p.phase_01=value; p.period_s=period; p.quality_01=quality;}
    return p;
}

bool exo_motion_observer_update(exo_motion_observer_t *s, const exo_sensor_snapshot_t *in,
                               exo_motion_observation_t *out) {
    if (!s || !s->geometry.initialized || !in || !out) return false;
    memset(out, 0, sizeof(*out));
    out->schema=EXO_MOTION_OBSERVATION_SCHEMA;
    out->clock_id=EXO_OBSERVATION_CLOCK_MONOTONIC_US;
    out->phase_origin=EXO_OBSERVATION_HIP_FLEXION_PEAK;
    out->source_snapshot_sequence=in->sequence;
    out->coordinate_epoch=in->reset_epoch;
    out->captured_us=in->captured_us;
    /* Exact snapshot rereads are allowed; contradictory signatures reset.
     * Per-leg duplicate source frames are handled by the core independently. */
    bool bad=in->captured_us<=0 || !in->sequence || !in->reset_epoch ||
        (s->last_captured_us && (in->captured_us<s->last_captured_us ||
         in->sequence<s->last_sequence ||
         ((in->captured_us==s->last_captured_us)!=(in->sequence==s->last_sequence))));
    exo_geometry_sample_t samples[2];
    const exo_sensor_joint_snapshot_t *joint[2]={&in->left,&in->right};
    for (unsigned i=0;i<2;i++) {
        const exo_sensor_joint_snapshot_t *j=joint[i];
        bool valid=!bad && j->joint_valid && j->online && !j->motor_fault &&
            (in->valid_sensor_mask & (i?EXO_SENSOR_RIGHT_HIP_KINEMATICS:EXO_SENSOR_LEFT_HIP_KINEMATICS));
        samples[i]=(exo_geometry_sample_t){
            .timestamp_us=j->source_timestamp_us<=INT64_MAX?(int64_t)j->source_timestamp_us:0,
            .now_us=in->captured_us,.count=j->source_feedback_count,.epoch=in->reset_epoch,
            .angle_deg=j->joint_sample.position_deg,
            .motor_velocity_deg_s=j->joint_sample.velocity_deg_s,
            .position_valid=valid,.motor_velocity_valid=valid&&isfinite(j->joint_sample.velocity_deg_s)};
    }
    exo_geometry_observation_t result[2];
    exo_geometry_observer_update(&s->geometry,samples,result);
    for (unsigned i=0;i<2;i++) {
        const exo_geometry_observation_t *r=&result[i];
        exo_motion_observation_side_t *o=&out->side[i];
        o->geometry_diagnostic=r->diagnostic;
        o->phase_time=phase(r->phase_event,r->time_period_s,r->time_quality,
            r->time_valid,r->time_timestamp_us,in->captured_us);
        o->phase_geometry=phase(r->phase_geometry,r->portrait_period_s,
            r->observation_quality,r->observation_valid,r->velocity_effective_timestamp_us,in->captured_us);
        o->phase_time.nominal_us=r->time_timestamp_us;
        o->phase_time.time_basis=EXO_OBSERVATION_TIME_SOURCE_FRAME;
        o->phase_time.evidence_mask=EXO_EVIDENCE_POSITION|EXO_EVIDENCE_PERIOD_EVENTS|EXO_EVIDENCE_PHASE_ANCHOR;
        o->phase_time.anchor_event_id=r->anchor_event_id;
        o->phase_time.period_event_id=r->period_event_id;
        o->phase_geometry.nominal_us=r->geometry_nominal_timestamp_us;
        o->phase_geometry.time_basis=EXO_OBSERVATION_TIME_FILTER_CENTROID;
        o->phase_geometry.filter_tau_s=r->filter_tau_s;
        o->phase_geometry.timing_model_only=true;
        o->phase_geometry.evidence_mask=EXO_EVIDENCE_POSITION|EXO_EVIDENCE_PERIOD_EVENTS|EXO_EVIDENCE_CYCLE_NORMALIZATION;
        if(r->velocity_source==EXO_GEOMETRY_V_MOTOR)o->phase_geometry.evidence_mask|=EXO_EVIDENCE_MOTOR_VELOCITY;
        if(s->geometry.config.mapping[i].count||s->geometry.config.mapping[i].origin_offset!=0)
            o->phase_geometry.evidence_mask|=EXO_EVIDENCE_OFFLINE_LUT;
        if(s->geometry.config.time_mapping_validated[i])
            o->phase_geometry.evidence_mask|=EXO_EVIDENCE_TIME_MAPPING_VALIDATED;
        /* The period used by the portrait belongs to its normalization cycle,
         * not necessarily the event that just updated A's predictor. */
        o->phase_geometry.period_event_id=r->normalization_event_id;
        o->phase_geometry.normalization_event_id=r->normalization_event_id;
        o->event_package=(exo_observed_event_package_t){
            .own=r->event,.source_epoch=r->source_epoch,
            .contralateral_available=r->contralateral_available,
            .period_available=r->contralateral_period_available,.event_available=r->contralateral_event_available,
            .contralateral_angle_deg=r->contralateral_angle_deg,
            .contralateral_velocity_deg_s=r->contralateral_velocity_deg_s,
            .period_ratio=r->contralateral_period_ratio,
            .event_separation_cycle=r->contralateral_event_separation_cycle,
            .own_quality=r->event.confidence,.contralateral_quality=r->contralateral_quality,
            .combined_quality=r->corroborated_event_quality,
            .contralateral_source_epoch=r->contralateral_source_epoch,
            .contralateral_source_count=r->contralateral_source_count,
            .contralateral_observed_us=r->contralateral_observed_us,
            .contralateral_anchor_event_id=r->contralateral_anchor_event_id,
            .support_mask=r->contralateral_support_mask,
            .contralateral_timing_model_only=r->contralateral_available};
        o->observation_quality=(exo_observation_quality_t){o->phase_time.quality_01,
            o->phase_geometry.quality_01,r->velocity_quality,r->rejection_flags};
        o->source_count=r->source_count;o->source_epoch=r->source_epoch;
        o->source_timestamp_us=r->source_timestamp_us;o->new_sample=r->new_sample;
    }
    s->last_sequence=in->sequence;s->last_captured_us=in->captured_us;
    return !bad;
}
