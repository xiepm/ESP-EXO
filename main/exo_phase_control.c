#include "exo_phase_control.h"
#include <limits.h>

void exo_phase_control_init(exo_phase_control_t *s) {if(s)memset(s,0,sizeof(*s));}
void exo_phase_control_update(exo_phase_control_t *s,const exo_sensor_snapshot_t *in,
    const exo_phase_estimator_output_t *estimate,uint32_t permit,bool emergency,
    exo_phase_control_output_t *out) {
    if(!out)return;
    memset(out,0,sizeof(*out));
    if(!s||!in||!estimate)return;
    bool clock=in->captured_us>0&&in->captured_us>s->last_control_us;
    bool epoch=s->coordinate_epoch&&s->coordinate_epoch!=in->reset_epoch;
    if(epoch) {
        for(unsigned i=0;i<2;i++) {
            exo_assist_motion_reset(&s->motion[i]);s->last_motion_us[i]=0;s->moving_since_us[i]=0;
            s->rearm_after_us[i]=in->captured_us;
        }
    }
    if(permit!=s->permit_epoch)s->permit_started_us=in->captured_us;
    s->permit_epoch=permit;s->coordinate_epoch=in->reset_epoch;
    if(clock)s->last_control_us=in->captured_us;
    out->control_us=in->captured_us;out->sequence=in->sequence;
    out->coordinate_epoch=in->reset_epoch;out->permit_epoch=permit;
    bool same=clock&&estimate->schema==EXO_PHASE_ESTIMATOR_INTERFACE_SCHEMA&&
        estimate->source_snapshot_sequence==in->sequence&&estimate->coordinate_epoch==in->reset_epoch&&
        estimate->phase_origin==EXO_OBSERVATION_HIP_FLEXION_PEAK;
    for(unsigned i=0;i<2;i++) {
        const exo_sensor_joint_snapshot_t *j=i?&in->right:&in->left;
        exo_phase_control_side_t *o=&out->side[i];o->estimate=estimate->side[i];
        uint64_t age=in->captured_us>0&&j->source_timestamp_us<=(uint64_t)in->captured_us?
            (uint64_t)in->captured_us-j->source_timestamp_us:UINT64_MAX;
        o->source_age_us=age>UINT32_MAX?UINT32_MAX:(uint32_t)age;
        bool data=clock&&j->joint_valid&&j->online&&!j->motor_fault&&
            (in->valid_sensor_mask&(i?EXO_SENSOR_RIGHT_HIP_KINEMATICS:EXO_SENSOR_LEFT_HIP_KINEMATICS))&&
            isfinite(j->joint_sample.position_deg)&&isfinite(j->joint_sample.velocity_deg_s)&&
            j->source_timestamp_us>0&&j->source_timestamp_us<=(uint64_t)in->captured_us&&
            (uint64_t)in->captured_us-j->source_timestamp_us<=50000&&j->age_us<=50000&&
            j->source_timestamp_us>=s->motion[i].source_us;
        if(!data) {
            exo_assist_motion_reset(&s->motion[i]);s->last_motion_us[i]=0;s->moving_since_us[i]=0;
            s->rearm_after_us[i]=in->captured_us;
            o->motion=EXO_PHASE_MOTION_NO_DATA;o->inhibit_reasons|=EXO_PHASE_GATE_INPUT;
        } else {
            exo_assist_motion_update(&s->motion[i],j->joint_sample.position_deg,j->source_timestamp_us);
            /* Scale the movement threshold for slow, small accepted strides.
             * A fixed 3 deg/s threshold can label their normal reversal a stop.
             * Keep a floor above the position observer's noise deadband. */
            float movement_threshold=3;
            if(isfinite(o->estimate.frequency_hz)&&o->estimate.frequency_hz>0&&
                isfinite(o->estimate.excursion_deg)&&o->estimate.excursion_deg>0)
                movement_threshold=fmaxf(1,fminf(3,.12f*3.14159265f*
                    o->estimate.excursion_deg*o->estimate.frequency_hz));
            if(fabsf(s->motion[i].velocity)>=movement_threshold) {
                if(!s->moving_since_us[i])s->moving_since_us[i]=in->captured_us;
                s->last_motion_us[i]=in->captured_us;
            }
            int64_t age=s->last_motion_us[i]?in->captured_us-s->last_motion_us[i]:INT64_MAX;
            float f=o->estimate.frequency_hz;
            int64_t pause_us=isfinite(f)&&f>0?
                (int64_t)(fmaxf(.15f,fminf(.30f,.15f/f))*1e6f):150000;
            o->motion=age>2*pause_us?EXO_PHASE_MOTION_STANDING:age>pause_us?EXO_PHASE_MOTION_STOPPING:
                in->captured_us-s->moving_since_us[i]>=150000?EXO_PHASE_MOTION_MOVING:EXO_PHASE_MOTION_STARTING;
            if(age>pause_us) {
                s->rearm_after_us[i]=in->captured_us;s->moving_since_us[i]=0;
            }
        }
        o->phase_gate_bypassed=CONFIG_EXO_PHASE_DIRECT_REFERENCE;
        bool numeric=same&&data&&
            o->estimate.phase_timestamp_us==in->captured_us&&
            isfinite(o->estimate.phase_01)&&o->estimate.phase_01>=0&&o->estimate.phase_01<1&&
            isfinite(o->estimate.frequency_hz)&&o->estimate.frequency_hz>0;
        o->estimate.valid=numeric&&(o->phase_gate_bypassed||
            (o->estimate.valid&&(o->estimate.state==EXO_PHASE_ESTIMATOR_LOCKED||
                                o->estimate.state==EXO_PHASE_ESTIMATOR_DEGRADED)));
        /* Reference validity belongs to the estimator. Motion, arming and
         * post-stop fresh-anchor checks belong to permission below; they must
         * not also erase an otherwise valid time-coordinate estimate. */
        if(!o->estimate.valid)o->inhibit_reasons|=EXO_PHASE_GATE_ESTIMATE;
        if(!permit)o->inhibit_reasons|=EXO_PHASE_GATE_UNARMED;
        if(emergency) {o->inhibit_reasons|=EXO_PHASE_GATE_EMERGENCY;s->rearm_after_us[i]=in->captured_us;}
        if(!o->phase_gate_bypassed) {
            if(o->motion!=EXO_PHASE_MOTION_MOVING)o->inhibit_reasons|=EXO_PHASE_GATE_MOTION;
            if(o->estimate.anchor_us<=s->permit_started_us||o->estimate.anchor_us<=s->rearm_after_us[i])
                o->inhibit_reasons|=EXO_PHASE_GATE_NEW_ANCHOR;
        }
        o->assist_allowed=o->inhibit_reasons==0;
    }
}
void exo_phase_control_gait(const exo_phase_control_output_t *in,exo_gait_estimate_t *out) {
    if(!out)return;
    memset(out,0,sizeof(*out));if(!in)return;
    out->estimator_id=EXO_GAIT_ESTIMATOR_EVENT_GEOMETRY;
    out->phase_origin=EXO_GAIT_PHASE_ORIGIN_HIP_FLEXION_PEAK;
    out->sequence=out->source_snapshot_sequence=in->sequence;
    out->source_reset_epoch=in->coordinate_epoch;out->timestamp_us=in->control_us;
    out->left_phase_01=in->side[0].estimate.phase_01;
    out->right_phase_01=in->side[1].estimate.phase_01;
    for(unsigned i=0;i<2;i++) {
        const exo_phase_control_side_t *s=&in->side[i];
        const exo_phase_estimate_side_t *e=&s->estimate;
        exo_gait_side_diagnostic_t *d=&out->side[i];
        d->data_valid=s->motion!=EXO_PHASE_MOTION_NO_DATA;
        d->phase_valid=e->valid;d->source_age_us=s->source_age_us;
        d->phase_permission_provided=true;d->phase_assist_allowed=s->assist_allowed;
        d->phase_gate_bypassed=s->phase_gate_bypassed;
        d->phase_estimator_state=(uint8_t)e->state;d->phase_motion_state=(uint8_t)s->motion;
        d->phase_inhibit_reasons=s->inhibit_reasons;
        d->motion=s->motion==EXO_PHASE_MOTION_NO_DATA?EXO_GAIT_MOTION_NO_DATA:
            s->motion==EXO_PHASE_MOTION_STANDING||s->motion==EXO_PHASE_MOTION_STOPPING?EXO_GAIT_MOTION_STILL:
            e->valid?EXO_GAIT_MOTION_TRACKING:EXO_GAIT_MOTION_ACQUIRING;
        d->period_s=isfinite(e->frequency_hz)&&e->frequency_hz>0?1/e->frequency_hz:0;
        d->prediction_quality=e->quality_01;d->waiting_quality=e->quality_01;
        d->origin_timestamp_us=e->anchor_us;d->excursion_deg=e->excursion_deg;
        d->event_age_s=e->anchor_us?(in->control_us-e->anchor_us)*1e-6f:0;
        d->accepted_period_count=e->accepted_cycles;
        if(e->valid)out->valid_flags|=i?EXO_GAIT_VALID_RIGHT_PHASE:EXO_GAIT_VALID_LEFT_PHASE;
        if(d->data_valid)out->valid_flags|=i?EXO_GAIT_VALID_RIGHT_CONFIDENCE:EXO_GAIT_VALID_LEFT_CONFIDENCE;
        if(i){out->right_period_s=d->period_s;out->right_confidence_01=e->quality_01;}
        else {out->left_period_s=d->period_s;out->left_confidence_01=e->quality_01;}
        out->motion_detected|=s->motion==EXO_PHASE_MOTION_MOVING||s->motion==EXO_PHASE_MOTION_STARTING;
    }
    bool left=in->side[0].estimate.valid,right=in->side[1].estimate.valid;
    out->valid=left||right;
    out->state=left&&right?EXO_GAIT_STATE_LOCKED:out->valid?EXO_GAIT_STATE_DEGRADED:
        out->motion_detected?EXO_GAIT_STATE_ACQUIRING:EXO_GAIT_STATE_STANDING;
    out->confidence_01=fminf(out->left_confidence_01,out->right_confidence_01);
    if(out->valid) {
        float f=(left?in->side[0].estimate.frequency_hz:0)+(right?in->side[1].estimate.frequency_hz:0);
        out->cadence_spm=120*f/(left+right);
        out->valid_flags|=EXO_GAIT_VALID_CADENCE|EXO_GAIT_VALID_CONFIDENCE;
    }
}
