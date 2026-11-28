#include "exo_afo_observer.h"
#include <limits.h>
#include <math.h>
#include <string.h>

#define TAU (2.0f*EXO_ADAPTIVE_PI)
#define RESIDUAL_TAU_S .5f
#define MAX_AGE_US 50000
#define MAX_DT_US 50000
#define MIN_DT_US 1000

static float wrap(float p) { return exo_adaptive_wrap(p*TAU)/TAU; }
static float difference(float p) { return exo_adaptive_circular_error(p*TAU)/TAU; }
static void invalidate(exo_afo_aux_context_t *s, uint32_t reason) {
    s->kernel.initialized=false; s->size=s->head=0; s->mapped=false;
    s->event_id=0; s->event_us=s->confirmation_us=0;
    s->mapping_reason=EXO_AFO_MAP_NONE;
    s->support_s=0; s->residual_square=0; s->reset_reason=reason;
    s->sample_us=0;
    s->tracked=false;
}
void exo_afo_observer_init(exo_afo_observer_t *s) {
    if(!s)return;
    memset(s,0,sizeof(*s));
    /* Fixed diagnostic configuration, independent of assistance presets.
     * Same existing AFO equations; no new oscillator implementation. */
    s->config=(exo_afo_config_t){.minimum_hz=.3f,.maximum_hz=2.5f,.initial_hz=1,
        .phase_gain=4,.frequency_gain=8,.amplitude_gain=3,.input_scale_deg=20,
        .maximum_dt_s=.05f};
}
static void history(exo_afo_aux_context_t *s, int64_t t) {
    s->history[s->head]=(exo_afo_aux_history_t){t,s->kernel.phase_rad/TAU};
    s->head=(s->head+1)%EXO_AFO_OBSERVER_HISTORY;
    if(s->size<EXO_AFO_OBSERVER_HISTORY)s->size++;
}
static bool phase_at(const exo_afo_aux_context_t *s,int64_t t,float *phase) {
    for(unsigned n=0;n<s->size;n++) {
        unsigned k=(s->head+EXO_AFO_OBSERVER_HISTORY-s->size+n)%EXO_AFO_OBSERVER_HISTORY;
        const exo_afo_aux_history_t *a=&s->history[k];
        if(t==a->t) {*phase=a->phase;return true;}
        if(n+1<s->size) {
            const exo_afo_aux_history_t *b=&s->history[(k+1)%EXO_AFO_OBSERVER_HISTORY];
            if(t>a->t&&t<b->t) {
                *phase=wrap(a->phase+difference(b->phase-a->phase)*(float)(t-a->t)/(float)(b->t-a->t));
                return true;
            }
        }
    }
    return false;
}
static void values(exo_afo_aux_context_t *s, exo_afo_aux_side_t *o,
                   const exo_afo_config_t *c) {
    o->oscillator_available=s->kernel.initialized;
    o->sample_us=s->sample_us;
    o->generation=s->generation; o->reset_reason=s->reset_reason;
    o->initialized_us=s->initialized_us;
    o->oscillator_phase_01=o->frequency_hz=o->reconstructed_angle_deg=NAN;
    o->residual_deg=o->residual_rms_deg=o->fundamental_amplitude_deg=NAN;
    for(unsigned j=0;j<4;j++)o->cosine_deg[j]=o->sine_deg[j]=NAN;
    o->reference_phase_01=o->reference_offset_cycle=NAN;
    o->reference_valid=false;o->reference_origin=EXO_AFO_ORIGIN_UNMAPPED;
    o->oscillator_origin=EXO_AFO_ORIGIN_OSCILLATOR_COSINE;
    o->residual_tau_s=RESIDUAL_TAU_S; o->residual_support_s=s->support_s;
    o->residual_start_us=s->sample_us?s->initialized_us:0; o->residual_end_us=s->sample_us;
    if(s->kernel.initialized) {
        o->oscillator_phase_01=s->kernel.phase_rad/TAU;
        o->frequency_hz=s->kernel.omega_rad_s/TAU;
        float q=0;
        for(unsigned j=0;j<4;j++) {
            o->cosine_deg[j]=s->kernel.cosine[j]*c->input_scale_deg;
            o->sine_deg[j]=j>=2?s->kernel.sine[j]*c->input_scale_deg:0;
            q+=o->cosine_deg[j]*cosf(j*s->kernel.phase_rad)+o->sine_deg[j]*sinf(j*s->kernel.phase_rad);
        }
        o->fundamental_amplitude_deg=fabsf(o->cosine_deg[1]);
        o->reconstructed_angle_deg=q; o->residual_deg=s->q-q;
        o->residual_rms_deg=sqrtf(fmaxf(0,s->residual_square));
    }
    o->mapping_reason=s->mapping_reason; o->mapping_event_id=s->event_id;
    o->mapping_event_us=s->event_us; o->mapping_confirmation_us=s->confirmation_us;
    o->mapping_event_epoch=s->event_id?s->epoch:0;
    o->evidence_mask=EXO_EVIDENCE_POSITION;
    if(s->mapped) {
        o->reference_offset_cycle=s->offset;
        o->reference_origin=EXO_AFO_ORIGIN_HIP_FLEXION_EVENT;
        o->evidence_mask|=EXO_EVIDENCE_PHASE_ANCHOR;
        o->reference_valid=o->valid;
        if(o->reference_valid)o->reference_phase_01=wrap(o->oscillator_phase_01+s->offset);
    }
    /* Peak alignment is not a validated mapping of nonlinear oscillator
     * progress to A's elapsed-time phase; leave time_mapping_validated false. */
}
void exo_afo_observer_update(exo_afo_observer_t *s,const exo_sensor_snapshot_t *in,
    const exo_motion_observation_t *obs,exo_afo_aux_output_t *out) {
    if(!s||!in||!out)return;
    memset(out,0,sizeof(*out));out->schema=EXO_AFO_OBSERVER_SCHEMA;
    out->clock_id=EXO_OBSERVATION_CLOCK_MONOTONIC_US;
    out->source_snapshot_sequence=in->sequence;out->coordinate_epoch=in->reset_epoch;
    out->output_us=in->captured_us;
    bool bad=in->captured_us<=0||!in->sequence||!in->reset_epoch||
        (s->last_output_us&&(in->captured_us<s->last_output_us||in->sequence<s->last_sequence||
        ((in->captured_us==s->last_output_us)!=(in->sequence==s->last_sequence))));
    for(unsigned i=0;i<2;i++) {
        exo_afo_aux_context_t *a=&s->side[i];exo_afo_aux_side_t *o=&out->side[i];
        const exo_sensor_joint_snapshot_t *j=i?&in->right:&in->left;
        int64_t t=j->source_timestamp_us<=INT64_MAX?(int64_t)j->source_timestamp_us:0;
        o->source_us=t;o->output_us=in->captured_us;o->source_count=j->source_feedback_count;
        o->source_epoch=in->reset_epoch;o->position_epoch=j->position_epoch;
        o->source_age_us=UINT32_MAX;o->frequency_rate_hz_s=NAN;
        if(t>0&&in->captured_us>=t) {
            uint64_t age=(uint64_t)(in->captured_us-t);
            o->source_age_us=age>UINT32_MAX?UINT32_MAX:(uint32_t)age;
        }
        o->fresh=o->source_age_us<=MAX_AGE_US;
        bool epoch=a->have_source&&(a->epoch!=in->reset_epoch||a->position_epoch!=j->position_epoch);
        if(epoch) {invalidate(a,EXO_AFO_AUX_EPOCH);a->have_source=false;a->stopped=false;}
        uint32_t fault=bad?EXO_AFO_AUX_SIGNATURE:0;
        if(!j->joint_valid||!j->online||j->motor_fault||
            !(in->valid_sensor_mask&(i?EXO_SENSOR_RIGHT_HIP_KINEMATICS:EXO_SENSOR_LEFT_HIP_KINEMATICS))||
            !isfinite(j->joint_sample.position_deg)||fabsf(j->joint_sample.position_deg)>180||
            !j->source_feedback_count)fault|=EXO_AFO_AUX_INPUT;
        if(!o->fresh)fault|=EXO_AFO_AUX_STALE;
        if(t<=0||t>in->captured_us)fault|=EXO_AFO_AUX_SIGNATURE;
        bool duplicate=a->have_source&&t==a->source_us&&j->source_feedback_count==a->count;
        if(a->have_source&&(t<a->source_us||j->source_feedback_count<a->count||
           ((t==a->source_us)!=(j->source_feedback_count==a->count))||
           (duplicate&&j->joint_sample.position_deg!=a->q)))fault|=EXO_AFO_AUX_SIGNATURE;
        if(fault) {
            invalidate(a,fault);o->state=EXO_AFO_AUX_LOST;o->reasons=fault;
            values(a,o,&s->config);a->output=*o;continue;
        }
        o->data_valid=true;o->new_sample=!duplicate;
        if(duplicate) {
            /* Do not copy a previous rejected frame's identity into this
             * valid reread. A fault already invalidated the kernel; a held
             * pre-fault sample cannot initialize or recover it. */
            o->valid=a->kernel.initialized&&a->output.valid;
            o->state=a->kernel.initialized?a->output.state:
                a->reset_reason==EXO_AFO_AUX_NO_MOTION?EXO_AFO_AUX_STOPPED:EXO_AFO_AUX_LOST;
            o->reasons=a->kernel.initialized?a->output.reasons:a->reset_reason;
            values(a,o,&s->config);
            continue;
        }
        int64_t dt_us=a->have_source?t-a->source_us:0;
        float dt=(float)dt_us*1e-6f;
        bool interval=a->have_source&&(dt_us<MIN_DT_US||dt_us>MAX_DT_US);
        if(interval)invalidate(a,EXO_AFO_AUX_INTERVAL);
        float previous_q=a->q,previous_hz=a->kernel.omega_rad_s/TAU;
        bool initialize=!a->kernel.initialized;
        a->epoch=in->reset_epoch;a->position_epoch=j->position_epoch;
        a->source_us=t;a->count=j->source_feedback_count;a->q=j->joint_sample.position_deg;a->have_source=true;
        if(a->stopped&&!interval) {
            a->velocity+=dt/(.05f+dt)*((a->q-previous_q)/dt-a->velocity);
            if(fabsf(a->velocity)<=3) {
                o->state=EXO_AFO_AUX_STOPPED;o->reasons=EXO_AFO_AUX_NO_MOTION;
                values(a,o,&s->config);a->output=*o;continue;
            }
        }
        if(initialize) {
            exo_afo_reset(&a->kernel,&s->config,a->q);a->generation++;
            a->initialized_us=t;a->last_motion_us=t;a->velocity=0;a->stopped=false;
            o->initialized_this_sample=true;
        } else {
            float velocity=(a->q-previous_q)/dt;
            a->velocity+=dt/(.05f+dt)*(velocity-a->velocity);
            if(fabsf(a->velocity)>3)a->last_motion_us=t;
            if(t-a->last_motion_us>1000000) {
                a->stopped=true;invalidate(a,EXO_AFO_AUX_NO_MOTION);
            } else if(!exo_afo_update(&a->kernel,&s->config,a->q,dt)) {
                invalidate(a,EXO_AFO_AUX_NUMERIC);
            } else {
                o->sample_dt_s=dt;o->frequency_rate_valid=true;
                o->frequency_rate_hz_s=(a->kernel.omega_rad_s/TAU-previous_hz)/dt;
                a->support_s+=dt;
            }
        }
        /* A stopped source remains observed but does not periodically restart
         * a fictitious oscillator. Resume requires actual position motion. */
        if(a->kernel.initialized) {a->sample_us=t;history(a,t);}
        o->state=a->stopped?EXO_AFO_AUX_STOPPED:EXO_AFO_AUX_ACQUIRING;
        if(!a->kernel.initialized&&!a->stopped)o->state=EXO_AFO_AUX_LOST;
        values(a,o,&s->config);
        if(a->kernel.initialized&&!initialize) {
            float alpha=1-expf(-dt/RESIDUAL_TAU_S);
            a->residual_square+=alpha*(o->residual_deg*o->residual_deg-a->residual_square);
            o->residual_rms_deg=sqrtf(fmaxf(0,a->residual_square));
        }
        o->valid=a->kernel.initialized&&a->support_s>=2&&o->residual_rms_deg<5&&o->fundamental_amplitude_deg>=2.5f;
        if(o->valid) {o->state=EXO_AFO_AUX_TRACKING;a->tracked=true;}
        else {
            if(a->tracked)o->state=EXO_AFO_AUX_LOST;
            o->reasons=!a->kernel.initialized?a->reset_reason:EXO_AFO_AUX_FIT;
        }
        if(interval)o->reasons|=EXO_AFO_AUX_INTERVAL;
        if(epoch)o->reasons|=EXO_AFO_AUX_EPOCH;
        bool same=obs&&obs->schema==EXO_MOTION_OBSERVATION_SCHEMA&&
            obs->clock_id==EXO_OBSERVATION_CLOCK_MONOTONIC_US&&
            obs->phase_origin==EXO_OBSERVATION_HIP_FLEXION_PEAK&&
            obs->side[i].event_package.source_epoch==in->reset_epoch&&
            obs->source_snapshot_sequence==in->sequence&&obs->captured_us==in->captured_us&&
            obs->coordinate_epoch==in->reset_epoch&&obs->side[i].source_epoch==in->reset_epoch&&
            obs->side[i].source_count==j->source_feedback_count&&obs->side[i].source_timestamp_us==t;
        if(same&&a->kernel.initialized) {
            const exo_geometry_event_t *e=&obs->side[i].event_package.own;
            if(e->accepted&&e->confirmed&&e->complete_cycle&&e->kind==EXO_GEOMETRY_HIP_FLEXION_PEAK&&
                e->id&&e->id!=a->event_id&&e->te_us>0&&e->tc_us>=e->te_us&&e->tc_us<=t&&
                isfinite(e->period_s)&&e->period_s>=.4f&&e->period_s<=1/.3f) {
                float p;
                if(phase_at(a,e->te_us,&p)) {
                    a->mapping_reason=a->mapped?EXO_AFO_MAP_EVENT_REFRESH:EXO_AFO_MAP_FIRST_EVENT;
                    a->offset=wrap(-p);a->mapped=true;a->event_id=e->id;
                    a->event_us=e->te_us;a->confirmation_us=e->tc_us;a->event_period_s=e->period_s;
                    o->mapping_updated=true;
                } else {a->mapped=false;a->mapping_reason=EXO_AFO_MAP_NO_HISTORY;}
            }
        }
        if(a->mapped&&(float)(t-a->event_us)*1e-6f>1.6f*a->event_period_s) {
            a->mapped=false;a->mapping_reason=EXO_AFO_MAP_EXPIRED;
        }
        values(a,o,&s->config);a->output=*o;
    }
    s->last_output_us=in->captured_us;s->last_sequence=in->sequence;
}
