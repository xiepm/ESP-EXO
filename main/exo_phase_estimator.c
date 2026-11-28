#include "exo_phase_estimator.h"
#include <math.h>
#include <string.h>

static bool forward(uint32_t value,uint32_t previous) {
    uint32_t d=value-previous;
    return d!=0 && d<UINT32_C(0x80000000);
}
static bool unit(float v) {return isfinite(v)&&v>=0&&v<=1;}
static bool age_ok(int64_t t,int64_t now,uint32_t maximum) {
    return t>0 && t<=now && (uint64_t)(now-t)<=maximum;
}
void exo_phase_input_default_policy(exo_phase_input_policy_t *p) {
    if(p)*p=(exo_phase_input_policy_t){.max_source_age_us=50000,
        .max_observation_age_us=100000,.max_event_age_us=600000,
        .max_prediction_horizon_us=50000,.allow_modelled_timing=true};
}
static bool phase_ok(const exo_observed_phase_t *p,const exo_motion_observation_side_t *s,
                     const exo_motion_observation_t *o,const exo_phase_input_policy_t *policy,
                     int64_t target,bool geometry) {
    if(!p->valid||!isfinite(p->phase_01)||p->phase_01<0||p->phase_01>=1||
       !isfinite(p->period_s)||p->period_s<=0||!unit(p->quality_01)||
       !age_ok(p->observed_us,target,policy->max_observation_age_us)||
       p->observed_us>s->source_timestamp_us||p->nominal_us<=0||p->nominal_us>s->source_timestamp_us||
       (uint64_t)(o->captured_us-p->observed_us)!=p->age_us||
       p->online_calibration_event_id||!p->period_event_id)
        return false;
    if(geometry)return p->time_basis==EXO_OBSERVATION_TIME_FILTER_CENTROID &&
        p->timing_model_only&&policy->allow_modelled_timing&&
        isfinite(p->filter_tau_s)&&p->filter_tau_s>=0&&p->normalization_event_id &&
        !p->anchor_event_id&&!(p->evidence_mask&EXO_EVIDENCE_PHASE_ANCHOR) &&
        (p->evidence_mask&(EXO_EVIDENCE_POSITION|EXO_EVIDENCE_PERIOD_EVENTS|EXO_EVIDENCE_CYCLE_NORMALIZATION))==
        (EXO_EVIDENCE_POSITION|EXO_EVIDENCE_PERIOD_EVENTS|EXO_EVIDENCE_CYCLE_NORMALIZATION);
    return p->time_basis==EXO_OBSERVATION_TIME_SOURCE_FRAME&&p->anchor_event_id &&
        p->observed_us==s->source_timestamp_us && p->nominal_us==p->observed_us &&
        (p->evidence_mask&(EXO_EVIDENCE_POSITION|EXO_EVIDENCE_PERIOD_EVENTS|EXO_EVIDENCE_PHASE_ANCHOR))==
        (EXO_EVIDENCE_POSITION|EXO_EVIDENCE_PERIOD_EVENTS|EXO_EVIDENCE_PHASE_ANCHOR);
}
bool exo_phase_estimator_prepare_input(exo_phase_input_cursor_t *cursor,
    const exo_phase_input_policy_t *policy,const exo_motion_observation_t *o,
    int64_t target,exo_phase_estimator_input_t *out) {
    if(out)memset(out,0,sizeof(*out));
    if(!cursor||!policy||!o||!out||o->schema!=EXO_MOTION_OBSERVATION_SCHEMA||
       o->clock_id!=EXO_OBSERVATION_CLOCK_MONOTONIC_US||!o->source_snapshot_sequence||
       !o->coordinate_epoch||o->phase_origin!=EXO_OBSERVATION_HIP_FLEXION_PEAK||
       !age_ok(o->captured_us,target,policy->max_prediction_horizon_us))return false;
    bool epoch_change=cursor->coordinate_epoch!=o->coordinate_epoch;
    if(cursor->captured_us && (o->captured_us<=cursor->captured_us||
       !forward(o->source_snapshot_sequence,cursor->sequence)||
       (epoch_change&&!forward(o->coordinate_epoch,cursor->coordinate_epoch))))return false;
    exo_phase_input_cursor_t next=*cursor;
    if(epoch_change)memset(next.side,0,sizeof(next.side));
    out->schema=EXO_PHASE_ESTIMATOR_INTERFACE_SCHEMA;
    out->target_us=target;out->observation=*o;
    for(unsigned i=0;i<2;i++) {
        const exo_motion_observation_side_t *s=&o->side[i];
        const exo_observed_event_package_t *pack=&s->event_package;
        const exo_geometry_event_t *e=&pack->own;
        const exo_motion_observation_side_t *other=&o->side[1-i];
        if(s->source_epoch!=o->coordinate_epoch||!s->source_count||
           !age_ok(s->source_timestamp_us,target,policy->max_source_age_us)||
           s->source_timestamp_us>o->captured_us) {
            out->rejection_flags[i]|=EXO_PHASE_INPUT_BAD_SOURCE;continue;
        }
        if(!s->new_sample || (next.side[i].source_us &&
           (s->source_timestamp_us<=next.side[i].source_us||!forward(s->source_count,next.side[i].count)))) {
            out->rejection_flags[i]|=EXO_PHASE_INPUT_NO_NEW_SOURCE;continue;
        }
        next.side[i].source_us=s->source_timestamp_us;next.side[i].count=s->source_count;
        if(phase_ok(&s->phase_time,s,o,policy,target,false))out->update_mask[i]|=EXO_PHASE_INPUT_TIME;
        else out->rejection_flags[i]|=EXO_PHASE_INPUT_TIME_REJECTED;
        if(phase_ok(&s->phase_geometry,s,o,policy,target,true))out->update_mask[i]|=EXO_PHASE_INPUT_GEOMETRY;
        else out->rejection_flags[i]|=EXO_PHASE_INPUT_GEOMETRY_REJECTED;
        if(e->kind!=EXO_GEOMETRY_NO_EVENT) {
            bool unseen=e->id>next.side[i].event_id;
            if(unseen)next.side[i].event_id=e->id;
            bool event_ok=unseen&&pack->source_epoch==s->source_epoch&&
                (e->kind==EXO_GEOMETRY_HIP_FLEXION_PEAK||e->kind==EXO_GEOMETRY_HIP_EXTENSION_PEAK)&&
                e->confirmed&&e->accepted&&!e->used_for_calibration&&unit(e->confidence)&&
                age_ok(e->te_us,target,policy->max_event_age_us)&&e->te_us<=e->tc_us&&
                e->tc_us==s->source_timestamp_us;
            if(event_ok)out->update_mask[i]|=EXO_PHASE_INPUT_EVENT;
            else out->rejection_flags[i]|=EXO_PHASE_INPUT_EVENT_REJECTED;
            if(pack->contralateral_available) {
                bool cross=event_ok&&(!pack->contralateral_timing_model_only||policy->allow_modelled_timing)&&pack->contralateral_source_epoch==s->source_epoch&&
                    pack->contralateral_source_count==other->source_count&&other->source_count&&
                    other->source_epoch==o->coordinate_epoch&&
                    age_ok(other->source_timestamp_us,target,policy->max_source_age_us)&&
                    other->source_timestamp_us<=o->captured_us&&
                    pack->contralateral_observed_us==e->te_us&&
                    isfinite(pack->contralateral_angle_deg)&&isfinite(pack->contralateral_velocity_deg_s)&&
                    unit(pack->contralateral_quality)&&unit(pack->combined_quality)&&
                    pack->support_mask&&!(pack->support_mask&~3U)&&
                    (!(pack->support_mask&1U)||(pack->period_available&&
                        isfinite(pack->period_ratio)&&pack->period_ratio>0));
                if(cross)out->update_mask[i]|=EXO_PHASE_INPUT_CROSS;
                else out->rejection_flags[i]|=EXO_PHASE_INPUT_CROSS_REJECTED;
            }
        }
    }
    next.sequence=o->source_snapshot_sequence;next.captured_us=o->captured_us;
    next.coordinate_epoch=o->coordinate_epoch;*cursor=next;
    return true;
}
void exo_phase_estimator_output_clear(exo_phase_estimator_output_t *out) {
    if(!out)return;
    memset(out,0,sizeof(*out));out->schema=EXO_PHASE_ESTIMATOR_INTERFACE_SCHEMA;
    out->phase_origin=EXO_OBSERVATION_HIP_FLEXION_PEAK;
    for(unsigned i=0;i<2;i++)out->side[i]=(exo_phase_estimate_side_t){
        .phase_01=NAN,.frequency_hz=NAN,.state=EXO_PHASE_ESTIMATOR_UNAVAILABLE,
        .dynamics={.frequency_rate_hz_s=NAN,.frequency_spread_hz=NAN,.phase_uncertainty_01=NAN,
            .event_residual_rms_01=NAN,.geometry_residual_rms_01=NAN,.correction_debt_01=NAN,
            .prediction_horizon_us=UINT32_MAX,.event_residual_age_us=UINT32_MAX,.geometry_residual_age_us=UINT32_MAX}};
}

/* Engineering defaults: 50 ms source age; 150 ms geometric freshness;
 * 1.5 cycles to invalidate, 3 to forget; no new cycle permission without an anchor.
 * These are not calibrated confidence intervals. */
#define PHASE_SOURCE_AGE_US 50000
#define PHASE_GEOMETRY_HOLD_US 150000
#define PHASE_HISTORY_US 300000
static float bounded(float x,float limit) {return fmaxf(-limit,fminf(limit,x));}
static uint32_t diagnostic_age(int64_t t,int64_t now) {
    if(t<=0||t>now)return UINT32_MAX;
    uint64_t d=(uint64_t)(now-t);return d>UINT32_MAX?UINT32_MAX:(uint32_t)d;
}
static void residual_update(float error,int64_t us,int64_t *previous,float *msq) {
    if(us<=*previous)return;
    *msq=*previous?.75f*(*msq)+.25f*error*error:error*error;*previous=us;
}
static float circular(double x) {return (float)(x-floor(x+.5));}
void exo_phase_estimator_init(exo_phase_estimator_t *s) {if(s)memset(s,0,sizeof(*s));}
static void restart(exo_phase_estimator_side_t *s,int64_t now,uint32_t reason) {
    bool seeded=s->ever_seeded;
    uint64_t id=s->event_id;
    memset(s,0,sizeof(*s));s->ever_seeded=seeded;s->event_id=id;
    s->restart_after_us=now;s->rejection_flags=reason;s->update_flags=EXO_PHASE_UPDATE_RESET;
}
/* Insert an exact-time knot, predicting from the preceding knot. Corrections
 * at te never compare against the phase at tc or the current control time. */
static int knot(exo_phase_estimator_side_t *s,int64_t t) {
    if(!s->count||t<s->history[0].us)return -1;
    unsigned i=0;
    while(i<s->count&&s->history[i].us<t)i++;
    if(i<s->count&&s->history[i].us==t)return (int)i;
    if(s->count==EXO_PHASE_HISTORY_CAPACITY) {
        if(i<=1)return -1;
        memmove(s->history,s->history+1,(--s->count)*sizeof(s->history[0]));i--;
    }
    exo_phase_knot_t previous=s->history[i-1];
    memmove(s->history+i+1,s->history+i,(s->count-i)*sizeof(s->history[0]));
    s->history[i]=(exo_phase_knot_t){t,previous.phase+
        previous.frequency*(double)(t-previous.us)*1e-6,previous.frequency};
    s->count++;return (int)i;
}
static void correct(exo_phase_estimator_side_t *s,unsigned at,float dp,float df) {
    int64_t t=s->history[at].us;
    /* Overlapping delayed updates share all later knots. Keep the whole
     * corrected trajectory within the supported cadence interval. */
    for(unsigned k=at;k<s->count;k++)
        df=fmaxf(1.f/3-s->history[k].frequency,fminf(1.f/.35f-s->history[k].frequency,df));
    for(unsigned k=at;k<s->count;k++) {
        s->history[k].phase+=dp+df*(double)(s->history[k].us-t)*1e-6;
        s->history[k].frequency+=df;
    }
}
static void geometry_update(exo_phase_estimator_side_t *s,const exo_observed_phase_t *p,int64_t now) {
    if(!(p->evidence_mask&EXO_EVIDENCE_TIME_MAPPING_VALIDATED)) {
        s->rate_us=0;s->rejection_flags|=EXO_PHASE_REJECT_DOMAIN;return;
    }
    s->mapped_geometry_seen=true;
    if(!p->valid||!age_ok(p->observed_us,now,100000)||!isfinite(p->phase_01)||
        p->phase_01<0||p->phase_01>=1||p->online_calibration_event_id||p->anchor_event_id) {
        s->rate_us=0;s->rejection_flags|=EXO_PHASE_REJECT_GEOMETRY;return;
    }
    if(!s->count||p->observed_us<=s->geometry_us)return;
    int at=knot(s,p->observed_us);
    if(at<0){s->rejection_flags|=EXO_PHASE_REJECT_HISTORY;return;}
    float error=circular(p->phase_01-s->history[at].phase);
    s->geometry_innovation=error;
    if(isfinite(error))residual_update(error,p->observed_us,&s->geometry_residual_us,&s->geometry_residual_msq);
    if(!isfinite(error)||fabsf(error)>.20f||!unit(p->quality_01)) {
        s->rate_us=0;s->rejection_flags|=EXO_PHASE_REJECT_GEOMETRY;return;
    }
    /* Correlated position evidence: no covariance multiplication, no A/B
     * independence claim, and B's period is never another frequency update. */
    float dt=s->geometry_us?(float)(p->observed_us-s->geometry_us)*1e-6f:.01f;
    float gain=1-expf(-fminf(dt,.05f)/.20f);
    float df=0;
    /* Only incremental motion in an explicitly calibrated time coordinate can
     * inform within-cycle tempo. Never reuse B.period_s as another measurement.
     * Discard the rate baseline whenever normalization or continuity changes. */
    int64_t span=p->observed_us-s->rate_us;
    if(!s->rate_us||s->rate_normalization_id!=p->normalization_event_id||span>200000) {
        s->rate_us=p->observed_us;s->rate_phase=p->phase_01;
        s->rate_normalization_id=p->normalization_event_id;
    } else if(span>=80000) {
        float dt_rate=span*1e-6f;
        float rate=circular(p->phase_01-s->rate_phase)/dt_rate;
        float old=s->history[at].frequency;
        if(rate>=1.f/3&&rate<=1.f/.35f&&fabsf(rate/old-1)<.4f) {
            df=bounded(.2f*p->quality_01*(rate-old),.8f*dt_rate);
            s->update_flags|=EXO_PHASE_UPDATE_GEOMETRY_RATE;
        }
        s->rate_us=p->observed_us;s->rate_phase=p->phase_01;
    }
    correct(s,(unsigned)at,bounded(gain*p->quality_01*error,.005f),df);
    s->geometry_us=p->observed_us;s->quality=p->quality_01;
    s->evidence_mask|=p->evidence_mask;s->update_flags|=EXO_PHASE_UPDATE_GEOMETRY;
}
static void event_update(exo_phase_estimator_side_t *s,
    const exo_observed_event_package_t *pack,bool cross,int64_t now) {
    const exo_geometry_event_t *e=&pack->own;
    if(e->id<=s->event_id)return;
    s->event_id=e->id;
    if(e->kind==EXO_GEOMETRY_HIP_EXTENSION_PEAK&&e->accepted&&e->confirmed&&
       age_ok(e->te_us,now,600000)&&e->tc_us>=e->te_us&&e->tc_us<=now)
        s->extension_us=e->te_us;
    /* Extension is real motion evidence, but not a universal half-stride anchor. */
    if(e->kind!=EXO_GEOMETRY_HIP_FLEXION_PEAK||!e->complete_cycle)return;
    float period=e->observed_period_s;
    if(!e->accepted||!e->confirmed||!age_ok(e->te_us,now,600000)||
        e->tc_us<e->te_us||e->tc_us>now||e->used_for_calibration||
        !isfinite(period)||period<.35f||period>3||!unit(e->confidence)||
        e->timing_resolution_us*1e-6f>.10f*period||
        !isfinite(e->excursion_deg)||e->excursion_deg<=0||e->cycle_start_us<=0||
        fabsf(period-(float)(e->te_us-e->cycle_start_us)*1e-6f)>.001f||
        e->te_us<=s->restart_after_us||e->te_us<=s->anchor_us||e->cycle_start_us<s->restart_after_us) {
        s->rejection_flags|=EXO_PHASE_REJECT_EVENT;return;
    }
    float frequency=1/period;
    if(now-e->te_us>250000) {
        /* Too late for a reliable phase anchor: consume once, and update only
         * cadence at NOW if consistent with the live state. Never re-arm. */
        if(s->count&&fabsf(frequency/s->history[s->count-1].frequency-1)<.4f) {
            unsigned at=s->count-1;
            correct(s,at,0,bounded(.25f*(frequency-s->history[at].frequency),.1f));
            s->update_flags|=EXO_PHASE_UPDATE_LATE_PERIOD;
        }
        s->rejection_flags|=EXO_PHASE_REJECT_HISTORY;return;
    }
    if(!s->count) {
        s->history[0]=(exo_phase_knot_t){e->te_us,0,frequency};s->count=1;
        s->ever_seeded=true;s->accepted_cycles=1;s->update_flags|=EXO_PHASE_UPDATE_SEED;
        (void)knot(s,now);
    } else {
        int at=knot(s,e->te_us);
        if(at<0){s->rejection_flags|=EXO_PHASE_REJECT_HISTORY;return;}
        float error=circular(-s->history[at].phase);
        s->event_innovation=error;
        if(isfinite(error))residual_update(error,e->te_us,&s->event_residual_us,&s->event_residual_msq);
        float old=s->history[at].frequency;
        /* A moderate phase residual may be model lag, not a false peak.
         * Require actual intervening extension, comparable excursion, precise
         * event timing and plausible tempo before accepting it. Contralateral
         * motion never substitutes for this leg's physical evidence. */
        /* Confidence already combines excursion and cadence deviation. Do not
         * veto again on this score after checking the physical evidence below;
         * use it as an update weight and report it for inspection. */
        bool supported=s->accepted_cycles>=2&&fabsf(error)<=.35f&&fabsf(frequency/old-1)<=.40f&&
            s->excursion_deg>0&&
            e->excursion_deg>=.65f*s->excursion_deg&&e->excursion_deg<=1.65f*s->excursion_deg&&
            e->timing_resolution_us>0&&e->timing_resolution_us*1e-6f<=.05f*period&&
            e->cycle_start_us>=s->anchor_us&&s->extension_us>e->cycle_start_us&&s->extension_us<e->te_us;
        if((fabsf(error)>.20f&&!supported)||fabsf(frequency/old-1)>.40f) {
            bool consistent=s->outlier_us>0&&e->cycle_start_us==s->outlier_us&&
                fabsf(frequency/s->outlier_frequency-1)<.15f;
            s->outlier_us=e->te_us;s->outlier_frequency=frequency;
            if(!consistent){s->rejection_flags|=EXO_PHASE_REJECT_OUTLIER;return;}
            /* Two consecutive full excursions support a new cadence, but this
             * is an explicit reacquisition, never a live phase teleport. */
            restart(s,e->cycle_start_us,EXO_PHASE_REJECT_OUTLIER);
            s->history[0]=(exo_phase_knot_t){e->te_us,0,frequency};s->count=1;
            s->ever_seeded=true;s->accepted_cycles=1;
            s->update_flags|=EXO_PHASE_UPDATE_SEED;(void)knot(s,now);
        } else {
            s->outlier_us=0;
            /* C supports THIS event; timing resolution reduces its influence.
             * It is not an independent second phase observation. */
            float support=cross&&unit(pack->combined_quality)?pack->combined_quality:e->confidence;
            support/=1+10*e->timing_resolution_us*1e-6f/period;
            float change=fabsf(frequency/old-1);
            float gain=fmaxf(.25f,fminf(.85f,4*change));
            float df=bounded(gain*(frequency-old),.30f);
            float dp=bounded(.6f*support*error,.03f);
            correct(s,(unsigned)at,dp,df);
            if(supported&&fabsf(error)>.20f) {
                s->slew_debt=fmax(-.25,fmin(.25,s->slew_debt+.6f*support*error-dp));
                s->update_flags|=EXO_PHASE_UPDATE_SUPPORTED_EVENT;
            }
            if(s->accepted_cycles<255)s->accepted_cycles++;
        }
    }
    int anchor=knot(s,e->te_us);
    s->anchor_cycle=anchor>=0?floor(s->history[anchor].phase+.5):0;
    /* A period measures the mean frequency at its interval midpoint. Using
     * confirmation time would turn variable detector latency into acceleration.
     * Reset the rate baseline across skipped/reacquired cycles. */
    int64_t midpoint=e->cycle_start_us+(e->te_us-e->cycle_start_us)/2;
    bool contiguous=s->frequency_midpoint_us>0&&e->cycle_start_us==s->anchor_us&&midpoint>s->frequency_midpoint_us;
    if(contiguous) {
        float measured_rate=(frequency-s->measured_frequency)/((midpoint-s->frequency_midpoint_us)*1e-6f);
        s->frequency_rate=s->rate_valid?.5f*s->frequency_rate+.5f*measured_rate:measured_rate;
        s->rate_valid=true;
        float d=frequency-s->frequency_mean;
        s->frequency_mean+=.25f*d;
        s->frequency_variance=.75f*(s->frequency_variance+.25f*d*d);
    } else {
        s->frequency_mean=frequency;s->frequency_variance=0;s->rate_valid=false;s->frequency_rate=0;
    }
    s->measured_frequency=frequency;s->frequency_midpoint_us=midpoint;
    s->timing_error_01=e->timing_resolution_us*1e-6f/period;
    s->event_confirmation_delay_us=(uint32_t)(e->tc_us-e->te_us);
    s->event_quality=e->confidence;
    s->anchor_period_s=period;
    s->update_flags|=EXO_PHASE_UPDATE_EVENT;
    s->anchor_us=e->te_us;s->anchor_event_id=e->id;s->excursion_deg=e->excursion_deg;
    s->evidence_mask|=EXO_EVIDENCE_POSITION|EXO_EVIDENCE_PERIOD_EVENTS|EXO_EVIDENCE_PHASE_ANCHOR;
}
bool exo_phase_estimator_update(exo_phase_estimator_t *s,
    const exo_phase_estimator_input_t *in,exo_phase_estimator_output_t *out) {
    exo_phase_estimator_output_clear(out);
    if(!s||!in||!out)return false;
    const exo_motion_observation_t *o=&in->observation;
    bool valid=in->schema==EXO_PHASE_ESTIMATOR_INTERFACE_SCHEMA&&
        o->schema==EXO_MOTION_OBSERVATION_SCHEMA&&o->clock_id==EXO_OBSERVATION_CLOCK_MONOTONIC_US&&
        o->phase_origin==EXO_OBSERVATION_HIP_FLEXION_PEAK&&o->coordinate_epoch&&
        age_ok(o->captured_us,in->target_us,50000)&&in->target_us>s->target_us&&
        o->source_snapshot_sequence&&(!s->sequence||forward(o->source_snapshot_sequence,s->sequence))&&
        (!s->coordinate_epoch||o->coordinate_epoch==s->coordinate_epoch||
         forward(o->coordinate_epoch,s->coordinate_epoch));
    if(!valid) {
        for(unsigned i=0;i<2;i++) {
            restart(&s->side[i],s->target_us,EXO_PHASE_REJECT_CLOCK);
            out->side[i].state=EXO_PHASE_ESTIMATOR_REACQUIRE;
            out->side[i].rejection_flags=EXO_PHASE_REJECT_CLOCK;
            out->side[i].update_flags=EXO_PHASE_UPDATE_RESET;
        }
        return false;
    }
    bool coordinate_changed=s->coordinate_epoch&&s->coordinate_epoch!=o->coordinate_epoch;
    if(coordinate_changed) {
        for(unsigned i=0;i<2;i++) {
            restart(&s->side[i],in->target_us,EXO_PHASE_REJECT_SOURCE);
            s->side[i].event_id=0; /* event IDs are scoped by coordinate epoch */
        }
    }
    s->coordinate_epoch=o->coordinate_epoch;s->sequence=o->source_snapshot_sequence;
    s->target_us=in->target_us;
    out->coordinate_epoch=s->coordinate_epoch;out->source_snapshot_sequence=s->sequence;
    for(unsigned i=0;i<2;i++) {
        exo_phase_estimator_side_t *a=&s->side[i];
        exo_phase_estimate_side_t *r=&out->side[i];
        const exo_motion_observation_side_t *v=&o->side[i];
        double previous_phase=a->published_phase;
        float prediction=a->published_us&&a->count?
            a->history[a->count-1].frequency*(s->target_us-a->published_us)*1e-6f:0;
        bool continuous=a->published_us>0;
        a->rejection_flags=0;a->update_flags=coordinate_changed?EXO_PHASE_UPDATE_RESET:
            continuous?EXO_PHASE_UPDATE_PREDICT:0;
        const uint32_t hard=EXO_GEOMETRY_INVALID|EXO_GEOMETRY_SIGNATURE|EXO_GEOMETRY_STALE|
            EXO_GEOMETRY_EPOCH|EXO_GEOMETRY_GAP|EXO_GEOMETRY_POSITION_JUMP;
        bool source=!(in->rejection_flags[i]&EXO_PHASE_INPUT_BAD_SOURCE)&&
            !(v->observation_quality.rejection_flags&hard)&&v->source_epoch==s->coordinate_epoch&&
            age_ok(v->source_timestamp_us,s->target_us,PHASE_SOURCE_AGE_US)&&
            v->source_timestamp_us>=a->source_us;
        if(!source)restart(a,s->target_us,EXO_PHASE_REJECT_SOURCE);
        else {
            a->source_us=v->source_timestamp_us;
            if(a->count) {
                /* Freshness comes from the last accepted physical interval;
                 * a B rate correction must not move the evidence deadline. */
                /* Soft event loss closes the output but retains history and
                 * the epoch boundary. Do not discard the next complete cycle
                 * just because its start preceded this timeout. Hard source
                 * faults above still reset immediately; prolonged loss resets. */
                if((s->target_us-a->anchor_us)*1e-6>3*a->anchor_period_s)
                    restart(a,s->target_us,EXO_PHASE_REJECT_TIMEOUT);
                else (void)knot(a,s->target_us);
            }
            bool event=(in->update_mask[i]&EXO_PHASE_INPUT_EVENT)!=0;
            bool geom=(in->update_mask[i]&EXO_PHASE_INPUT_GEOMETRY)!=0;
            if(!geom)a->rate_us=0;
            /* Apply delivered evidence chronologically, including the case
             * where the confirmed event is older than today's B observation. */
            if(event&&(!geom||v->event_package.own.te_us<=v->phase_geometry.observed_us))
                event_update(a,&v->event_package,(in->update_mask[i]&EXO_PHASE_INPUT_CROSS)!=0,s->target_us);
            if(geom)geometry_update(a,&v->phase_geometry,s->target_us);
            if(event&&geom&&v->event_package.own.te_us>v->phase_geometry.observed_us)
                event_update(a,&v->event_package,(in->update_mask[i]&EXO_PHASE_INPUT_CROSS)!=0,s->target_us);
        }
        r->phase_timestamp_us=s->target_us;r->last_observation_us=a->geometry_us;
        r->anchor_us=a->anchor_us;r->anchor_event_id=a->anchor_event_id;
        r->excursion_deg=a->excursion_deg;r->accepted_cycles=a->accepted_cycles;
        r->evidence_mask=a->evidence_mask;r->rejection_flags=a->rejection_flags;
        r->geometry_innovation=a->geometry_innovation;r->event_innovation=a->event_innovation;
        r->state=a->ever_seeded?EXO_PHASE_ESTIMATOR_REACQUIRE:EXO_PHASE_ESTIMATOR_UNAVAILABLE;
        if(a->count) {
            exo_phase_knot_t *last=&a->history[a->count-1];
            /* Never reverse a live phase as delayed corrections arrive. The
             * current state (not a separate display phase) advances at 0.25..2
             * times the estimated rate; normal 1->0 wrap remains visible. */
            if(a->published_us) {
                double step=last->frequency*(s->target_us-a->published_us)*1e-6;
                /* A delayed negative correction cannot undo a published
                 * output. Carry the unapplied part forward instead of silently
                 * discarding it at every event and accumulating phase lead. */
                double repay=fmax(-.5*step,fmin(.5*step,a->slew_debt));
                last->phase+=repay;a->slew_debt-=repay;
                double advance=last->phase-a->published_phase;
                double limited=fmax(.25*step,fmin(2*step,advance));
                if(fabs(limited-advance)>1e-9)a->update_flags|=EXO_PHASE_UPDATE_SLEW;
                a->slew_debt=fmax(-.25,fmin(.25,a->slew_debt+advance-limited));
                if(fabs(repay)>1e-9)a->update_flags|=EXO_PHASE_UPDATE_SLEW;
                last->phase=a->published_phase+limited;
            }
            r->delta_valid=continuous&&!(a->update_flags&(EXO_PHASE_UPDATE_RESET|EXO_PHASE_UPDATE_SEED));
            if(r->delta_valid) {
                r->prediction_delta=prediction;
                r->correction_delta=(float)(last->phase-previous_phase)-prediction;
            }
            a->published_us=s->target_us;a->published_phase=last->phase;
            r->phase_01=(float)(last->phase-floor(last->phase));
            if(r->phase_01>=1)r->phase_01=0;
            r->frequency_hz=last->frequency;r->predicted=a->geometry_us!=s->target_us;
            bool geometry_fresh=age_ok(a->geometry_us,s->target_us,PHASE_GEOMETRY_HOLD_US);
            r->quality_01=geometry_fresh?fminf(a->quality,a->event_quality):a->event_quality;
            r->state=a->accepted_cycles<2?EXO_PHASE_ESTIMATOR_ACQUIRING:
                geometry_fresh||!a->mapped_geometry_seen?EXO_PHASE_ESTIMATOR_LOCKED:EXO_PHASE_ESTIMATOR_DEGRADED;
            r->valid=a->accepted_cycles>=2;
            if((s->target_us-a->anchor_us)*1e-6>1.5*a->anchor_period_s) {
                r->valid=false;r->state=EXO_PHASE_ESTIMATOR_DEGRADED;
                a->update_flags|=EXO_PHASE_UPDATE_SOFT_TIMEOUT;
                r->rejection_flags|=EXO_PHASE_REJECT_TIMEOUT;
            }
            if(!geometry_fresh)a->update_flags|=EXO_PHASE_UPDATE_EVENT_ONLY;
            /* Predictions may be inspected beyond a stride, but cannot start
             * another assistance cycle without a newly accepted flexion peak. */
            if(last->phase>=a->anchor_cycle+1-1e-6) {
                r->valid=false;a->update_flags|=EXO_PHASE_UPDATE_CYCLE_WAIT;
            }
            if(last->phase<a->anchor_cycle) {
                r->valid=false;a->update_flags|=EXO_PHASE_UPDATE_ANCHOR_SETTLE;
            }
            exo_phase_dynamics_t *d=&r->dynamics;
            d->flags=EXO_PHASE_DYNAMIC_AVAILABLE;
            d->mode=geometry_fresh?EXO_PHASE_EVIDENCE_GEOMETRY_FUSED:
                a->mapped_geometry_seen?EXO_PHASE_EVIDENCE_GEOMETRY_STALE:EXO_PHASE_EVIDENCE_EVENT_ONLY;
            d->frequency_spread_hz=sqrtf(fmaxf(0,a->frequency_variance));
            d->prediction_horizon_us=diagnostic_age(a->geometry_us>a->anchor_us?a->geometry_us:a->anchor_us,s->target_us);
            d->event_residual_age_us=diagnostic_age(a->event_residual_us,s->target_us);
            d->geometry_residual_age_us=diagnostic_age(a->geometry_residual_us,s->target_us);
            d->event_confirmation_delay_us=a->event_confirmation_delay_us;
            d->correction_debt_01=(float)a->slew_debt;
            if(a->event_residual_us) {
                d->flags|=EXO_PHASE_DYNAMIC_EVENT_RESIDUAL;
                d->event_residual_rms_01=sqrtf(a->event_residual_msq);
            }
            if(a->geometry_residual_us) {
                d->flags|=EXO_PHASE_DYNAMIC_GEOMETRY_RESIDUAL;
                d->geometry_residual_rms_01=sqrtf(a->geometry_residual_msq);
            }
            if(a->rate_valid&&(s->target_us-a->anchor_us)*1e-6<=1.5*a->anchor_period_s) {
                d->flags|=EXO_PHASE_DYNAMIC_RATE_VALID;d->frequency_rate_hz_s=a->frequency_rate;
            }
            /* Conservative diagnostic budget: last event timing/residual +
             * tempo mismatch accumulated since evidence + outstanding slew.
             * Do not reduce it by treating A and B as independent sensors. */
            float horizon=d->prediction_horizon_us*1e-6f;
            float baseline=fmaxf(a->timing_error_01,sqrtf(a->event_residual_msq));
            if(geometry_fresh)baseline=fmaxf(baseline,sqrtf(a->geometry_residual_msq));
            float tempo_error=fmaxf(d->frequency_spread_hz,fabsf(last->frequency-a->measured_frequency));
            d->phase_uncertainty_01=fminf(.5f,baseline+tempo_error*horizon+fabsf((float)a->slew_debt));
            while(a->count>1&&a->history[1].us<s->target_us-PHASE_HISTORY_US)
                memmove(a->history,a->history+1,(--a->count)*sizeof(a->history[0]));
        }
        r->update_flags=a->update_flags;
    }
    return true;
}
