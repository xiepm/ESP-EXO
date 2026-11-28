#include "exo_event_validator.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
static uint32_t plateau_resolution(int64_t span,uint32_t sample) {
    uint64_t total=(uint64_t)span+sample;
    return total>UINT32_MAX?UINT32_MAX:(uint32_t)total;
}
static int64_t refine(const exo_event_validator_t *s,int64_t t,float q,bool maximum){
    int64_t d1=s->previous_us-s->previous2_us,d2=t-s->previous_us;
    if(d1<=0||d2<=0)return s->previous_us;
    /* Quadratic through unequal-time samples, with the vertex constrained to
     * the neighbouring half-intervals. No equal-sampling assumption. */
    double left=(s->previous_q-s->previous2_q)/(double)d1;
    double right=(q-s->previous_q)/(double)d2;
    double a=(right-left)/(d1+d2),b=left+a*d1;
    if(!isfinite(a)||fabs(a)<1e-20||(maximum?a>=0:a<=0))return s->previous_us;
    double offset=-b/(2*a);
    if(offset<-.5*d1||offset>.5*d2)return s->previous_us;
    return s->previous_us+(int64_t)llround(offset);
}
exo_geometry_event_t exo_event_validator_update(exo_event_validator_t *s,const exo_event_validator_config_t *c,int64_t t,float q,float v,float dt){
    exo_geometry_event_t e={0};
    if(!s||!c||t<=0||!isfinite(q)||!isfinite(v)||!isfinite(dt)||dt<0||
       (s->initialized&&(t<=s->previous_us||dt<=0)))return e;
    if(!s->initialized){uint64_t id=s->event_id;memset(s,0,sizeof(*s));s->event_id=id;
        s->initialized=true;s->hi=s->lo=s->cycle_min=s->cycle_max=q;
        s->previous_q=s->previous2_q=q;s->hi_start_us=s->lo_start_us=t;
        s->hi_us=s->lo_us=s->previous_us=s->previous2_us=t;return e;}
    uint32_t resolution=(uint32_t)(t-s->previous_us);
    if(q>s->hi){s->hi=q;s->hi_us=s->hi_start_us=t;s->hi_resolution_us=resolution;}
    else if(q==s->hi){s->hi_us=s->hi_start_us+(t-s->hi_start_us)/2;
        s->hi_resolution_us=plateau_resolution(t-s->hi_start_us,resolution);}
    else if(s->hi_us==s->previous_us&&s->previous2_us<s->previous_us){
        s->hi_us=refine(s,t,q,true);if(resolution>s->hi_resolution_us)s->hi_resolution_us=resolution;}
    if(q<s->lo){s->lo=q;s->lo_us=s->lo_start_us=t;s->lo_resolution_us=resolution;}
    else if(q==s->lo){s->lo_us=s->lo_start_us+(t-s->lo_start_us)/2;
        s->lo_resolution_us=plateau_resolution(t-s->lo_start_us,resolution);}
    else if(s->lo_us==s->previous_us&&s->previous2_us<s->previous_us){
        s->lo_us=refine(s,t,q,false);if(resolution>s->lo_resolution_us)s->lo_resolution_us=resolution;}
    s->cycle_min=fminf(s->cycle_min,q);s->cycle_max=fmaxf(s->cycle_max,q);
    s->velocity_integral+=v*dt;s->time_integral+=dt;
    float excursion=s->hi-s->lo;
    if(s->trend>=0&&v<-c->trend_deg_s&&s->hi-q>=c->reversal_deg&&excursion>=c->excursion_deg){
        e.kind=EXO_GEOMETRY_HIP_FLEXION_PEAK;e.te_us=s->hi_us;e.reversal_deg=s->hi-q;s->trend=-1;s->lo=q;s->lo_us=s->lo_start_us=t;
    }else if(s->trend<=0&&v>c->trend_deg_s&&q-s->lo>=c->reversal_deg&&excursion>=c->excursion_deg){
        e.kind=EXO_GEOMETRY_HIP_EXTENSION_PEAK;e.te_us=s->lo_us;e.reversal_deg=q-s->lo;s->trend=1;s->hi=q;s->hi_us=s->hi_start_us=t;
    }
    if(e.kind){
        e.id=++s->event_id;e.candidate=e.confirmed=true;e.tc_us=t;
        e.timing_resolution_us=e.kind==EXO_GEOMETRY_HIP_FLEXION_PEAK?s->hi_resolution_us:s->lo_resolution_us;
        e.excursion_deg=excursion;
        e.excursion_quality=fminf(1,excursion/(2*c->excursion_deg));
        e.period_quality=1;
        if(e.kind==EXO_GEOMETRY_HIP_FLEXION_PEAK){
            float period=(float)(e.te_us-s->last_flex_us)*1e-6f;
            e.cycle_start_us=s->last_flex_us;
            /* Two consecutive full-excursion short intervals can be a real
             * cadence increase. Rejecting every short interval would lock to
             * half the new frequency indefinitely. */
            bool faster=false;
            if(s->short_flex_us>0){
                float next=(float)(e.te_us-s->short_flex_us)*1e-6f;
                if(next>=c->min_period_s&&next<=c->max_period_s&&
                   fabsf(next-s->short_period_s)<=.25f*s->short_period_s){
                    faster=true;period=next;e.cycle_start_us=s->short_flex_us;
                }
            }
            e.observed_period_s=s->have_flex?period:0;
            if(!s->have_flex){e.accepted=true;s->have_flex=true;}
            else if(s->accepted_excursion>0&&excursion<.45f*s->accepted_excursion){
                e.rejection_flags=EXO_EVENT_LOW_PROMINENCE;e.period_quality=0;
            }else if(period<c->min_period_s||
                    (!faster&&s->period_s>0&&period<.55f*s->period_s)){
                /* Consume the reversal but preserve the accepted stride anchor.
                 * A short local rebound must not restart the time clock. */
                e.rejection_flags=period<c->min_period_s?EXO_EVENT_PERIOD_SHORT:EXO_EVENT_LOCAL_REBOUND;
                e.period_quality=0;
                if(period>=c->min_period_s){s->short_flex_us=e.te_us;s->short_period_s=period;}
            }else if(period<=c->max_period_s){
                e.accepted=e.complete_cycle=true;
                e.period_quality=s->period_s>0?fmaxf(0,1-fabsf(period-s->period_s)/s->period_s):1;
                float change=s->period_s>0?fabsf(period/s->period_s-1):0;
                float alpha=fmaxf(c->period_alpha,fminf(.8f,4*change));
                if(faster)alpha=fmaxf(.6f,alpha);
                s->period_s=s->accepted_cycles?s->period_s+alpha*(period-s->period_s):period;
                s->accepted_excursion=excursion;
                if(s->accepted_cycles<1000000)s->accepted_cycles++;
                e.cycle_min=s->cycle_min;e.cycle_max=s->cycle_max;
                e.cycle_velocity_mean=s->time_integral>0?(float)(s->velocity_integral/s->time_integral):0;
            }else{
                /* A gap invalidates the old period. This peak is only a new
                 * acquisition anchor; it is not a completed trusted cycle. */
                e.rejection_flags=EXO_EVENT_PERIOD_LONG;e.period_quality=0;
                s->period_s=0;s->accepted_cycles=0;s->accepted_excursion=0;
            }
            if(e.accepted||(e.rejection_flags&EXO_EVENT_PERIOD_LONG)){
                s->last_flex_us=e.te_us;s->cycle_min=s->cycle_max=q;
                s->velocity_integral=s->time_integral=0;
                s->short_flex_us=0;s->short_period_s=0;
            }
        }else {e.accepted=true;s->last_extension_us=e.te_us;}
        e.confidence=e.accepted?e.excursion_quality*e.period_quality:0;
    }
    e.period_s=s->period_s;
    s->previous2_q=s->previous_q;s->previous2_us=s->previous_us;s->previous_q=q;s->previous_us=t;
    return e;
}
