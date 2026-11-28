#include "exo_phase_trace.h"
#include <math.h>
#include <string.h>
static void u32(uint16_t *w,uint32_t v){w[0]=(uint16_t)v;w[1]=(uint16_t)(v>>16);}
static void u64(uint16_t *w,uint64_t v){for(unsigned i=0;i<4;i++)w[i]=(uint16_t)(v>>(16*i));}
static void f32(uint16_t *w,float v){uint32_t bits;memcpy(&bits,&v,4);u32(w,bits);}
static void increment(uint16_t *v){if(*v<UINT16_MAX)(*v)++;}
static void drain(exo_phase_trace_t *s) {
    s->ticks=0;s->start_sequence=0;
    for(unsigned i=0;i<2;i++) {
        s->count[i]=s->lost[i]=s->geometry[i]=s->anchors[i]=s->changes[i]=s->resets[i]=0;
        s->update_flags[i]=s->reject_flags[i]=0;s->prediction[i]=s->correction[i]=0;
        s->delta_valid[i]=true;
        s->max_backward[i]=0;s->max_backward_us[i]=0;s->reversal_states[i]=0;
    }
}
void exo_phase_trace_collect(exo_phase_trace_t *s,uint16_t stream,
    const exo_observation_runtime_snapshot_t *in,bool diag,const uint16_t diagnostic[2][EXO_ASSIST_DIAG_WORDS]) {
    if(!s||!stream||!in)return;
    if(s->stream!=stream){memset(s,0,sizeof(*s));s->stream=stream;drain(s);}
    const exo_motion_observation_t *o=&in->observation;
    if(!o->source_snapshot_sequence||s->last_sequence==o->source_snapshot_sequence)return;
    if(!s->start_sequence)s->start_sequence=o->source_snapshot_sequence;
    if(s->last_sequence&&o->source_snapshot_sequence-s->last_sequence!=1)
        s->delta_valid[0]=s->delta_valid[1]=false;
    if(s->epoch!=o->coordinate_epoch)memset(s->last_event,0,sizeof(s->last_event));
    s->epoch=o->coordinate_epoch;s->last_sequence=o->source_snapshot_sequence;increment(&s->ticks);
    for(unsigned i=0;i<2;i++) {
        const exo_motion_observation_side_t *v=&o->side[i];
        const exo_phase_estimate_side_t *e=&in->estimate.side[i];
        const exo_phase_control_side_t *c=&in->control.side[i];
        bool resetting=(e->update_flags&EXO_PHASE_UPDATE_RESET)!=0;
        if(resetting) {
            uint8_t *p=s->reset_latch[i];
            if(!s->resetting[i]) {
                if(s->reset_count[i]<UINT16_MAX)s->reset_count[i]++;
                memset(p,0,EXO_PRIORITY_BYTES);
                exo_priority_u32(p+1,(uint32_t)(o->captured_us/1000));
                p[5]=(uint8_t)s->reset_count[i];p[6]=(uint8_t)(s->reset_count[i]>>8);
            }
            p[0]|=(uint8_t)(64|(s->reset_count[i]==UINT16_MAX?128:0)|(in->input_rejection_flags[i]&63));
            p[7]|=(uint8_t)e->rejection_flags;
            uint32_t reasons=v->observation_quality.rejection_flags;
            for(unsigned k=0;k<3;k++)p[8+k]|=(uint8_t)(reasons>>(8*k));
        }
        s->resetting[i]=resetting;
        uint16_t *w=s->base[i];memset(w,0,EXO_PHASE_TRACE_BASE_WORDS*sizeof(*w));
        bool current=in->estimate.source_snapshot_sequence==o->source_snapshot_sequence&&
            in->control.sequence==o->source_snapshot_sequence&&in->control.control_us==o->captured_us;
        w[0]=3;w[2]=(uint16_t)(current|(v->phase_time.valid<<1)|(v->phase_geometry.valid<<2)|
            (c->estimate.valid<<3)|(c->assist_allowed<<4)|(e->predicted<<5)|(diag<<6)|
            (v->phase_geometry.timing_model_only<<8)|(c->phase_gate_bypassed<<9));
        u32(w+4,o->source_snapshot_sequence);u32(w+6,o->coordinate_epoch);u32(w+8,in->control.permit_epoch);
        u64(w+10,(uint64_t)o->captured_us);u64(w+14,(uint64_t)v->source_timestamp_us);
        u64(w+18,(uint64_t)v->phase_time.observed_us);u64(w+22,(uint64_t)v->phase_geometry.observed_us);
        u64(w+26,(uint64_t)e->last_observation_us);u64(w+30,(uint64_t)e->anchor_us);u64(w+34,e->anchor_event_id);
        u32(w+38,v->source_count);
        const float values[]={v->phase_time.phase_01,v->phase_geometry.phase_01,e->phase_01,e->frequency_hz,
            e->quality_01,v->phase_time.period_s,v->phase_geometry.period_s,v->phase_geometry.quality_01,
            e->geometry_innovation,e->event_innovation};
        for(unsigned k=0;k<10;k++)f32(w+40+2*k,values[k]);
        u32(w+60,in->input_rejection_flags[i]);u32(w+62,e->rejection_flags);
        u32(w+64,v->observation_quality.rejection_flags);u32(w+66,c->inhibit_reasons);
        w[68]=(uint16_t)e->state;w[69]=(uint16_t)c->motion;u32(w+70,e->evidence_mask);
        u64(w+72,v->phase_geometry.normalization_event_id);u64(w+76,v->phase_geometry.period_event_id);
        u64(w+80,v->phase_time.anchor_event_id);
        const exo_geometry_diagnostic_t *g=&v->geometry_diagnostic;
        const float portrait[]={g->x,g->y,g->radius,g->center,g->amplitude,g->velocity_center,
            g->period_s,g->raw_phase,g->backward_cycle};
        for(unsigned k=0;k<9;k++)f32(w+140+2*k,g->available?portrait[k]:NAN);
        u32(w+158,g->backward_duration_us);w[164]=g->reversal_state;w[166]=g->available;
        if(g->available) {
            s->max_backward[i]=fmaxf(s->max_backward[i],g->backward_cycle);
            if(g->backward_duration_us>s->max_backward_us[i])s->max_backward_us[i]=g->backward_duration_us;
            s->reversal_states[i]|=(uint16_t)(1U<<g->reversal_state);
        }
        const exo_phase_dynamics_t *d=&e->dynamics;
        w[170]=d->flags;w[171]=(uint16_t)d->mode;
        f32(w+172,d->frequency_rate_hz_s);f32(w+174,d->frequency_spread_hz);f32(w+176,d->phase_uncertainty_01);
        u32(w+178,d->prediction_horizon_us);u32(w+180,d->event_residual_age_us);u32(w+182,d->geometry_residual_age_us);
        u32(w+184,d->event_confirmation_delay_us);
        f32(w+186,d->event_residual_rms_01);f32(w+188,d->geometry_residual_rms_01);f32(w+190,d->correction_debt_01);
        if(diag&&diagnostic)memcpy(w+100,diagnostic[i],EXO_ASSIST_DIAG_WORDS*sizeof(*w));
        s->delta_valid[i]&=e->delta_valid&&current&&!(e->update_flags&EXO_PHASE_UPDATE_RESET);
        s->prediction[i]+=e->prediction_delta;s->correction[i]+=e->correction_delta;
        s->update_flags[i]|=e->update_flags;s->reject_flags[i]|=e->rejection_flags;
        if(e->update_flags&EXO_PHASE_UPDATE_GEOMETRY)increment(&s->geometry[i]);
        if(e->update_flags&EXO_PHASE_UPDATE_EVENT)increment(&s->anchors[i]);
        if(e->update_flags&EXO_PHASE_UPDATE_RESET)increment(&s->resets[i]);
        if(s->have_state&&s->state[i]!=(uint8_t)e->state)increment(&s->changes[i]);
        s->state[i]=(uint8_t)e->state;
        const exo_geometry_event_t *event=&v->event_package.own;
        if(event->kind&&event->id>s->last_event[i]) {
            s->last_event[i]=event->id;
            if(s->count[i]>=EXO_PHASE_TRACE_EVENTS){increment(&s->lost[i]);continue;}
            uint16_t *ew=s->events[i][s->count[i]++];
            u64(ew,event->id);u64(ew+4,(uint64_t)event->te_us);u64(ew+8,(uint64_t)event->tc_us);
            u64(ew+12,(uint64_t)event->cycle_start_us);f32(ew+16,event->observed_period_s);f32(ew+18,event->excursion_deg);
            ew[20]=(uint16_t)(event->kind|(event->accepted<<4)|(event->confirmed<<5)|
                (event->complete_cycle<<6)|(event->used_for_calibration<<7));
            /* Reserved high byte: sampling resolution rounded UP to 4 ms;
             * 0 = unknown (old recordings), 255 = saturated. */
            uint32_t resolution=(uint32_t)(((uint64_t)event->timing_resolution_us+3999)/4000);
            ew[20]|=(uint16_t)((resolution>255?255:resolution)<<8);
            ew[21]=isfinite(event->confidence)?(uint16_t)lroundf(fmaxf(0,fminf(1,event->confidence))*10000):UINT16_MAX;
            u32(ew+22,event->rejection_flags);u32(ew+24,o->source_snapshot_sequence);u32(ew+26,o->coordinate_epoch);
        }
    }
    s->have_state=true;
}
void exo_phase_reset_pack(void *context,uint8_t words[2][EXO_PRIORITY_BYTES]) {
    exo_phase_trace_t *s=context;if(s&&words)memcpy(words,s->reset_latch,sizeof(s->reset_latch));
}
void exo_phase_trace_pack(void *context,uint16_t words[2][EXO_PHASE_TRACE_WORDS]) {
    exo_phase_trace_t *s=context;if(!s||!words)return;
    memset(words,0,2*EXO_PHASE_TRACE_WORDS*sizeof(uint16_t));
    for(unsigned i=0;i<2;i++) {
        uint16_t *w=words[i];memcpy(w,s->base[i],sizeof(s->base[i]));
        w[1]=(uint16_t)(((EXO_PHASE_TRACE_BASE_WORDS+s->count[i]*EXO_PHASE_TRACE_EVENT_WORDS+4)/5)*5);
        w[2]|=(uint16_t)(s->delta_valid[i]<<7);w[3]=(uint16_t)s->count[i];
        u32(w+84,s->start_sequence);w[86]=s->ticks;w[87]=s->lost[i];w[88]=s->geometry[i];w[89]=s->anchors[i];
        f32(w+90,s->prediction[i]);f32(w+92,s->correction[i]);u32(w+94,s->update_flags[i]);u32(w+96,s->reject_flags[i]);
        w[98]=s->changes[i];w[99]=s->resets[i];
        f32(w+160,s->max_backward[i]);u32(w+162,s->max_backward_us[i]);w[165]=s->reversal_states[i];
        memcpy(w+EXO_PHASE_TRACE_BASE_WORDS,s->events[i],s->count[i]*EXO_PHASE_TRACE_EVENT_WORDS*sizeof(*w));
    }
    drain(s);
}
