#include "exo_afo_aux_trace.h"
#include <math.h>
#include <string.h>
static void u32(uint16_t *w,uint32_t v){w[0]=(uint16_t)v;w[1]=(uint16_t)(v>>16);}
static void u64(uint16_t *w,uint64_t v){for(unsigned k=0;k<4;k++)w[k]=(uint16_t)(v>>(16*k));}
static void f32(uint16_t *w,float f){uint32_t v;memcpy(&v,&f,4);u32(w,v);}
static void increment(uint16_t *v){if(*v<UINT16_MAX)(*v)++;}
void exo_afo_aux_trace_collect(exo_afo_aux_trace_t *t,uint16_t stream,
    const exo_motion_observation_t *main,const exo_afo_runtime_snapshot_t *aux,bool available) {
    if(!t||!main||!aux||!stream)return;
    if(t->stream!=stream){memset(t,0,sizeof(*t));t->stream=stream;}
    bool discontinuity=t->last_sequence&&(main->source_snapshot_sequence!=t->last_sequence+1||t->epoch!=main->coordinate_epoch);
    if(!t->ticks)t->start_sequence=main->source_snapshot_sequence;
    increment(&t->ticks);
    t->present=available&&aux->observation.schema==EXO_AFO_OBSERVER_SCHEMA&&
        aux->observation.source_snapshot_sequence==main->source_snapshot_sequence&&
        aux->observation.coordinate_epoch==main->coordinate_epoch&&aux->observation.output_us==main->captured_us;
    t->latest=*aux;
    if(!t->present) {
        memset(&t->latest.observation,0,sizeof(t->latest.observation));
        t->latest.observation.source_snapshot_sequence=main->source_snapshot_sequence;
        t->latest.observation.coordinate_epoch=main->coordinate_epoch;
        t->latest.observation.output_us=main->captured_us;
    }
    for(unsigned i=0;i<2;i++) {
        const exo_afo_aux_side_t *s=&t->latest.observation.side[i];
        if(!t->present||!s->valid){increment(&t->invalid[i]);t->window_flags[i]|=1;}
        if(s->initialized_this_sample||(t->generation[i]&&s->generation!=t->generation[i]))t->window_flags[i]|=2;
        if(s->mapping_updated){t->window_flags[i]|=4;increment(&t->mappings[i]);}
        if(s->state==EXO_AFO_AUX_STOPPED)t->window_flags[i]|=8;
        if(discontinuity)t->window_flags[i]|=16;
        if(s->new_sample)increment(&t->new_samples[i]);
        t->generation[i]=s->generation;
    }
    t->last_sequence=main->source_snapshot_sequence;t->epoch=main->coordinate_epoch;
}
void exo_afo_aux_trace_pack(void *context,uint16_t words[2][EXO_AFO_AUX_WORDS]) {
    exo_afo_aux_trace_t *t=context;if(!t||!words)return;
    memset(words,0,2*EXO_AFO_AUX_WORDS*sizeof(uint16_t));
    const exo_afo_aux_output_t *o=&t->latest.observation;
    for(unsigned i=0;i<2;i++) {
        uint16_t *w=words[i];const exo_afo_aux_side_t *s=&o->side[i];
        w[0]=1;w[1]=EXO_AFO_AUX_WORDS;
        w[2]=(uint16_t)(t->present|(s->data_valid<<1)|(s->fresh<<2)|(s->oscillator_available<<3)|
            (s->valid<<4)|(s->reference_valid<<5)|(s->new_sample<<6)|(s->frequency_rate_valid<<7)|
            (s->initialized_this_sample<<8)|(s->mapping_updated<<9)|(s->time_mapping_validated<<10)|
            (s->event_initialized_oscillator<<11)|(s->event_corrected_oscillator<<12)|(t->latest.allocation_failed<<13));
        w[3]=s->state;u32(w+4,o->source_snapshot_sequence);u32(w+6,o->coordinate_epoch);u64(w+8,o->output_us);
        u32(w+12,s->source_epoch);u32(w+14,s->position_epoch);u32(w+16,s->source_count);u32(w+18,s->source_age_us);
        u64(w+20,s->source_us);u64(w+24,s->sample_us);u32(w+28,s->generation);u32(w+30,s->reasons);
        u32(w+32,s->reset_reason);u64(w+34,s->initialized_us);w[38]=s->oscillator_origin;w[39]=s->reference_origin;
        w[40]=s->mapping_reason;u64(w+42,s->mapping_event_id);u64(w+46,s->mapping_event_us);
        u64(w+50,s->mapping_confirmation_us);u32(w+54,s->mapping_event_epoch);u32(w+56,s->evidence_mask);
        u64(w+58,s->residual_start_us);u64(w+62,s->residual_end_us);
        const float v[]={s->sample_dt_s,s->frequency_hz,s->frequency_rate_hz_s,s->oscillator_phase_01,
            s->reference_phase_01,s->reference_offset_cycle,s->reconstructed_angle_deg,s->residual_deg,
            s->residual_rms_deg,s->residual_tau_s,s->residual_support_s,s->fundamental_amplitude_deg};
        for(unsigned k=0;k<12;k++)f32(w+66+2*k,t->present?v[k]:NAN);
        for(unsigned k=0;k<4;k++){f32(w+90+2*k,t->present?s->cosine_deg[k]:NAN);f32(w+98+2*k,t->present?s->sine_deg[k]:NAN);}
        u32(w+106,t->latest.execution_us);u32(w+108,t->latest.maximum_execution_us);
        w[110]=EXO_OBSERVATION_CLOCK_MONOTONIC_US;w[111]=t->window_flags[i];w[112]=t->ticks;w[113]=t->invalid[i];
        u32(w+114,t->start_sequence);w[116]=t->new_samples[i];w[117]=t->mappings[i];
    }
    t->ticks=0;memset(t->invalid,0,sizeof(t->invalid));memset(t->window_flags,0,sizeof(t->window_flags));
    memset(t->new_samples,0,sizeof(t->new_samples));memset(t->mappings,0,sizeof(t->mappings));
}
