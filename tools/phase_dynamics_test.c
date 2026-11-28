#include "exo_phase_estimator.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
static exo_phase_estimator_t state;
static exo_phase_estimator_input_t in;
static exo_phase_estimator_output_t out;
static uint32_t sequence;
static int64_t previous[2]={1000000,1000000};
static void tick(int64_t now) {
    memset(&in,0,sizeof(in));in.schema=EXO_PHASE_ESTIMATOR_INTERFACE_SCHEMA;in.target_us=now;
    in.observation=(exo_motion_observation_t){.schema=EXO_MOTION_OBSERVATION_SCHEMA,.coordinate_epoch=1,
        .clock_id=EXO_OBSERVATION_CLOCK_MONOTONIC_US,.captured_us=now,.source_snapshot_sequence=++sequence,
        .phase_origin=EXO_OBSERVATION_HIP_FLEXION_PEAK};
    for(unsigned i=0;i<2;i++) {
        in.observation.side[i].source_epoch=1;in.observation.side[i].source_timestamp_us=now;
        in.observation.side[i].source_count=in.observation.source_snapshot_sequence;
    }
}
static void event(unsigned side,int64_t te,float quality) {
    exo_geometry_event_t *e=&in.observation.side[side].event_package.own;
    *e=(exo_geometry_event_t){.id=(uint64_t)te,.kind=EXO_GEOMETRY_HIP_FLEXION_PEAK,
        .accepted=true,.confirmed=true,.complete_cycle=true,.cycle_start_us=previous[side],.te_us=te,.tc_us=in.target_us,
        .confidence=quality,.observed_period_s=(te-previous[side])*1e-6f,.excursion_deg=40,.timing_resolution_us=10000};
    previous[side]=te;in.update_mask[side]|=EXO_PHASE_INPUT_EVENT;
}
int main(void) {
    exo_phase_estimator_init(&state);
    tick(2000000);event(0,2000000,.01f);event(1,2000000,1);
    assert(exo_phase_estimator_update(&state,&in,&out));
    assert(out.side[0].dynamics.flags&EXO_PHASE_DYNAMIC_AVAILABLE);
    assert(!(out.side[0].dynamics.flags&EXO_PHASE_DYNAMIC_RATE_VALID));
    assert(isnan(out.side[0].dynamics.frequency_rate_hz_s));
    assert(out.side[0].dynamics.event_residual_age_us==UINT32_MAX);
    for(int64_t t=2010000;t<=3900000;t+=10000) {
        tick(t);
        if(t==2950000)event(0,2900000,.01f); /* 50 ms confirmation delay */
        if(t==3070000)event(1,3000000,1);
        if(t==3740000)event(0,3700000,.01f); /* 40 ms delay, increasing cadence */
        assert(exo_phase_estimator_update(&state,&in,&out));
        if(t==2950000) {
            assert(out.side[0].dynamics.flags&EXO_PHASE_DYNAMIC_RATE_VALID);
            float expected=(1/.9f-1)/.95f;
            assert(fabsf(out.side[0].dynamics.frequency_rate_hz_s-expected)<1e-5);
            assert(out.side[0].dynamics.event_confirmation_delay_us==50000);
            assert(out.side[0].dynamics.prediction_horizon_us==50000);
            assert(out.side[0].dynamics.event_residual_age_us==50000);
        }
    }
    assert(out.side[0].dynamics.frequency_rate_hz_s>0);
    assert(out.side[0].dynamics.frequency_spread_hz>0);
    assert(out.side[1].dynamics.frequency_rate_hz_s==0);
    assert(out.side[1].dynamics.frequency_spread_hz==0);
    assert(out.side[0].dynamics.mode==EXO_PHASE_EVIDENCE_EVENT_ONLY);
    float before=out.side[0].dynamics.phase_uncertainty_01;
    for(int64_t t=3910000;t<=5000000;t+=10000) {
        tick(t);assert(exo_phase_estimator_update(&state,&in,&out));
    }
    assert(out.side[0].dynamics.phase_uncertainty_01>=before);
    assert(!(out.side[0].dynamics.flags&EXO_PHASE_DYNAMIC_RATE_VALID));
    assert(isnan(out.side[0].dynamics.frequency_rate_hz_s));
    assert(out.side[0].update_flags&EXO_PHASE_UPDATE_SOFT_TIMEOUT);
    tick(5010000);in.observation.side[0].observation_quality.rejection_flags=EXO_GEOMETRY_INVALID;
    assert(exo_phase_estimator_update(&state,&in,&out));
    assert(!out.side[0].dynamics.flags&&isnan(out.side[0].dynamics.phase_uncertainty_01));
    assert(out.side[1].dynamics.flags&EXO_PHASE_DYNAMIC_AVAILABLE);
    puts("PASS dynamics: interval midpoint rate, low-quality physical events, bilateral independence, prediction growth, stale rate and reset");
}
