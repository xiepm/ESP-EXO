#include "exo_phase_estimator.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define CHECK(x) do {if(!(x)){fprintf(stderr,"FAIL %d %s\n",__LINE__,#x);exit(1);}}while(0)
static exo_phase_estimator_t filter, reference;
static exo_phase_estimator_input_t input;
static exo_phase_estimator_output_t output, expected;
static void frame(unsigned n,int delay) {
    memset(&input,0,sizeof(input));
    int64_t now=1000000+(int64_t)n*10000;
    input.schema=EXO_PHASE_ESTIMATOR_INTERFACE_SCHEMA;input.target_us=now;
    input.observation=(exo_motion_observation_t){.schema=EXO_MOTION_OBSERVATION_SCHEMA,
        .clock_id=EXO_OBSERVATION_CLOCK_MONOTONIC_US,.coordinate_epoch=1,
        .source_snapshot_sequence=n+1,.captured_us=now,.phase_origin=EXO_OBSERVATION_HIP_FLEXION_PEAK};
    for(unsigned i=0;i<2;i++) {
        exo_motion_observation_side_t *s=&input.observation.side[i];
        s->source_timestamp_us=now;s->source_epoch=1;s->source_count=n+1;s->new_sample=true;
        s->phase_geometry=(exo_observed_phase_t){.valid=true,.observed_us=now-delay,
            .phase_01=(float)((now-delay)%1000000)*1e-6f,.period_s=1,.quality_01=1,
            .evidence_mask=EXO_EVIDENCE_POSITION|EXO_EVIDENCE_CYCLE_NORMALIZATION|EXO_EVIDENCE_TIME_MAPPING_VALIDATED};
        s->phase_time=(exo_observed_phase_t){.phase_01=.73f,.period_s=.7f,.valid=true};
        input.update_mask[i]=EXO_PHASE_INPUT_GEOMETRY|EXO_PHASE_INPUT_TIME;
        if(n>=108&&n%100==8) {
            int64_t te=now-80000;
            s->event_package.own=(exo_geometry_event_t){.kind=EXO_GEOMETRY_HIP_FLEXION_PEAK,
                .id=n/100,.confirmed=true,.accepted=true,.complete_cycle=true,
                .te_us=te,.tc_us=now,.cycle_start_us=te-1000000,.observed_period_s=1,
                .period_s=1,.confidence=1,.excursion_deg=40};
            input.update_mask[i]|=EXO_PHASE_INPUT_EVENT;
        }
    }
}
int main(void) {
    exo_phase_estimator_init(&filter);exo_phase_estimator_init(&reference);
    unsigned locked=0;
    for(unsigned n=0;n<800;n++) {
        double previous=filter.side[0].published_phase;
        frame(n,70000);CHECK(exo_phase_estimator_update(&filter,&input,&output));
        if(output.side[0].delta_valid)CHECK(fabs(filter.side[0].published_phase-previous-
            output.side[0].prediction_delta-output.side[0].correction_delta)<1e-7);
        frame(n,0);input.update_mask[0]&=~EXO_PHASE_INPUT_TIME;
        CHECK(exo_phase_estimator_update(&reference,&input,&expected));
        if(n>220) {
            CHECK(output.side[0].valid==!(output.side[0].update_flags&EXO_PHASE_UPDATE_CYCLE_WAIT));
            CHECK(output.side[1].valid==!(output.side[1].update_flags&EXO_PHASE_UPDATE_CYCLE_WAIT));
            float truth=(n%100)*.01f;
            CHECK(fabsf(exo_phase_wrap_signed(output.side[0].phase_01-truth))<1e-5);
            CHECK(fabsf(exo_phase_wrap_signed(output.side[0].phase_01-expected.side[0].phase_01))<1e-5);
            CHECK(fabsf(output.side[0].frequency_hz-1)<1e-5);locked++;
            CHECK(output.side[0].dynamics.mode==EXO_PHASE_EVIDENCE_GEOMETRY_FUSED);
            CHECK(output.side[0].dynamics.flags&EXO_PHASE_DYNAMIC_GEOMETRY_RESIDUAL);
            CHECK(output.side[0].dynamics.geometry_residual_age_us==70000);
        }
    }
    CHECK(locked>500);
    puts("PASS 70 ms geometric delay / 80 ms event confirmation, exact control-time phase, A is not duplicate evidence");
    for(unsigned n=800;n<830;n++) {
        double previous=filter.side[0].published_phase;
        frame(n,70000);
        /* One side disagrees: phase correction is observable and bounded. */
        input.observation.side[0].phase_geometry.phase_01=
            fmodf(input.observation.side[0].phase_geometry.phase_01+.10f,1);
        CHECK(exo_phase_estimator_update(&filter,&input,&output));
        CHECK(output.side[0].delta_valid);
        CHECK(output.side[0].update_flags&EXO_PHASE_UPDATE_GEOMETRY);
        CHECK(fabs(filter.side[0].published_phase-previous-output.side[0].prediction_delta-
            output.side[0].correction_delta)<1e-7);
    }
    CHECK(exo_phase_wrap_signed(output.side[0].phase_01-output.side[1].phase_01)>.02f);
    CHECK(exo_phase_wrap_signed(output.side[0].phase_01-output.side[1].phase_01)<.10f);
    puts("PASS B actually corrects phase; contralateral phase is never imposed");
    for(unsigned n=830;n<850;n++) {
        frame(n,70000);input.update_mask[0]=0;
        CHECK(exo_phase_estimator_update(&filter,&input,&output));
    }
    CHECK(output.side[0].valid&&output.side[0].state==EXO_PHASE_ESTIMATOR_DEGRADED);
    CHECK(output.side[0].update_flags&EXO_PHASE_UPDATE_EVENT_ONLY);
    CHECK(output.side[0].dynamics.mode==EXO_PHASE_EVIDENCE_GEOMETRY_STALE);
    CHECK(output.side[1].valid);
    frame(850,70000);input.observation.side[0].observation_quality.rejection_flags=EXO_GEOMETRY_INVALID;
    CHECK(exo_phase_estimator_update(&filter,&input,&output));
    CHECK(!output.side[0].valid&&output.side[0].state==EXO_PHASE_ESTIMATOR_REACQUIRE&&output.side[1].valid);
    unsigned relock=0;
    for(unsigned n=851;n<1210;n++) {
        frame(n,70000);CHECK(exo_phase_estimator_update(&filter,&input,&output));
        if(n<1108)CHECK(!output.side[0].valid); /* first full post-loss cycle ends at 1000 */
        else {CHECK(output.side[0].valid==!(output.side[0].update_flags&EXO_PHASE_UPDATE_CYCLE_WAIT));relock++;}
    }
    CHECK(relock>100);
    puts("PASS geometry loss keeps event-supported validity, independent source loss, two fresh complete cycles to reacquire");
    frame(1210,70000);input.update_mask[0]|=EXO_PHASE_INPUT_EVENT;
    input.observation.side[0].event_package.own=(exo_geometry_event_t){.kind=EXO_GEOMETRY_HIP_EXTENSION_PEAK,
        .id=50,.te_us=input.target_us-10000,.tc_us=input.target_us,.complete_cycle=true,
        .observed_period_s=.4f,.confidence=1};
    CHECK(exo_phase_estimator_update(&filter,&input,&output));
    CHECK(fabsf(output.side[0].phase_01-.10f)<1e-5&&fabsf(output.side[0].frequency_hz-1)<1e-5);
    uint64_t anchor=output.side[0].anchor_event_id;
    frame(1211,70000);input.update_mask[0]|=EXO_PHASE_INPUT_EVENT;
    input.observation.side[0].event_package.own=(exo_geometry_event_t){.kind=EXO_GEOMETRY_HIP_FLEXION_PEAK,
        .id=50,.te_us=input.target_us-10000,.tc_us=input.target_us,.cycle_start_us=input.target_us-1000000,
        .complete_cycle=true,.observed_period_s=.4f,.confidence=1};
    CHECK(exo_phase_estimator_update(&filter,&input,&output));CHECK(output.side[0].anchor_event_id==anchor);
    puts("PASS extension is not a 50% anchor and duplicate event IDs cannot update frequency");
    frame(1212,70000);input.observation.side[0].phase_geometry.observed_us=input.target_us+10000;
    CHECK(exo_phase_estimator_update(&filter,&input,&output));
    CHECK(output.side[0].rejection_flags&EXO_PHASE_REJECT_GEOMETRY);
    CHECK(fabsf(output.side[0].phase_01-.12f)<1e-5&&output.side[1].valid);
    frame(1213,70000);input.observation.coordinate_epoch=2;
    for(unsigned i=0;i<2;i++)input.observation.side[i].source_epoch=2;
    CHECK(exo_phase_estimator_update(&filter,&input,&output));CHECK(!output.side[0].valid&&!output.side[1].valid);
    CHECK(output.side[0].update_flags&EXO_PHASE_UPDATE_RESET);CHECK(!output.side[0].delta_valid);
    CHECK(!exo_phase_estimator_update(&filter,&input,&output));CHECK(!output.side[0].valid);
    CHECK(output.side[0].update_flags&EXO_PHASE_UPDATE_RESET);
    puts("PASS coordinate reset and duplicate/rollback packets fail closed");
    return 0;
}
