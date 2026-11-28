#include "exo_phase_estimator.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define CHECK(x) do {if(!(x)){fprintf(stderr,"FAIL %d %s\n",__LINE__,#x);exit(1);}}while(0)
static exo_phase_estimator_t state;
static exo_phase_estimator_input_t in;
static exo_phase_estimator_output_t out;
static void frame(unsigned n) {
    memset(&in,0,sizeof(in));in.schema=1;in.target_us=1000000+(int64_t)n*10000;
    in.observation=(exo_motion_observation_t){.schema=2,.clock_id=1,.coordinate_epoch=1,
        .captured_us=in.target_us,.source_snapshot_sequence=n+1,.phase_origin=1};
    for(unsigned i=0;i<2;i++) {
        in.observation.side[i].source_timestamp_us=in.target_us;
        in.observation.side[i].source_epoch=1;
    }
}
static void event(unsigned kind,unsigned id,int64_t te,int64_t start) {
    in.update_mask[0]=EXO_PHASE_INPUT_EVENT;
    in.observation.side[0].event_package.own=(exo_geometry_event_t){
        .kind=kind,.id=id,.te_us=te,.tc_us=in.target_us,.cycle_start_us=start,
        .confirmed=true,.accepted=true,.complete_cycle=kind==1,
        .confidence=.9f,.excursion_deg=40,.observed_period_s=(te-start)*1e-6f,.timing_resolution_us=20000};
}
static void warm(void) {
    exo_phase_estimator_init(&state);
    for(unsigned n=0;n<=449;n++) {
        frame(n);if(n>=108&&n%100==8)event(1,n, in.target_us-80000,in.target_us-1080000);
        CHECK(exo_phase_estimator_update(&state,&in,&out));
    }
    CHECK(out.side[0].valid);
}
static void credible_phase_mismatch(void) {
    warm();unsigned adapted=0,invalid=0;
    for(unsigned n=450;n<=600;n++) {
        frame(n);
        if(n==460)event(2,500,5500000,0);
        if(n==483) {event(1,501,5750000,5000000);in.observation.side[0].event_package.own.confidence=.5f;} /* 25% early, full excursion, moderate quality is weight not veto */
        double before=state.side[0].published_phase;
        CHECK(exo_phase_estimator_update(&state,&in,&out));
        CHECK(!(out.side[0].update_flags&EXO_PHASE_UPDATE_RESET));
        double step=state.side[0].published_phase-before;
        CHECK(step>=0&&step<=2*out.side[0].frequency_hz*.01+1e-6);
        if(n==483) {CHECK(out.side[0].anchor_event_id==501);adapted=out.side[0].update_flags&EXO_PHASE_UPDATE_SUPPORTED_EVENT;}
        if(n>=483&&n<520)invalid+=!out.side[0].valid;
    }
    CHECK(adapted&&invalid<30);
    puts("PASS supported full excursion corrects model lag without reset or phase teleport");
    warm();frame(483);event(1,501,5750000,5000000);
    CHECK(exo_phase_estimator_update(&state,&in,&out));
    CHECK(out.side[0].anchor_event_id!=501); /* no intervening extension */
    warm();frame(460);event(2,500,5500000,0);CHECK(exo_phase_estimator_update(&state,&in,&out));
    frame(483);event(1,501,5750000,5000000);in.observation.side[0].event_package.own.excursion_deg=12;
    CHECK(exo_phase_estimator_update(&state,&in,&out));CHECK(out.side[0].anchor_event_id!=501);
    puts("PASS unsupported or small rebound does not gain a new anchor");
}
static void quality_is_weight(void) {
    warm();frame(508);event(1,700,6000000,5000000);
    in.observation.side[0].event_package.own.confidence=.01f;
    CHECK(exo_phase_estimator_update(&state,&in,&out));
    CHECK(out.side[0].anchor_event_id==700&&(out.side[0].update_flags&EXO_PHASE_UPDATE_EVENT));
    warm();frame(450);in.update_mask[0]=EXO_PHASE_INPUT_GEOMETRY;
    in.observation.side[0].phase_geometry=(exo_observed_phase_t){.valid=true,
        .phase_01=.5f,.observed_us=in.target_us,.quality_01=.01f,
        .evidence_mask=EXO_EVIDENCE_TIME_MAPPING_VALIDATED};
    CHECK(exo_phase_estimator_update(&state,&in,&out));
    CHECK(out.side[0].update_flags&EXO_PHASE_UPDATE_GEOMETRY);
    puts("PASS quality scales accepted evidence updates without a duplicate low-score veto");
}
static void soft_loss_recovery(void) {
    warm();bool timeout=false,recovered=false;
    for(unsigned n=450;n<=620;n++) {
        frame(n);
        if(n==575)event(2,500,6700000,0);
        if(n==608)event(1,501,7000000,6000000); /* cycle starts before soft timeout */
        CHECK(exo_phase_estimator_update(&state,&in,&out));
        if(n>550&&n<608) {
            CHECK(!out.side[0].valid&&isfinite(out.side[0].phase_01));
            CHECK(out.side[0].update_flags&EXO_PHASE_UPDATE_SOFT_TIMEOUT);timeout=true;
        }
        CHECK(!(out.side[0].update_flags&EXO_PHASE_UPDATE_RESET));
        if(n>=608&&out.side[0].valid)recovered=true;
    }
    CHECK(timeout&&recovered&&out.side[0].anchor_event_id==501);
    frame(621);in.observation.side[0].observation_quality.rejection_flags=EXO_GEOMETRY_GAP;
    CHECK(exo_phase_estimator_update(&state,&in,&out));
    CHECK(!out.side[0].valid&&!isfinite(out.side[0].phase_01));
    frame(622);event(1,502,7200000,6200000);CHECK(exo_phase_estimator_update(&state,&in,&out));
    CHECK(!out.side[0].valid&&out.side[0].anchor_event_id==0);
    puts("PASS soft timeout closes validity but accepts a crossing recovery cycle; hard input gap still requires fresh history");
}
static void geometric_local_retreat(void) {
    static exo_geometry_observer_t observer;
    exo_geometry_config_t cfg;exo_geometry_default_config(&cfg);
    cfg.mode=EXO_GEOMETRY_SHADOW;cfg.calibrate_events=false;cfg.model_filter_time=true;
    CHECK(exo_geometry_observer_init(&observer,&cfg));
    unsigned local=0,hard=0;float maximum=0;
    for(unsigned n=0;n<1400;n++) {
        double t=n*.01;
        /* Continuous forward strides with a small terminal-extension ripple.
         * The loop is synthetic, not interpolation of the user's recording. */
        double local_t=t-floor(t),ripple=(n>600&&local_t>.35&&local_t<.65)?
            1.5*sin(6.28318530718*12*(local_t-.35))*pow(sin(3.14159265359*(local_t-.35)/.3),2):0;
        exo_geometry_sample_t samples[2];exo_geometry_observation_t result[2];
        for(unsigned i=0;i<2;i++)samples[i]=(exo_geometry_sample_t){
            .timestamp_us=1000000+n*10000,.now_us=1000000+n*10000,.count=n+1,.epoch=1,
            .angle_deg=20*cos(6.28318530718*t)+ripple,.position_valid=true};
        exo_geometry_observer_update(&observer,samples,result);
        if(result[0].rejection_flags&EXO_GEOMETRY_LOCAL_REVERSE) {
            CHECK(result[0].observation_valid&&result[0].observation_quality<=.35f);
            CHECK(result[0].diagnostic.available&&result[0].diagnostic.reversal_state==1);local++;
        }
        if(result[0].rejection_flags&EXO_GEOMETRY_REVERSE){CHECK(!result[0].observation_valid);hard++;}
        maximum=fmaxf(maximum,result[0].diagnostic.backward_cycle);
    }
    CHECK(local>0&&hard==0);
    /* Same small retreat, two durations: exercise the persistence boundary
     * independently from the immediate large-amplitude cutoff. */
    exo_geometry_observer_t short_retreat=observer,long_retreat=observer,expired_time=observer,hard_expired=observer,moderate_retreat=observer;
    exo_geometry_sample_t next[2];exo_geometry_observation_t brief[2],persistent[2];
    for(unsigned i=0;i<2;i++) {
        next[i]=(exo_geometry_sample_t){.timestamp_us=15000000,.now_us=15000000,
            .count=1401,.epoch=1,.angle_deg=20,.position_valid=true};
        short_retreat.side[i].backward_accumulated=long_retreat.side[i].backward_accumulated=.05f;
        short_retreat.side[i].backward_since_us=short_retreat.side[i].last_evaluation_t;
        long_retreat.side[i].backward_since_us=long_retreat.side[i].last_evaluation_t-150000;
    }
    for(unsigned i=0;i<2;i++) {
        expired_time.side[i].event.last_flex_us=13400000;
        expired_time.side[i].time_origin_us=13400000;
        hard_expired.side[i].event.last_flex_us=11900000;
        hard_expired.side[i].time_origin_us=11900000;
    }
    exo_geometry_observation_t expired[2],hard_result[2];
    exo_geometry_observer_update(&expired_time,next,expired);
    CHECK(!expired[0].time_valid&&expired[0].observation_valid);
    CHECK(expired_time.side[0].portrait.initialized&&expired[0].diagnostic.available);
    exo_geometry_observer_update(&hard_expired,next,hard_result);
    CHECK(!hard_result[0].time_valid&&!hard_result[0].observation_valid);
    CHECK(!hard_expired.side[0].portrait.initialized);
    puts("PASS A soft expiry does not erase fresh B; hard expiry still discards stale normalization");
    for(unsigned i=0;i<2;i++) {
        moderate_retreat.side[i].backward_accumulated=.15f;
        moderate_retreat.side[i].backward_since_us=moderate_retreat.side[i].last_evaluation_t;
    }
    exo_geometry_observation_t moderate[2];
    exo_geometry_observer_update(&moderate_retreat,next,moderate);
    CHECK(moderate[0].observation_valid&&moderate[0].diagnostic.reversal_state==1);
    CHECK(moderate[0].diagnostic.backward_cycle>.08f);
    exo_geometry_observer_update(&short_retreat,next,brief);
    exo_geometry_observer_update(&long_retreat,next,persistent);
    CHECK(brief[0].observation_valid&&brief[0].diagnostic.reversal_state==1);
    CHECK(!persistent[0].observation_valid&&persistent[0].diagnostic.reversal_state==2);
    CHECK(persistent[0].diagnostic.backward_cycle>.025f&&persistent[0].diagnostic.backward_cycle<.08f);
    CHECK(persistent[0].diagnostic.backward_duration_us>=120000);
    printf("PASS terminal-extension ripple: %u local/low-quality frames, %u hard rejection frames, max retreat %.4f\n",local,hard,maximum);
}
int main(void){credible_phase_mismatch();quality_is_weight();soft_loss_recovery();geometric_local_retreat();return 0;}
