/* Adversarial causal inputs to the production C observer; no device I/O. */
#include "exo_phase_estimator.h"
#include "exo_adaptive.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define CHECK(x) do {if(!(x)){fprintf(stderr,"FAIL %d %s\n",__LINE__,#x);exit(1);}}while(0)
static exo_phase_estimator_t filter, baseline;
static exo_phase_estimator_input_t in;
static exo_phase_estimator_output_t out, ref;
static void frame(unsigned n) {
    memset(&in,0,sizeof(in));
    int64_t t=1000000+(int64_t)n*10000;
    in.schema=EXO_PHASE_ESTIMATOR_INTERFACE_SCHEMA;in.target_us=t;
    in.observation=(exo_motion_observation_t){.schema=EXO_MOTION_OBSERVATION_SCHEMA,
        .clock_id=EXO_OBSERVATION_CLOCK_MONOTONIC_US,.coordinate_epoch=1,
        .source_snapshot_sequence=n+1,.captured_us=t,.phase_origin=EXO_OBSERVATION_HIP_FLEXION_PEAK};
    for(unsigned i=0;i<2;i++) {
        in.observation.side[i].source_timestamp_us=t;
        in.observation.side[i].source_epoch=1;in.observation.side[i].source_count=n+1;
        in.observation.side[i].new_sample=true;
    }
}
static void event(unsigned side,uint64_t id,int64_t te,int64_t start) {
    in.update_mask[side]|=EXO_PHASE_INPUT_EVENT;
    in.observation.side[side].event_package.own=(exo_geometry_event_t){
        .kind=EXO_GEOMETRY_HIP_FLEXION_PEAK,.id=id,.accepted=true,.confirmed=true,.complete_cycle=true,
        .te_us=te,.tc_us=in.target_us,.cycle_start_us=start,.observed_period_s=(te-start)*1e-6f,
        .confidence=1,.excursion_deg=40,.timing_resolution_us=10000};
}
static void regular(unsigned n) {
    frame(n);
    if(n>=108&&n%100==8)for(unsigned i=0;i<2;i++)
        event(i,n+1,in.target_us-80000,in.target_us-1080000);
}
static void warm(unsigned end) {
    exo_phase_estimator_init(&filter);
    for(unsigned n=0;n<=end;n++){regular(n);CHECK(exo_phase_estimator_update(&filter,&in,&out));}
}
static void domains_and_missing_geometry(void) {
    exo_phase_estimator_init(&filter);exo_phase_estimator_init(&baseline);
    unsigned valid=0;
    for(unsigned n=0;n<1200;n++) {
        regular(n);CHECK(exo_phase_estimator_update(&baseline,&in,&ref));
        for(unsigned i=0;i<2;i++) {
            /* Nonlinear, uncalibrated motion progress with intermittent gaps. */
            if(n%100<70) {
                float p=(n%100)*.01f;
                in.observation.side[i].phase_geometry=(exo_observed_phase_t){
                    .valid=true,.observed_us=in.target_us-35000,.phase_01=fmodf(p+.12f*sinf(6.2831853f*p)+1,1),
                    .period_s=1,.quality_01=1,.evidence_mask=EXO_EVIDENCE_POSITION|EXO_EVIDENCE_CYCLE_NORMALIZATION};
                in.update_mask[i]|=EXO_PHASE_INPUT_GEOMETRY;
            }
        }
        CHECK(exo_phase_estimator_update(&filter,&in,&out));
        if(n>208) {
            CHECK(!(out.side[0].update_flags&EXO_PHASE_UPDATE_RESET));
            CHECK(out.side[0].phase_01==ref.side[0].phase_01);
            CHECK(out.side[0].frequency_hz==ref.side[0].frequency_hz);
            CHECK(out.side[0].valid==ref.side[0].valid);
            valid+=out.side[0].valid;
        }
    }
    CHECK(valid>880);
    puts("PASS unmapped nonlinear B cannot bias time phase; multi-second B absence does not reset event lock");
}
static void changing_cadence(void) {
    const unsigned peaks[]={120,240,360,460,560,660,780,900,1020,1140,1260};
    exo_phase_estimator_init(&filter);
    unsigned next=0;float fast=0,slow=0;double max_step=0;
    exo_adaptive_leg_config_t leg={.enabled=1,.strength=1,.flex_amplitude_nm=5,.ext_amplitude_nm=5,
        .flex_peak_phase=.6f,.ext_peak_phase=.1f,.flex_width=.1f,.ext_width=.1f,
        .torque_limit_nm=5,.slew_nm_s=20,.positive_power_w=100,.negative_power_w=100,
        .minimum_angle_deg=-180,.maximum_angle_deg=180,.maximum_velocity_deg_s=600};
    float command=0,max_command_step=0,max_slope=0;
    unsigned steep=0,zeroed=0;
    for(unsigned n=0;n<1300;n++) {
        frame(n);
        if(next<sizeof(peaks)/sizeof(peaks[0])&&n==peaks[next]+8) {
            unsigned previous=next?peaks[next-1]:0;
            for(unsigned i=0;i<2;i++)event(i,next+1,1000000+peaks[next]*10000,1000000+previous*10000);
            next++;
        }
        double previous=filter.side[0].published_phase;
        bool have=filter.side[0].published_us!=0;
        CHECK(exo_phase_estimator_update(&filter,&in,&out));
        if(have) {
            double step=filter.side[0].published_phase-previous;
            CHECK(step>=0&&step<=2*out.side[0].frequency_hz*.01+1e-6);
            if(step>max_step)max_step=step;
            CHECK(fabs(step-out.side[0].prediction_delta-out.side[0].correction_delta)<1e-7);
            CHECK(!(out.side[0].update_flags&EXO_PHASE_UPDATE_RESET));
        }
        float flex,ext,desired,lo,hi,a,b;
        CHECK(exo_adaptive_profile(&leg,out.side[0].phase_01,1,1,&flex,&ext,&desired)||!isfinite(out.side[0].phase_01));
        if(out.side[0].valid) {
            uint32_t faults=0;
            float next_command=exo_adaptive_limit(&leg,desired,command,0,20,.01f,&faults);
            CHECK(!faults);CHECK(fabsf(next_command-command)<=.20001f);
            max_command_step=fmaxf(max_command_step,fabsf(next_command-command));command=next_command;
            CHECK(exo_adaptive_profile(&leg,out.side[0].phase_01-.001f,1,1,&a,&b,&lo));
            CHECK(exo_adaptive_profile(&leg,out.side[0].phase_01+.001f,1,1,&a,&b,&hi));
            float slope=fabsf(hi-lo)/.002f;max_slope=fmaxf(max_slope,slope);steep+=slope>20;
        } else {command=0;zeroed++;}
        if(n==468)fast=out.side[0].frequency_hz;
        if(n==788)slow=out.side[0].frequency_hz;
    }
    CHECK(steep>100&&zeroed>100&&max_command_step>.1f);
    printf("PASS actual double-Gaussian / limiter: max slope %.2f Nm/cycle, allowed command step %.3f Nm; invalid frames zeroed %u\n",max_slope,max_command_step,zeroed);
    CHECK(fast>.96f&&fast<1.001f);CHECK(slow<.91f&&slow>.83f);
    printf("PASS 1.2 -> 1.0 -> 1.2 s: first updated frequencies %.4f / %.4f Hz; max phase step %.5f cycles\n",fast,slow,max_step);
}
static void false_peak_late_and_timeout(void) {
    warm(449);uint64_t anchor=out.side[0].anchor_event_id;
    frame(450);event(0,500,5450000,5000000);
    CHECK(exo_phase_estimator_update(&filter,&in,&out));
    CHECK(out.side[0].anchor_event_id==anchor&&out.side[0].valid);
    CHECK(out.side[0].rejection_flags&EXO_PHASE_REJECT_OUTLIER);
    CHECK(!(out.side[0].update_flags&EXO_PHASE_UPDATE_RESET));
    for(unsigned n=451;n<=540;n++) {
        frame(n);
        if(n==540)event(0,600,6000000,5000000); /* 400 ms late */
        CHECK(exo_phase_estimator_update(&filter,&in,&out));
        if(n>=500)CHECK(!out.side[0].valid);
    }
    CHECK(out.side[0].update_flags&EXO_PHASE_UPDATE_LATE_PERIOD);
    CHECK(out.side[0].anchor_event_id==anchor);
    frame(541);event(0,600,6000000,5000000);
    CHECK(exo_phase_estimator_update(&filter,&in,&out));
    CHECK(!(out.side[0].update_flags&EXO_PHASE_UPDATE_LATE_PERIOD));
    bool reset=false;
    for(unsigned n=542;n<710;n++) {
        frame(n);CHECK(exo_phase_estimator_update(&filter,&in,&out));
        CHECK(!out.side[0].valid);
        if(n>550&&n<700) {
            CHECK(out.side[0].update_flags&EXO_PHASE_UPDATE_SOFT_TIMEOUT);
            CHECK(isfinite(out.side[0].phase_01));CHECK(out.side[0].anchor_event_id==anchor);
        }
        if(out.side[0].update_flags&EXO_PHASE_UPDATE_RESET) {
            CHECK(out.side[0].rejection_flags&EXO_PHASE_REJECT_TIMEOUT);
            CHECK(out.side[0].state==EXO_PHASE_ESTIMATOR_REACQUIRE);
            CHECK(out.side[0].anchor_us==0&&!isfinite(out.side[0].phase_01));reset=true;
        }
    }
    CHECK(reset);
    puts("PASS isolated false peak preserves anchor; late event only changes tempo once; no unobserved assist cycle; timeout diagnostics agree");
}
static void consistent_new_cadence_reacquires(void) {
    warm(449);uint64_t old=out.side[0].anchor_event_id;
    for(unsigned n=450;n<=588;n++) {
        frame(n);
        if(n==468)event(0,1000,5600000,5000000);
        if(n==528)event(0,1001,6200000,5600000);
        if(n==588)event(0,1002,6800000,6200000);
        CHECK(exo_phase_estimator_update(&filter,&in,&out));
        if(n==468)CHECK(out.side[0].anchor_event_id==old&&!(out.side[0].update_flags&EXO_PHASE_UPDATE_RESET));
        if(n==528)CHECK(!out.side[0].valid&&out.side[0].state==EXO_PHASE_ESTIMATOR_ACQUIRING&&
            (out.side[0].update_flags&EXO_PHASE_UPDATE_RESET));
        if(n==588)CHECK(out.side[0].valid&&out.side[0].anchor_event_id==1002&&fabsf(out.side[0].frequency_hz-1/.6f)<1e-5);
    }
    puts("PASS a confirmed large cadence change reacquires explicitly; one outlier never jumps the live phase");
}
static void calibrated_geometry_rate(void) {
    warm(449);bool rate_updated=false;
    for(unsigned n=450;n<485;n++) {
        frame(n);
        float p=.5f+(n-450)*.0115f;
        in.update_mask[0]=EXO_PHASE_INPUT_GEOMETRY;
        in.observation.side[0].phase_geometry=(exo_observed_phase_t){.valid=true,
            .observed_us=in.target_us,.phase_01=p,.quality_01=1,.normalization_event_id=1,
            .evidence_mask=EXO_EVIDENCE_TIME_MAPPING_VALIDATED|EXO_EVIDENCE_POSITION};
        CHECK(exo_phase_estimator_update(&filter,&in,&out));
        rate_updated|=(out.side[0].update_flags&EXO_PHASE_UPDATE_GEOMETRY_RATE)!=0;
    }
    CHECK(rate_updated&&out.side[0].frequency_hz>1.07f&&out.side[0].frequency_hz<1.15f);
    float frequency=out.side[0].frequency_hz;
    frame(485);in.update_mask[0]=EXO_PHASE_INPUT_GEOMETRY;
    in.observation.side[0].phase_geometry=(exo_observed_phase_t){.valid=true,
        .observed_us=in.target_us,.phase_01=.91f,.quality_01=1,.normalization_event_id=2,
        .evidence_mask=EXO_EVIDENCE_TIME_MAPPING_VALIDATED|EXO_EVIDENCE_POSITION};
    CHECK(exo_phase_estimator_update(&filter,&in,&out));
    CHECK(!(out.side[0].update_flags&EXO_PHASE_UPDATE_GEOMETRY_RATE));
    CHECK(out.side[0].frequency_hz==frequency);
    puts("PASS calibrated geometry tracks within-cycle tempo; normalization changes cannot masquerade as speed");
}
static void time_path_freezes_period(void) {
    static exo_geometry_observer_t observer;
    exo_geometry_config_t cfg;exo_geometry_default_config(&cfg);cfg.calibrate_events=false;cfg.mode=EXO_GEOMETRY_SHADOW;
    CHECK(exo_geometry_observer_init(&observer,&cfg));
    uint64_t anchor=0;float period=0,phase=0;bool faster=false,slower=false;
    double progress=0;
    for(unsigned n=0;n<1600;n++) {
        double dt=.01,f=n<720?1/1.2:n<1020?1:1/1.2;
        if(n)progress+=dt*f;
        exo_geometry_sample_t samples[2];exo_geometry_observation_t o[2];
        for(unsigned i=0;i<2;i++)samples[i]=(exo_geometry_sample_t){
            .timestamp_us=1000000+n*10000,.now_us=1000000+n*10000,.count=n+1,.epoch=1,
            .angle_deg=20*cos(6.28318530718*progress+i*3.14159265359),.position_valid=true};
        exo_geometry_observer_update(&observer,samples,o);
        if(o[0].time_valid) {
            if(anchor==o[0].anchor_event_id) {
                CHECK(o[0].time_period_s==period);CHECK(o[0].phase_event>=phase-1e-6f);
            }
            anchor=o[0].anchor_event_id;period=o[0].time_period_s;phase=o[0].phase_event;
        }
        if(o[0].event.complete_cycle&&n>750&&n<900) {
            CHECK(period<1.09f);faster=true;
        }
        if(o[0].event.complete_cycle&&n>1080&&n<1200) {
            CHECK(period>1.10f);slower=true;
        }
    }
    CHECK(faster&&slower);
    puts("PASS A changes period only at new anchors and responds faster than fixed 0.25 EMA in both tempo directions");
}
static void peak_resolution(void) {
    exo_event_validator_t s={0};exo_geometry_config_t cfg;exo_geometry_default_config(&cfg);
    int64_t t=1000000,peak=1503000;bool found=false;
    for(unsigned n=0;n<100;n++) {
        float x=(t-peak)*1e-6f;
        exo_geometry_event_t e=exo_event_validator_update(&s,&cfg.event,t,20-100*x*x,-200*x,n?(n%2?.007f:.013f):0);
        if(e.kind==EXO_GEOMETRY_HIP_FLEXION_PEAK) {
            CHECK(llabs(e.te_us-peak)<100);CHECK(e.tc_us-e.te_us>90000);
            CHECK(e.timing_resolution_us>0);found=true;break;
        }
        t+=(n%2?13000:7000);
    }
    CHECK(found);
    memset(&s,0,sizeof(s));found=false;
    for(unsigned n=0;n<65;n++) {
        float q=n<=30?(float)n:n<=50?30:80-(float)n;
        float v=n<=30?100:n<=50?0:-100;
        exo_geometry_event_t e=exo_event_validator_update(&s,&cfg.event,1000000+n*10000,q,v,n?.01f:0);
        if(e.kind==EXO_GEOMETRY_HIP_FLEXION_PEAK) {
            CHECK(e.te_us==1400000&&e.timing_resolution_us>=200000);found=true;break;
        }
    }
    CHECK(found);
    warm(507);regular(508);in.observation.side[0].event_package.own.timing_resolution_us=200000;
    CHECK(exo_phase_estimator_update(&filter,&in,&out));
    CHECK(out.side[0].rejection_flags&EXO_PHASE_REJECT_EVENT);
    CHECK(!(out.side[0].update_flags&EXO_PHASE_UPDATE_EVENT));
    puts("PASS plateau midpoint retains timing ambiguity; broad plateau cannot authorize a new control cycle");
    /* A full-sized past stride followed by a 9 degree local excursion. */
    s=(exo_event_validator_t){.initialized=true,.have_flex=true,.trend=1,
        .hi=9,.lo=0,.hi_us=3000000,.previous_us=3000000,.previous2_us=2990000,
        .previous_q=9,.previous2_q=8,.last_flex_us=2000000,.period_s=1,
        .accepted_excursion=40,.event_id=10};
    exo_geometry_event_t e=exo_event_validator_update(&s,&cfg.event,3010000,7,-10,.01f);
    CHECK(e.kind==EXO_GEOMETRY_HIP_FLEXION_PEAK&&!e.accepted);
    CHECK(e.rejection_flags&EXO_EVENT_LOW_PROMINENCE);CHECK(s.last_flex_us==2000000);
    puts("PASS unequal sample intervals retain actual peak time; local low-prominence rebound cannot reset A");
}
int main(void) {
    domains_and_missing_geometry();changing_cadence();false_peak_late_and_timeout();consistent_new_cadence_reacquires();calibrated_geometry_rate();time_path_freezes_period();peak_resolution();return 0;
}
