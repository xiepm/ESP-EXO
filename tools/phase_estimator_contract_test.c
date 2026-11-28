#include "exo_phase_estimator.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define CHECK(x) do {if(!(x)){fprintf(stderr,"FAIL %d: %s\n",__LINE__,#x);exit(1);}}while(0)
static exo_motion_observer_t observer, shifted;
static exo_motion_observation_t observation, other, event_packet;
static exo_phase_estimator_input_t input;
static exo_phase_input_policy_t policy;
static exo_phase_input_cursor_t cursor;
static exo_sensor_snapshot_t sample(unsigned k,int64_t time) {
    exo_sensor_snapshot_t s={.sequence=k+1,.reset_epoch=1,.captured_us=time+2000,
        .valid_sensor_mask=EXO_SENSOR_LEFT_HIP_KINEMATICS|EXO_SENSOR_RIGHT_HIP_KINEMATICS};
    exo_sensor_joint_snapshot_t *j[2]={&s.left,&s.right};
    for(unsigned side=0;side<2;side++) {
        double angle=6.28318530718*(time-1000000)*1e-6+side*.8;
        j[side]->joint_sample.position_deg=(float)(20*cos(angle));
        j[side]->joint_sample.velocity_deg_s=(float)(-125.663706*sin(angle));
        j[side]->joint_valid=j[side]->online=true;
        j[side]->source_timestamp_us=(uint64_t)time;j[side]->source_feedback_count=k+1;
    }
    return s;
}
static void prepare(const exo_motion_observation_t *o) {
    memset(&cursor,0,sizeof(cursor));
    exo_motion_observation_t before=*o;
    CHECK(exo_phase_estimator_prepare_input(&cursor,&policy,o,o->captured_us,&input));
    CHECK(memcmp(&before,o,sizeof(before))==0);
}
int main(void) {
    exo_geometry_config_t config;
    exo_motion_observation_default_config(&config);
    CHECK(!config.calibrate_events&&config.model_filter_time);
    config.calibrate_events=true;CHECK(!exo_motion_observer_init(&observer,&config));
    config.calibrate_events=false;config.model_filter_time=false;CHECK(!exo_motion_observer_init(&observer,&config));
    config.model_filter_time=true;CHECK(exo_motion_observer_init(&observer,&config));
    config.mapping[0].origin_offset=.12f;CHECK(exo_motion_observer_init(&shifted,&config));
    exo_phase_input_default_policy(&policy);
    int64_t t=1000000;unsigned valid=0,events=0,cross=0,old_normalization=0;
    for(unsigned k=0;k<1400;k++) {
        t+=k%3==0?5000:k%3==1?10000:15000;
        exo_sensor_snapshot_t s=sample(k,t);
        CHECK(exo_motion_observer_update(&observer,&s,&observation));
        CHECK(exo_motion_observer_update(&shifted,&s,&other));
        CHECK(exo_phase_estimator_prepare_input(&cursor,&policy,&observation,s.captured_us,&input));
        if(k>400) {
            CHECK(input.update_mask[0]&EXO_PHASE_INPUT_TIME);
            CHECK(input.update_mask[0]&EXO_PHASE_INPUT_GEOMETRY);
            CHECK(input.observation.side[0].phase_geometry.phase_01==observation.side[0].phase_geometry.phase_01);
            float delta=exo_phase_wrap_signed(other.side[0].phase_geometry.phase_01-observation.side[0].phase_geometry.phase_01);
            CHECK(fabsf(delta-.12f)<.00001f); /* repeated events never erase offline mapping */
            const exo_observed_phase_t *p=&observation.side[0].phase_geometry;
            CHECK(p->observed_us<p->nominal_us&&p->nominal_us<observation.side[0].source_timestamp_us);
            CHECK(p->age_us==(uint32_t)(s.captured_us-p->observed_us));
            CHECK(!observation.side[0].event_package.own.used_for_calibration);
            valid++;
        }
        if(input.update_mask[0]&EXO_PHASE_INPUT_EVENT)events++;
        if(input.update_mask[0]&EXO_PHASE_INPUT_CROSS){cross++;event_packet=observation;}
        const exo_geometry_event_t *e=&observation.side[0].event_package.own;
        if(e->complete_cycle&&observation.side[0].phase_geometry.valid) {
            CHECK(observation.side[0].phase_geometry.normalization_event_id<e->id);
            CHECK(observation.side[0].phase_time.anchor_event_id==e->id);old_normalization++;
        }
        exo_phase_input_cursor_t before=cursor;
        CHECK(!exo_phase_estimator_prepare_input(&cursor,&policy,&observation,s.captured_us,&input));
        CHECK(memcmp(&cursor,&before,sizeof(cursor))==0);
    }
    CHECK(valid>900&&events>20&&cross>10&&old_normalization>5);
    puts("PASS jittered source timing, shared evidence provenance, no online B anchoring, inbox duplicate rejection");

    prepare(&event_packet);CHECK(input.update_mask[0]&EXO_PHASE_INPUT_EVENT);
    exo_motion_observation_t p=event_packet;
    p.source_snapshot_sequence++;p.captured_us+=10000;
    for(unsigned side=0;side<2;side++) {
        p.side[side].source_count++;p.side[side].source_timestamp_us+=10000;
        p.side[side].phase_time.age_us+=10000;p.side[side].phase_geometry.age_us+=10000;
    }
    p.side[0].event_package.own.tc_us=p.side[0].source_timestamp_us;
    CHECK(exo_phase_estimator_prepare_input(&cursor,&policy,&p,p.captured_us,&input));
    CHECK(!(input.update_mask[0]&EXO_PHASE_INPUT_EVENT));
    CHECK(input.rejection_flags[0]&EXO_PHASE_INPUT_EVENT_REJECTED);
    p=event_packet;p.side[0].event_package.own.te_us=p.side[0].event_package.own.tc_us+1;
    prepare(&p);CHECK(!(input.update_mask[0]&EXO_PHASE_INPUT_EVENT));
    p=event_packet;p.side[0].event_package.own.used_for_calibration=true;
    prepare(&p);CHECK(!(input.update_mask[0]&EXO_PHASE_INPUT_EVENT));
    p=event_packet;p.side[0].event_package.contralateral_source_epoch++;
    prepare(&p);CHECK(input.update_mask[0]&EXO_PHASE_INPUT_EVENT);CHECK(!(input.update_mask[0]&EXO_PHASE_INPUT_CROSS));
    puts("PASS delayed event occurrence/confirmation contract, event de-duplication, correction ownership, cross epoch gate");

    p=observation;p.side[0].phase_geometry.phase_01=NAN;prepare(&p);
    CHECK((input.update_mask[0]&EXO_PHASE_INPUT_TIME)&&!(input.update_mask[0]&EXO_PHASE_INPUT_GEOMETRY));
    CHECK(input.update_mask[1]&EXO_PHASE_INPUT_GEOMETRY);
    p=observation;p.side[0].phase_geometry.observed_us=p.captured_us+1;prepare(&p);
    CHECK(!(input.update_mask[0]&EXO_PHASE_INPUT_GEOMETRY));
    p=observation;p.side[0].phase_geometry.online_calibration_event_id=42;prepare(&p);
    CHECK(!(input.update_mask[0]&EXO_PHASE_INPUT_GEOMETRY));
    policy.allow_modelled_timing=false;prepare(&observation);
    CHECK((input.update_mask[0]&EXO_PHASE_INPUT_TIME)&&!(input.update_mask[0]&EXO_PHASE_INPUT_GEOMETRY));
    exo_phase_input_default_policy(&policy);
    p=observation;p.side[1].source_timestamp_us-=100000;prepare(&p);
    CHECK(!input.update_mask[1]&&(input.update_mask[0]&EXO_PHASE_INPUT_GEOMETRY));
    p=observation;p.side[0].new_sample=false;prepare(&p);CHECK(!input.update_mask[0]);
    puts("PASS per-leg/path invalidity, timestamp rejection, model timing policy and stale-side independence");

    prepare(&observation);exo_phase_input_cursor_t saved=cursor;
    p=observation;p.schema=1;CHECK(!exo_phase_estimator_prepare_input(&cursor,&policy,&p,p.captured_us,&input));
    p=observation;p.clock_id=99;CHECK(!exo_phase_estimator_prepare_input(&cursor,&policy,&p,p.captured_us,&input));
    CHECK(!exo_phase_estimator_prepare_input(&cursor,&policy,&observation,observation.captured_us+50001,&input));
    CHECK(memcmp(&cursor,&saved,sizeof(cursor))==0);
    p=observation;p.source_snapshot_sequence++;p.captured_us+=10000;p.coordinate_epoch=2;
    for(unsigned side=0;side<2;side++) {
        p.side[side].source_epoch=2;p.side[side].source_count=1;p.side[side].source_timestamp_us+=10000;
        p.side[side].phase_time.valid=p.side[side].phase_geometry.valid=false;
        memset(&p.side[side].event_package,0,sizeof(p.side[side].event_package));
    }
    CHECK(exo_phase_estimator_prepare_input(&cursor,&policy,&p,p.captured_us,&input));
    CHECK(cursor.coordinate_epoch==2&&!input.update_mask[0]&&!cursor.side[0].event_id);
    p.source_snapshot_sequence++;p.captured_us+=10000;p.coordinate_epoch=1;
    CHECK(!exo_phase_estimator_prepare_input(&cursor,&policy,&p,p.captured_us,&input));
    exo_phase_estimator_output_t result;memset(&result,0xff,sizeof(result));exo_phase_estimator_output_clear(&result);
    CHECK(!result.side[0].valid&&isnan(result.side[0].phase_01)&&result.side[0].state==EXO_PHASE_ESTIMATOR_UNAVAILABLE);
    puts("PASS clock/schema/horizon contract, coordinate reset, rollback and no fabricated estimator output");

    /* A ramp has an exact first-moment interpretation even with jitter. This
     * checks value/time correspondence independently of a phase estimate. */
    exo_motion_observation_default_config(&config);CHECK(exo_motion_observer_init(&observer,&config));
    t=1000000;
    for(unsigned k=0;k<150;k++) {
        t+=k%2?15000:5000;exo_sensor_snapshot_t s=sample(k,t);
        s.left.joint_sample.position_deg=(float)((t-1000000)*1e-6*10);
        CHECK(exo_motion_observer_update(&observer,&s,&observation));
        if(k>30) {
            const exo_geometry_side_t *side=&observer.geometry.side[0];
            float expected=(float)((side->q_filter_time_us-1000000)*1e-6*10);
            CHECK(fabsf(side->q_filtered-expected)<.0002f);
        }
    }
    puts("PASS filter effective timestamp matches a known ramp under unequal sampling intervals");
    exo_motion_observation_default_config(&config);
    config.hardware_calibrated=true;config.motor_delay_s=.03f;
    config.velocity_residual_limit_deg_s=8;config.diff_noise_sigma_deg_s=2;config.motor_noise_sigma_deg_s=1;
    CHECK(exo_motion_observer_init(&observer,&config));
    for(unsigned k=0;k<1200;k++) {
        t=1000000+(int64_t)k*10000;exo_sensor_snapshot_t s=sample(k,t);
        for(unsigned side=0;side<2;side++) {
            exo_sensor_joint_snapshot_t *j=side?&s.right:&s.left;
            j->joint_sample.velocity_deg_s=(float)(-125.663706*sin(6.28318530718*((t-1000000)*1e-6-.03)+side*.8));
        }
        CHECK(exo_motion_observer_update(&observer,&s,&observation));
    }
    CHECK(observer.geometry.side[0].output.velocity_source==EXO_GEOMETRY_V_MOTOR);
    CHECK(observer.geometry.side[0].output.velocity_residual_rms<2);
    CHECK(observation.side[0].phase_geometry.valid);
    CHECK(llabs(observation.side[0].phase_geometry.nominal_us-(t-30000))<=1);
    CHECK(llabs(observation.side[0].phase_geometry.observed_us-(t-60000))<=10);
    CHECK(observation.side[0].phase_geometry.timing_model_only);
    puts("PASS calibrated synthetic motor delay plus modelled filter delay, without claiming hardware truth");
    return 0;
}
