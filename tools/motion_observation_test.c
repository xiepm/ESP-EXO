#include "exo_motion_observation.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define CHECK(x) do { if(!(x)){fprintf(stderr,"FAIL %d: %s\n",__LINE__,#x);exit(1);} } while(0)
#define PI 3.14159265358979323846
static exo_motion_observer_t observer;
static exo_geometry_config_t config;
static exo_motion_observation_t output;
static float baseline[1200][4];
static exo_sensor_snapshot_t sample(unsigned k, float right_hz) {
    int64_t t=1000000+(int64_t)k*10000;
    exo_sensor_snapshot_t s={.captured_us=t,.sequence=k+1,.reset_epoch=1,
        .valid_sensor_mask=EXO_SENSOR_LEFT_HIP_KINEMATICS|EXO_SENSOR_RIGHT_HIP_KINEMATICS};
    exo_sensor_joint_snapshot_t *j[2]={&s.left,&s.right};
    for(unsigned i=0;i<2;i++) {
        double hz=i?right_hz:1, a=2*PI*hz*k*.01+(i?.8:0);
        j[i]->joint_sample.position_deg=(float)(20*cos(a));
        j[i]->joint_sample.velocity_deg_s=(float)(-40*PI*hz*sin(a));
        j[i]->joint_valid=j[i]->online=j[i]->feedback_valid=true;
        j[i]->source_timestamp_us=(uint64_t)t;j[i]->source_feedback_count=k+1;
    }
    return s;
}
static void init(void) {
    exo_motion_observation_default_config(&config);
    CHECK(exo_motion_observer_init(&observer,&config));
}
static void update(exo_sensor_snapshot_t *s) {
    exo_sensor_snapshot_t before=*s;
    CHECK(exo_motion_observer_update(&observer,s,&output));
    CHECK(memcmp(&before,s,sizeof(before))==0);
}
static void warm(void) {for(unsigned k=0;k<1000;k++){exo_sensor_snapshot_t s=sample(k,1);update(&s);}}
int main(void) {
    init();unsigned events=0,cross=0;uint64_t event_id=0;
    for(unsigned k=0;k<1200;k++) {
        exo_sensor_snapshot_t s=sample(k,1);update(&s);
        CHECK(output.schema==2&&output.clock_id==EXO_OBSERVATION_CLOCK_MONOTONIC_US);
        CHECK(output.phase_origin==EXO_OBSERVATION_HIP_FLEXION_PEAK);
        CHECK(output.source_snapshot_sequence==s.sequence);
        exo_motion_observation_side_t *o=&output.side[0];
        if(k>300) {
            CHECK(o->phase_time.valid&&o->phase_geometry.valid);
            CHECK(o->phase_time.observed_us==s.captured_us);
            CHECK(llabs(s.captured_us-o->phase_geometry.observed_us-35000)<=10);
            CHECK(o->phase_geometry.age_us==(uint32_t)(s.captured_us-o->phase_geometry.observed_us));
            CHECK(o->phase_geometry.nominal_us==s.captured_us-5000);
            CHECK(o->phase_geometry.timing_model_only);
            CHECK(o->phase_time.anchor_event_id&&o->phase_time.period_event_id);
            CHECK(o->phase_geometry.normalization_event_id&&o->phase_geometry.period_event_id);
            CHECK(!o->phase_geometry.anchor_event_id&&!o->phase_geometry.online_calibration_event_id);
            CHECK(!o->event_package.own.used_for_calibration);
            CHECK(observer.geometry.side[0].mapping.applied==0&&observer.geometry.side[0].mapping.target==0);
            CHECK(o->phase_geometry.phase_01==observer.geometry.side[0].output.phase_geometry);
            CHECK(fabsf(o->phase_time.period_s-1)<.01f);
        }
        if(o->event_package.own.confirmed) {
            CHECK(o->event_package.own.id>event_id);event_id=o->event_package.own.id;events++;
            CHECK(o->event_package.own.tc_us>=o->event_package.own.te_us);
            if(o->event_package.contralateral_available) {
                CHECK(isfinite(o->event_package.contralateral_angle_deg));
                CHECK(isfinite(o->event_package.contralateral_velocity_deg_s));
                CHECK(o->event_package.period_available&&o->event_package.event_available);
                CHECK(o->event_package.contralateral_observed_us==o->event_package.own.te_us);
                CHECK(o->event_package.support_mask==1); /* default template disabled */
                CHECK(o->event_package.contralateral_source_epoch==o->source_epoch);
                CHECK(o->event_package.combined_quality>=0&&o->event_package.combined_quality<=1);cross++;
            }
        }
        baseline[k][0]=o->phase_time.phase_01;baseline[k][1]=o->phase_geometry.phase_01;
        baseline[k][2]=o->phase_time.quality_01;baseline[k][3]=o->phase_geometry.quality_01;
    }
    CHECK(events>15&&cross>10);puts("PASS timestamps, immutable snapshot, unique event IDs and bilateral evidence");
    init();
    for(unsigned k=0;k<1200;k++) {
        exo_sensor_snapshot_t s=sample(k,1);s.right.joint_valid=false;update(&s);
        exo_motion_observation_side_t *o=&output.side[0];
        float v[4]={o->phase_time.phase_01,o->phase_geometry.phase_01,o->phase_time.quality_01,o->phase_geometry.quality_01};
        for(unsigned j=0;j<4;j++)CHECK((isnan(v[j])&&isnan(baseline[k][j]))||v[j]==baseline[k][j]);
        CHECK(!o->event_package.contralateral_available);
        CHECK(o->event_package.combined_quality==o->event_package.own_quality);
        CHECK(!output.side[1].phase_time.valid&&!output.side[1].phase_geometry.valid);
    }
    puts("PASS missing contralateral input never changes own phases or own quality");
    init();warm();exo_sensor_snapshot_t s=sample(999,1);
    float held=output.side[0].phase_geometry.phase_01;
    update(&s);CHECK(!output.side[0].new_sample&&!output.side[0].event_package.own.confirmed);
    CHECK(output.side[0].phase_geometry.phase_01==held);
    CHECK(!observer.geometry.side[0].output.event_valid);
    s.captured_us+=60000;s.sequence++;update(&s);
    CHECK(!output.side[0].phase_time.valid&&!output.side[0].phase_geometry.valid);
    CHECK(isnan(output.side[0].phase_time.phase_01));puts("PASS repeated events suppressed and stale observations invalid");
    init();warm();event_id=observer.geometry.side[0].event.event_id;
    s=sample(1000,1);s.left.joint_valid=false;update(&s);
    for(unsigned k=1001;k<1600;k++){s=sample(k,1);update(&s);}
    CHECK(observer.geometry.side[0].event.event_id>event_id);
    CHECK(output.side[0].phase_geometry.valid);puts("PASS input-loss reacquisition preserves event ID monotonicity");
    s=sample(1600,1);s.reset_epoch=2;update(&s);
    CHECK(!output.side[0].phase_time.valid&&!output.side[0].phase_geometry.valid);
    CHECK(output.side[0].source_epoch==2);puts("PASS coordinate reset clears all phase history");
    init();config.hardware_calibrated=true;config.motor_delay_s=0;
    config.diff_noise_sigma_deg_s=2;config.motor_noise_sigma_deg_s=1;
    config.velocity_residual_limit_deg_s=5;CHECK(exo_motion_observer_init(&observer,&config));
    for(unsigned k=0;k<1000;k++){s=sample(k,1);s.left.joint_sample.velocity_deg_s=800;update(&s);}
    CHECK(output.side[0].phase_time.valid&&!output.side[0].phase_geometry.valid);
    CHECK(output.side[0].observation_quality.rejection_flags&EXO_GEOMETRY_SPEED_DISAGREEMENT);
    CHECK(observer.geometry.side[0].event.accepted_cycles>5);
    puts("PASS motor-speed disagreement rejects geometry but preserves event/time path");
    init();config.mapping[0]=(exo_phase_lut_t){.count=3,.x={0,.5f,1},.y={0,.5f,1},.reject_unsupported=true};
    CHECK(exo_motion_observer_init(&observer,&config));warm();
    CHECK(output.side[0].phase_time.valid&&!output.side[0].phase_geometry.valid);
    CHECK(isnan(output.side[0].phase_geometry.phase_01));puts("PASS unsupported LUT has no time-to-geometry fallback");
    init();for(unsigned k=0;k<1200;k++){s=sample(k,.7f);update(&s);}
    CHECK(output.side[0].phase_time.valid&&output.side[1].phase_time.valid);
    CHECK(output.side[1].phase_time.period_s-output.side[0].phase_time.period_s>.35f);
    puts("PASS independent bilateral cadence and no forced half-cycle synchronization");
    init();config.filter_tau_s=INFINITY;CHECK(!exo_motion_observer_init(&observer,&config));
    init();config.backward_tolerance_cycle=-1;CHECK(!exo_motion_observer_init(&observer,&config));
    init();warm();s=sample(500,1);
    CHECK(!exo_motion_observer_update(&observer,&s,&output));
    CHECK(!output.side[0].phase_time.valid&&!output.side[0].phase_geometry.valid);
    puts("PASS nonfinite config and snapshot rollback rejected");
    printf("context_bytes=%zu output_bytes=%zu\n",sizeof(observer),sizeof(output));
    return 0;
}
