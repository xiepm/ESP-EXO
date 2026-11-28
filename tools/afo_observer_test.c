#include "exo_afo_observer.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
static exo_sensor_snapshot_t sample(unsigned n,float left_hz,float right_hz) {
    int64_t t=1000000+(int64_t)n*10000;
    exo_sensor_snapshot_t s={.captured_us=t,.sequence=n+1,.reset_epoch=1,.valid_sensor_mask=3};
    exo_sensor_joint_snapshot_t *j[2]={&s.left,&s.right};
    for(unsigned i=0;i<2;i++) {
        float a=2*EXO_ADAPTIVE_PI*(i?right_hz:left_hz)*n*.01f;
        *j[i]=(exo_sensor_joint_snapshot_t){.source_timestamp_us=(uint64_t)t,.source_feedback_count=n+1,
            .position_epoch=1,.online=true,.joint_valid=true};
        j[i]->joint_sample.position_deg=10+20*cosf(a);
    }
    return s;
}
static void faults(void) {
    exo_afo_observer_t a;exo_afo_aux_output_t out;exo_afo_observer_init(&a);
    for(unsigned n=0;n<1000;n++){exo_sensor_snapshot_t s=sample(n,1,1.2f);exo_afo_observer_update(&a,&s,NULL,&out);}
    assert(out.side[0].valid&&out.side[1].valid);
    exo_sensor_snapshot_t s=sample(999,1,1.2f);
    exo_afo_t old=a.side[0].kernel;
    s.sequence++;s.captured_us+=10000;
    exo_afo_observer_update(&a,&s,NULL,&out);
    assert(memcmp(&old,&a.side[0].kernel,sizeof old)==0);
    assert(!out.side[0].new_sample&&!out.side[0].frequency_rate_valid&&isnan(out.side[0].frequency_rate_hz_s));
    assert(out.side[0].output_us-out.side[0].sample_us==10000);
    s.sequence++;s.captured_us+=50000;
    exo_afo_observer_update(&a,&s,NULL,&out);
    assert(!out.side[0].valid&&!out.side[0].fresh&&(out.side[0].reasons&EXO_AFO_AUX_STALE));
    s=sample(1006,1,1.2f);exo_afo_observer_update(&a,&s,NULL,&out);
    assert(out.side[0].initialized_this_sample&&!out.side[0].frequency_rate_valid);
    assert(out.side[0].reset_reason==EXO_AFO_AUX_INTERVAL);
    /* Invalid left source cannot mutate the right kernel or its generation. */
    unsigned gen=out.side[1].generation;
    s=sample(1007,1,1.2f);s.left.joint_valid=false;exo_afo_observer_update(&a,&s,NULL,&out);
    assert(out.side[0].state==EXO_AFO_AUX_LOST&&out.side[1].generation==gen);
    s=sample(1008,1,1.2f);exo_afo_observer_update(&a,&s,NULL,&out);
    assert(out.side[0].initialized_this_sample&&!out.side[0].frequency_rate_valid);
    s=sample(1009,1,1.2f);s.left.source_feedback_count--;exo_afo_observer_update(&a,&s,NULL,&out);
    assert(out.side[0].reasons&EXO_AFO_AUX_SIGNATURE);
    s=sample(1010,1,1.2f);s.left.source_timestamp_us+=1;exo_afo_observer_update(&a,&s,NULL,&out);
    assert(out.side[0].reasons&EXO_AFO_AUX_SIGNATURE);
    s=sample(1011,1,1.2f);s.left.joint_sample.position_deg=NAN;exo_afo_observer_update(&a,&s,NULL,&out);
    assert(out.side[0].reasons&EXO_AFO_AUX_INPUT);
    s=sample(1012,1,1.2f);s.left.motor_fault=true;exo_afo_observer_update(&a,&s,NULL,&out);
    assert(out.side[0].reasons&EXO_AFO_AUX_INPUT);
    s=sample(1013,1,1.2f);exo_afo_observer_update(&a,&s,NULL,&out);
    s=sample(1014,1,1.2f);s.left.position_epoch=2;exo_afo_observer_update(&a,&s,NULL,&out);
    assert(out.side[0].initialized_this_sample&&out.side[0].reset_reason==EXO_AFO_AUX_EPOCH);
    s=sample(1015,1,1.2f);s.reset_epoch=2;exo_afo_observer_update(&a,&s,NULL,&out);
    assert(out.side[0].initialized_this_sample&&out.side[1].initialized_this_sample);
    /* Clock rollback and contradictory duplicate payload are not integrated. */
    s.sequence--;s.captured_us-=10000;exo_afo_observer_update(&a,&s,NULL,&out);
    assert(out.side[0].reasons&EXO_AFO_AUX_SIGNATURE);
    exo_afo_observer_init(&a);s=sample(0,1,1);exo_afo_observer_update(&a,&s,NULL,&out);
    s.left.joint_sample.position_deg+=1;exo_afo_observer_update(&a,&s,NULL,&out);
    assert(out.side[0].reasons&EXO_AFO_AUX_SIGNATURE);
    exo_afo_observer_init(&a);s=sample(0,1,1);exo_afo_observer_update(&a,&s,NULL,&out);
    s.sequence++;s.captured_us+=500;s.left.source_timestamp_us+=500;s.left.source_feedback_count++;
    exo_afo_observer_update(&a,&s,NULL,&out);
    assert(out.side[0].initialized_this_sample&&(out.side[0].reasons&EXO_AFO_AUX_INTERVAL));
    exo_afo_observer_init(&a);s=sample(0,1,1);exo_afo_observer_update(&a,&s,NULL,&out);
    s.sequence++;s.captured_us+=10000;s.left.source_timestamp_us+=100000;
    exo_afo_observer_update(&a,&s,NULL,&out);
    s.sequence++;s.captured_us+=10000;s.left.source_timestamp_us-=100000;
    exo_afo_observer_update(&a,&s,NULL,&out);
    assert(out.side[0].source_us==1000000&&out.side[0].source_count==1);
    assert(out.side[0].data_valid&&!out.side[0].valid&&!out.side[0].new_sample&&!out.side[0].oscillator_available);
    puts("PASS faults, duplicate, clock/signature, interval, epoch, independent recovery");
}
static void stop_resume(void) {
    exo_afo_observer_t a;exo_afo_aux_output_t out;exo_afo_observer_init(&a);unsigned stopped_generation=0;
    for(unsigned n=0;n<2500;n++) {
        exo_sensor_snapshot_t s=sample(n,1,1.2f);
        if(n>=1000&&n<1500)s.left.joint_sample.position_deg=30;
        exo_afo_observer_update(&a,&s,NULL,&out);
        if(n==1200)stopped_generation=out.side[0].generation;
        if(n>=1200&&n<1500) {
            assert(out.side[0].state==EXO_AFO_AUX_STOPPED&&!out.side[0].valid);
            assert(!out.side[0].oscillator_available&&out.side[0].generation==stopped_generation);
            assert(!out.side[0].frequency_rate_valid&&out.side[1].valid);
        }
        if(n==1510)assert(out.side[0].generation==stopped_generation+1);
    }
    assert(out.side[0].valid&&out.side[1].valid);
    puts("PASS stop freezes oscillator once, fresh motion reacquires, opposite leg unaffected");
}
static void signal_and_mapping(void) {
    exo_afo_observer_t a,b;exo_afo_aux_output_t out,without;exo_motion_observer_t m;
    exo_geometry_config_t c;exo_motion_observation_default_config(&c);assert(exo_motion_observer_init(&m,&c));
    exo_afo_observer_init(&a);exo_afo_observer_init(&b);
    unsigned valid[2]={0},mapped[2]={0};double errors[2]={0},residuals[2]={0};
    float previous[2]={0};int64_t previous_t[2]={0};
    clock_t begin=clock();
    for(unsigned n=0;n<4000;n++) {
        exo_sensor_snapshot_t s=sample(n,1,1.2f);exo_motion_observation_t obs;
        assert(exo_motion_observer_update(&m,&s,&obs));
        exo_afo_observer_update(&a,&s,&obs,&out);
        exo_afo_observer_update(&b,&s,NULL,&without);
        for(unsigned i=0;i<2;i++) {
            assert(memcmp(&a.side[i].kernel,&b.side[i].kernel,sizeof(exo_afo_t))==0);
            assert(!out.side[i].event_initialized_oscillator&&!out.side[i].event_corrected_oscillator);
            assert(!out.side[i].time_mapping_validated);
            if(out.side[i].frequency_rate_valid) {
                float dt=(out.side[i].sample_us-previous_t[i])*1e-6f;
                assert(fabsf(out.side[i].frequency_rate_hz_s-(out.side[i].frequency_hz-previous[i])/dt)<1e-5f);
            }
            previous[i]=out.side[i].frequency_hz;previous_t[i]=out.side[i].sample_us;
            assert(!without.side[i].reference_valid&&isnan(without.side[i].reference_phase_01));
            if(n>2500) {
                valid[i]+=out.side[i].valid;mapped[i]+=out.side[i].reference_valid;
                errors[i]+=fabsf(out.side[i].frequency_hz-(i?1.2f:1));
                residuals[i]+=out.side[i].residual_deg*out.side[i].residual_deg;
            }
        }
    }
    for(unsigned i=0;i<2;i++) {
        printf("side=%u valid=%u mapped=%u frequency_mae=%gHz reconstruction_rms=%gdeg\n",
            i,valid[i],mapped[i],errors[i]/1499,sqrt(residuals[i]/1499));
        assert(valid[i]>1400&&mapped[i]>1400&&errors[i]/1499<.04&&sqrt(residuals[i]/1499)<2);
    }
    printf("host whole signal test cpu_ms=%.3f context_bytes=%zu output_bytes=%zu (not target WCET)\n",
        1000.*(clock()-begin)/CLOCKS_PER_SEC,sizeof(a),sizeof(out));
    puts("PASS known dual cadence, residual accuracy, event mapping cannot mutate oscillator, source-dt derivative");
}
static exo_motion_observation_t event_at(const exo_sensor_snapshot_t *s,uint64_t id,int64_t te) {
    exo_motion_observation_t o={.schema=EXO_MOTION_OBSERVATION_SCHEMA,
        .clock_id=EXO_OBSERVATION_CLOCK_MONOTONIC_US,.phase_origin=EXO_OBSERVATION_HIP_FLEXION_PEAK,
        .source_snapshot_sequence=s->sequence,.coordinate_epoch=s->reset_epoch,.captured_us=s->captured_us};
    o.side[0].source_count=s->left.source_feedback_count;o.side[0].source_epoch=s->reset_epoch;
    o.side[0].source_timestamp_us=(int64_t)s->left.source_timestamp_us;
    o.side[0].event_package.source_epoch=s->reset_epoch;
    o.side[0].event_package.own=(exo_geometry_event_t){.id=id,.te_us=te,.tc_us=s->captured_us,
        .accepted=true,.confirmed=true,.complete_cycle=true,.kind=EXO_GEOMETRY_HIP_FLEXION_PEAK,.period_s=1};
    return o;
}
static void mapping_contract(void) {
    exo_afo_observer_t a;exo_afo_aux_output_t out;exo_afo_observer_init(&a);
    for(unsigned n=0;n<1000;n++) {exo_sensor_snapshot_t s=sample(n,1,1);exo_afo_observer_update(&a,&s,NULL,&out);}
    float before=out.side[0].oscillator_phase_01;
    exo_sensor_snapshot_t s=sample(1000,1,1);
    exo_motion_observation_t e=event_at(&s,42,s.captured_us-5000);
    exo_afo_observer_update(&a,&s,&e,&out);
    assert(out.side[0].reference_valid&&out.side[0].mapping_updated);
    assert(out.side[0].mapping_event_id==42&&out.side[0].mapping_event_us==s.captured_us-5000);
    float change=exo_adaptive_circular_error((out.side[0].oscillator_phase_01-before)*2*EXO_ADAPTIVE_PI)/(2*EXO_ADAPTIVE_PI);
    float mapped=exo_adaptive_circular_error((before+.5f*change+out.side[0].reference_offset_cycle)*2*EXO_ADAPTIVE_PI);
    assert(fabsf(mapped)<1e-5f); /* align te, never confirmation tc */
    s=sample(1001,1,1);e=event_at(&s,43,s.captured_us-10000);e.side[0].event_package.source_epoch++;
    exo_afo_observer_update(&a,&s,&e,&out);
    assert(out.side[0].mapping_event_id==42&&!out.side[0].mapping_updated);
    for(unsigned n=1002;n<=1170;n++) {s=sample(n,1,1);exo_afo_observer_update(&a,&s,NULL,&out);}
    assert(!out.side[0].reference_valid&&isnan(out.side[0].reference_phase_01)&&out.side[0].mapping_reason==EXO_AFO_MAP_EXPIRED);
    s=sample(1171,1,1);e=event_at(&s,44,s.captured_us-1000000);
    exo_afo_observer_update(&a,&s,&e,&out);
    assert(!out.side[0].reference_valid&&out.side[0].mapping_reason==EXO_AFO_MAP_NO_HISTORY);
    /* Accepted-source dt, not publication dt, drives both integration and rate. */
    float f=out.side[0].frequency_hz;
    s=sample(1173,1,1);s.captured_us+=7000;
    exo_afo_observer_update(&a,&s,NULL,&out);
    assert(fabsf(out.side[0].sample_dt_s-.02f)<1e-7f&&out.side[0].source_age_us==7000);
    assert(fabsf(out.side[0].frequency_rate_hz_s-(out.side[0].frequency_hz-f)/.02f)<1e-5f);
    a.side[0].kernel.phase_rad=NAN;
    s=sample(1174,1,1);exo_afo_observer_update(&a,&s,NULL,&out);
    assert(out.side[0].state==EXO_AFO_AUX_LOST&&out.side[0].reasons==EXO_AFO_AUX_NUMERIC);
    assert(out.side[1].valid);
    puts("PASS event occurrence-time interpolation, identity, expiry, missing history, source dt and numeric isolation");
}
static void overhead(void) {
    static exo_sensor_snapshot_t samples[1000];
    for(unsigned n=0;n<1000;n++)samples[n]=sample(n,1,1.2f);
    exo_afo_observer_t a;exo_afo_aux_output_t out;
    clock_t begin=clock();
    for(unsigned k=0;k<100;k++) {
        exo_afo_observer_init(&a);
        for(unsigned n=0;n<1000;n++)exo_afo_observer_update(&a,&samples[n],NULL,&out);
    }
    printf("host auxiliary two-leg mean_us=%.3f (100000 updates, no events, not ESP32 WCET)\n",
        1e6*(clock()-begin)/CLOCKS_PER_SEC/100000.);
}
static void cadence_change(void) {
    exo_afo_observer_t a;exo_afo_aux_output_t out;exo_afo_observer_init(&a);
    double phase=0,integrated_rate=0;float start_hz=0;
    for(unsigned n=0;n<6000;n++) {
        float hz=n<2000?1:n<4000?1+.0002f*(n-2000):1.4f;
        phase+=hz*.01;
        exo_sensor_snapshot_t s=sample(n,1,1);
        s.left.joint_sample.position_deg=10+20*cos(2*EXO_ADAPTIVE_PI*phase);
        exo_afo_observer_update(&a,&s,NULL,&out);
        if(n==1999)start_hz=out.side[0].frequency_hz;
        if(n>=2000) {
            assert(out.side[0].generation==1&&out.side[0].frequency_rate_valid);
            integrated_rate+=out.side[0].frequency_rate_hz_s*out.side[0].sample_dt_s;
        }
    }
    assert(out.side[0].valid&&fabsf(out.side[0].frequency_hz-1.4f)<.04f);
    assert(integrated_rate>.35&&fabs(integrated_rate-(out.side[0].frequency_hz-start_hz))<1e-5);
    printf("PASS 1->1.4 Hz ramp: final_hz=%g integrated_rate=%gHz, no initialization jump\n",
        out.side[0].frequency_hz,integrated_rate);
}
int main(void){faults();stop_resume();signal_and_mapping();mapping_contract();cadence_change();overhead();return 0;}
