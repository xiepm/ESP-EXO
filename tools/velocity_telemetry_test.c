/* Tests the production acquisition -> telemetry queue path without motors. */
#ifdef NDEBUG
#undef NDEBUG
#endif
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "exo_sensor_snapshot.h"
#include "exo_telemetry.h"

static exo_sensor_snapshot_builder_t builder;
static exo_sensor_snapshot_t out;
static uint64_t now;
static exo_sensor_joint_snapshot_t joints[2];
static void init(void) {
    const exo_sensor_snapshot_config_t config = {50000,20000,EXO_SENSOR_CURRENT_HARDWARE_MASK};
    assert(exo_sensor_snapshot_builder_init(&builder,&config));
    now=1000000;
    for(unsigned i=0;i<2;i++)joints[i]=(exo_sensor_joint_snapshot_t){
        .snapshot_available=true,.joint_valid=true,.feedback_valid=true,.online=true,
        .mapping_valid=true,.direction_valid=true,.zero_valid=true,.position_epoch=1};
}
static void tick(float left, float right, float lv, float rv) {
    now+=10000;
    joints[0].joint_sample.position_deg=left;joints[1].joint_sample.position_deg=right;
    joints[0].joint_sample.velocity_deg_s=lv;joints[1].joint_sample.velocity_deg_s=rv;
    for(unsigned i=0;i<2;i++){joints[i].source_timestamp_us=now;joints[i].source_feedback_count++;}
    assert(exo_sensor_snapshot_build(&builder,now,joints,joints+1,&out));
    /* Raw input, including its sign and amplitude, must survive unchanged. */
    assert(out.left.joint_sample.velocity_deg_s==lv && out.right.joint_sample.velocity_deg_s==rv);
}
static void stationary_recording(const char *path) {
    FILE *f=fopen(path,"r");assert(f);float lq,rq,lv,rv;unsigned n=0,valid=0,wire=0;
    init();assert(exo_telemetry_init());assert(exo_telemetry_start(10,3,NULL));
    /* Recorded static angle/raw-speed pairs used as an input-noise fixture
     * at a synthetic 100 Hz cadence, NOT a reconstruction of missing samples. */
    while(fscanf(f,"%f,%f,%f,%f\n",&lq,&rq,&lv,&rv)==4) {
        tick(lq,rq,lv,rv);n++;
        if(n>2){assert(out.left.position_velocity_valid&&out.right.position_velocity_valid);
            assert(out.left.position_velocity_deg_s==0&&out.right.position_velocity_deg_s==0);valid++;}
        exo_telemetry_input_t in={.timestamp_us=(int64_t)now,.system_state=1};
        exo_telemetry_set_joint_motion(&in,&out);exo_telemetry_push(&in);
        exo_telemetry_sample_t s;
        if(exo_telemetry_pop(&s) && n>2){
            assert((s.left_valid_channel_mask&3)==3 && (s.right_valid_channel_mask&3)==3);
            assert(s.left_velocity_x100_rad_s==0 && s.right_velocity_x100_rad_s==0);
            assert(s.system_state==1 && s.sample_flags==0);wire++;
        }
    }
    fclose(f);assert(n==128&&valid==126&&wire>10);
    printf("PASS recorded stationary noise fixture: %u/128 initialized estimates zero; %u valid 10 Hz wire samples zero (synthetic 100 Hz input cadence)\n",valid,wire);
}
static void motion(void) {
    for(int sign=-1;sign<=1;sign+=2)for(unsigned speed=5;speed<=100;speed+=5){
        init();float sum=0;
        for(unsigned n=0;n<210;n++) {
            const float q=sign*(float)speed*n*.01f+(n%2?.0573f:-.0573f);
            tick(q,-q,n%2?8:-7,n%2?-7:8);
            if(n>=10){assert(out.left.position_velocity_valid&&out.right.position_velocity_valid);
                assert(sign*out.left.position_velocity_deg_s>=0);
                assert(fabsf(out.left.position_velocity_deg_s+out.right.position_velocity_deg_s)<.001f);
                sum+=out.left.position_velocity_deg_s;}
        }
        assert(fabsf(sum/200-sign*(float)speed)<.1f);
    }
    init();
    for(unsigned n=0;n<1000;n++) {
        const float q=35.75f+(n%2?.0573f:-.0573f);
        tick(q,14.55f+(n%2?-.0573f:.0573f),n%2?8:-7,n%2?-7:8);
        if(n>=10)assert(out.left.position_velocity_deg_s==0&&out.right.position_velocity_deg_s==0);
    }
    for(unsigned k=1;k<=4;k++) {
        const float speed=.5f*k;init();float sum=0;
        for(unsigned n=0;n<1010;n++) {
            const float q=speed*n*.01f+(n%2?.0573f:-.0573f);
            tick(q,-q,7,-7);
            if(n>=210)sum+=out.left.position_velocity_deg_s;
        }
        assert(fabsf(sum/800-speed)<.03f);
    }
    puts("PASS 0.1146-degree stationary angle jitter settles to zero; slow 0.5/1/1.5/2 deg/s mean preserved");
    init();for(unsigned n=0;n<20;n++)tick(n,-(float)n,6,-6);
    tick(18.5f,-18.5f,6,-6);assert(out.left.position_velocity_valid&&out.right.position_velocity_valid);
    assert(out.left.position_velocity_deg_s==0&&out.right.position_velocity_deg_s==0);
    tick(18,-18,6,-6);tick(17.5f,-17.5f,6,-6);
    assert(out.left.position_velocity_deg_s<0&&out.right.position_velocity_deg_s>0);
    for(unsigned n=0;n<10;n++){tick(17.5f,-17.5f,6,-6);
        if(n>=2)assert(out.left.position_velocity_deg_s==0&&out.right.position_velocity_deg_s==0);}
    /* No clipping hides true overspeed. */
    for(unsigned n=0;n<20;n++)tick(17.5f+n*7,-17.5f-n*7,0,0);
    assert(out.left.position_velocity_deg_s>600&&out.right.position_velocity_deg_s<-600);
    puts("PASS bilateral 5..100 deg/s with angle noise, 0.5-degree reversal immediate zero, reacquisition 20 ms, stop 30 ms, no overspeed clipping");
}
static void validity(void) {
    init();for(unsigned n=0;n<10;n++)tick(n,-(float)n,0,0);
    const float prior=out.right.position_velocity_deg_s;
    /* Repeated source time is not another measurement; a stale source is invalid. */
    assert(exo_sensor_snapshot_build(&builder,now+1000,joints,joints+1,&out));
    assert(out.right.position_velocity_deg_s==prior);
    assert(exo_sensor_snapshot_build(&builder,now+51000,joints,joints+1,&out));
    assert(!out.left.position_velocity_valid&&!out.right.position_velocity_valid);
    exo_telemetry_input_t in={0};exo_telemetry_set_joint_motion(&in,&out);
    assert(!in.joint_velocity_deg_s.left_valid&&!in.joint_velocity_deg_s.right_valid);
    now+=60000;tick(9,-9,0,0);assert(!out.left.position_velocity_valid);
    tick(10,-10,0,0);tick(11,-11,0,0);assert(out.left.position_velocity_valid);
    joints[0].zero_source_feedback_count++;
    tick(-45,-12,0,0);assert(!out.left.position_velocity_valid&&out.right.position_velocity_valid);
    assert(fabsf(out.right.position_velocity_deg_s+100)<.1f);
    tick(-44,-13,0,0);tick(-43,-14,0,0);assert(out.left.position_velocity_valid);
    joints[0].online=false;tick(-42,-15,0,0);
    assert(!out.left.position_velocity_valid&&out.right.position_velocity_valid);
    joints[0].online=true;tick(-41,-16,0,0);assert(!out.left.position_velocity_valid);
    tick(NAN,-17,0,0);assert(!out.left.position_velocity_valid&&out.right.position_velocity_valid);
    tick(-40,-18,0,0);tick(-39,-19,0,0);tick(-38,-20,0,0);assert(out.left.position_velocity_valid);
    joints[0].source_feedback_count=0;tick(-37,-21,0,0);assert(!out.left.position_velocity_valid&&out.right.position_velocity_valid);
    assert(exo_sensor_snapshot_build(&builder,now-10000,joints,joints+1,&out));
    assert(!out.left.position_velocity_valid&&!out.right.position_velocity_valid);
    puts("PASS duplicate/stale/nonfinite/rollback feedback, zero changes, independent leg loss and warmup validity");
}
int main(int argc,char **argv){assert(argc==2);stationary_recording(argv[1]);motion();validity();return 0;}
