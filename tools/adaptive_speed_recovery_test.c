/* Exact recorded speed boundary + full shared-phase product path, no hardware. */
#define EXO_ADAPTIVE_MODE_MAIN unused_speed_recovery_main
#include "adaptive_mode_replay.c"
static float reference[2300][2];
static bool run(unsigned affected,unsigned variant) {
    ASSERT_TRUE(mode_begin(EXO_ASSIST_EXEC_ACTIVE,15000,100,100),"one START");
    exo_gait_estimator_t e;ASSERT_TRUE(exo_gait_estimator_init(&e,&k_gait_config),"gait init");
    unsigned resumed=0;bool recovering_seen=false,recovered=false,hard_seen=false;
    for(unsigned n=0;n<2300;n++) {
        int64_t now=10000+(int64_t)n*10000;float a=n*.01f*2*PI_F;
        exo_sensor_snapshot_t s={.captured_us=now,.sequence=n+1,.reset_epoch=1,
            .valid_sensor_mask=EXO_SENSOR_LEFT_HIP_KINEMATICS|EXO_SENSOR_RIGHT_HIP_KINEMATICS};
        /* Identical inputs expose fixed side bias; normal stages may be nonzero. */
        s.left=s.right=make_joint(10+20*cosf(a),-40*PI_F*sinf(a),now,n+1);
        exo_sensor_joint_snapshot_t *j=affected?&s.right:&s.left;
        if(variant&&n==999) {j->joint_sample.position_deg=43.95866012573242f;j->joint_sample.velocity_deg_s=-785.2516479492188f;}
        if(variant&&n==1000) {j->joint_sample.position_deg=23.3420352935791f;j->joint_sample.velocity_deg_s=-1099.767822265625f;}
        if(variant&&n==1001) {j->joint_sample.position_deg=12.308438301086426f;j->joint_sample.velocity_deg_s=-877.8832397460938f;}
        if(variant==2&&n>=1000&&n<=1012)j->joint_sample.velocity_deg_s=-1100; // >100ms hard latch
        if(variant==3&&n==1000)j->joint_sample.velocity_deg_s=NAN;
        if(variant==4&&n==1000){j->age_us=60000;j->source_timestamp_us=now-60000;}
        if(variant==5&&n==1000)j->joint_sample.position_deg=181;
        exo_gait_estimate_t g;ASSERT_TRUE(exo_gait_estimator_update(&e,&s,&g),"gait");
        mock_clock=now;exo_adaptive_runtime_update_with_gait(&s,&g,current_assist.activation_epoch,3,false);
        ASSERT_TRUE(exo_assist_process_tick(&s,&g,&last_policy)==ESP_OK,"policy");
        ASSERT_TRUE(exo_controller_process_tick(now,&last_policy,s.sequence,g.sequence,&last_tick)==ESP_OK,"paired submit");
        exo_adaptive_runtime_finish(s_last_sent.left.torque_ff_nm,s_last_sent.right.torque_ff_nm,true,true,100);
        exo_adaptive_log_t log;ASSERT_TRUE(exo_adaptive_runtime_snapshot(&log),"log");
        float tau[2]={s_last_sent.left.torque_ff_nm,s_last_sent.right.torque_ff_nm};
        for(unsigned i=0;i<2;i++) {
            const exo_sensor_joint_snapshot_t *x=i?&s.right:&s.left;
            ASSERT_TRUE(isfinite(tau[i])&&fabsf(tau[i])<=15.0001f,"finite/torque limit");
            if(!isfinite(x->joint_sample.velocity_deg_s)||fabsf(x->joint_sample.velocity_deg_s)>600)
                ASSERT_TRUE(tau[i]==0,"600 deg/s never bypassed");
            else ASSERT_TRUE(tau[i]*x->joint_sample.velocity_deg_s>=-1e-6f,"no opposing command");
        }
        if(!variant) {
            reference[n][0]=tau[0];reference[n][1]=tau[1];
            ASSERT_TRUE(tau[0]==tau[1],"identical input symmetry");
        } else ASSERT_TRUE(tau[1-affected]==reference[n][1-affected],"other leg unchanged by local speed failure");
        const exo_adaptive_leg_output_t *o=&log.output.leg[affected];
        if(variant==1&&n>=1000) {
            ASSERT_TRUE(!o->rearm_required,"brief finite speed failure must not permanently latch");
            if(n<=1010)ASSERT_TRUE(tau[affected]==0,"fresh in-range dwell before recovery");
            if(n==1000)ASSERT_TRUE((o->faults&EXO_ADAPTIVE_FAULT_RANGE)&&!o->data_valid,"bad sample is output-closed, not accepted as valid");
            if(n>1001&&o->faults&EXO_ADAPTIVE_FAULT_PHASE)recovering_seen=true;
            if(fabsf(tau[affected])>.01f){
                ASSERT_TRUE(g.side[affected].origin_timestamp_us>10020000,"new same-side origin after last overspeed");
                resumed++;recovered=true;
            }
        }
        if(variant>=2&&n>=1013) {
            ASSERT_TRUE(o->rearm_required&&tau[affected]==0,"sustained/nonfinite/stale/angle fault stays latched");hard_seen=true;
        }
    }
    if(variant==1)ASSERT_TRUE(recovering_seen&&recovered&&resumed>400,"recovery without another START, useful output");
    if(variant>=2)ASSERT_TRUE(hard_seen,"hard fault exercised");
    printf("PASS speed recovery side=%u variant=%u resumed=%u\n",affected,variant,resumed);return true;
}
/* Recorded control intervals and first two source times; the post-fault source
 * timestamp is not exported, so that third sample uses fresh synthetic feedback. */
static bool exact_recorded_boundary(void) {
    ASSERT_TRUE(mode_begin(EXO_ASSIST_EXEC_ACTIVE,15000,100,100),"exact init");
    exo_gait_estimator_t e;ASSERT_TRUE(exo_gait_estimator_init(&e,&k_gait_config),"exact gait");
    const int64_t times[]={313319020,313339000,313348991};
    const int64_t sources[]={313314509,313334387,313348991};
    const float q[]={43.95866012573242f,23.3420352935791f,12.308438301086426f};
    const float v[]={-785.2516479492188f,-1099.767822265625f,-877.8832397460938f};
    for(unsigned n=0;n<3;n++) {
        exo_sensor_snapshot_t s={.captured_us=times[n],.sequence=n+1,.reset_epoch=1,
            .valid_sensor_mask=EXO_SENSOR_LEFT_HIP_KINEMATICS|EXO_SENSOR_RIGHT_HIP_KINEMATICS};
        s.left=make_joint(10,0,times[n],n+1);s.right=make_joint(q[n],v[n],sources[n],n+1);s.right.age_us=times[n]-sources[n];
        exo_gait_estimate_t g;ASSERT_TRUE(exo_gait_estimator_update(&e,&s,&g),"exact estimate");
        mock_clock=times[n];exo_adaptive_runtime_update_with_gait(&s,&g,current_assist.activation_epoch,3,false);
        exo_adaptive_runtime_finish(0,0,true,true,0);
        exo_adaptive_log_t log;ASSERT_TRUE(exo_adaptive_runtime_snapshot(&log),"exact snapshot");
        ASSERT_TRUE(log.input.velocity_deg_s[1]==v[n],"exact snapshot is the current tick");
        ASSERT_TRUE(log.output.leg[1].limited_nm==0&&!log.output.leg[1].rearm_required,"exact -1099.77 must cut output without permanent latch");
    }
    puts("PASS recorded fault inputs/timing, immediate zero and no sticky rearm");return true;
}
int main(void){
    if(!exact_recorded_boundary()||!run(0,0))return 1;
    for(unsigned side=0;side<2;side++)for(unsigned variant=1;variant<=5;variant++)if(!run(side,variant))return 1;
    return 0;
}
