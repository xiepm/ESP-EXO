/* Exact first-fault timing from 66c22e24 through real runtime and commands. */
#define EXO_ADAPTIVE_MODE_MAIN unused_timing_mode_main
#include "adaptive_mode_replay.c"
static bool timing_case(unsigned fault) {
    ASSERT_TRUE(mode_begin(EXO_ASSIST_EXEC_ACTIVE,500,100,100),"START");
    unsigned before=0,after=0;int64_t now=191602409;
    for(unsigned n=0;n<1200;n++) {
        if(n)now+=(n==600?(fault==1?50001:30052):
            fault==2&&n>600&&n<620?30052:10000);
        float phase=fmodf(n*.01f,1),a=2*PI_F*phase;
        exo_sensor_snapshot_t s={.captured_us=now,.sequence=n+1,.reset_epoch=5,
            .valid_sensor_mask=EXO_SENSOR_LEFT_HIP_KINEMATICS|EXO_SENSOR_RIGHT_HIP_KINEMATICS};
        s.left=make_joint(10+20*cosf(a),-40*PI_F*sinf(a),now,n+1);
        s.right=make_joint(10+20*cosf(a+PI_F),-40*PI_F*sinf(a+PI_F),now,n+1);
        if(n==599) {
            s.left=make_joint(-.04393196f,3.346684f,197589583,n+1);
            s.right=make_joint(34.30973f,-55.12498f,197589560,n+1);
            s.left.age_us=(uint32_t)(now-s.left.source_timestamp_us);
            s.right.age_us=(uint32_t)(now-s.right.source_timestamp_us);
        }
        if(n==600&&fault!=1) {
            s.left=make_joint(-.08791924f,-5.270283f,197614317,n+1);
            s.right=make_joint(32.55143f,-65.81898f,197615330,n+1);
            s.left.age_us=8144;s.right.age_us=7131;
            ASSERT_TRUE(now==197622461,"exact recorded fault time");
        }
        if(n==600&&fault==3)s.left.joint_valid=false;
        exo_gait_estimate_t g={.estimator_id=EXO_GAIT_ESTIMATOR_EVENT_GEOMETRY,
            .phase_origin=EXO_GAIT_PHASE_ORIGIN_HIP_FLEXION_PEAK,.source_snapshot_sequence=n+1,
            .sequence=n+1,.source_reset_epoch=5,.timestamp_us=now,.valid=true,
            .valid_flags=EXO_GAIT_VALID_LEFT_PHASE|EXO_GAIT_VALID_RIGHT_PHASE,
            .left_phase_01=phase,.right_phase_01=fmodf(phase+.5f,1)};
        for(unsigned i=0;i<2;i++)g.side[i]=(exo_gait_side_diagnostic_t){
            .data_valid=true,.phase_valid=true,.phase_permission_provided=true,
            .phase_assist_allowed=true,.phase_gate_bypassed=true,
            .motion=EXO_GAIT_MOTION_TRACKING,.period_s=1,.excursion_deg=40,
            .origin_timestamp_us=now-100000,.accepted_period_count=2};
        mock_clock=now;
        exo_adaptive_runtime_update_with_gait(&s,&g,current_assist.activation_epoch,3,false);
        ASSERT_TRUE(exo_assist_process_tick(&s,&g,&last_policy)==ESP_OK,"policy");
        ASSERT_TRUE(exo_controller_process_tick(now,&last_policy,s.sequence,g.sequence,&last_tick)==ESP_OK,"commands");
        exo_adaptive_runtime_finish(s_last_sent.left.torque_ff_nm,s_last_sent.right.torque_ff_nm,true,true,100);
        exo_adaptive_log_t log;ASSERT_TRUE(exo_adaptive_runtime_snapshot(&log),"log");
        if(n>200&&n<500)before+=!zero_pair();
        if(n>=600&&n<611)ASSERT_TRUE(zero_pair(),"delayed tick and 100ms stable-clock recovery stay zero");
        if(fault==0) {
            ASSERT_TRUE(!log.output.leg[0].rearm_required&&!log.output.leg[1].rearm_required,"30.052ms with fresh feedback is recoverable, not permanent REARM");
            if(n>800)after+=!zero_pair();
        } else if(n>650) {
            unsigned side=fault==3?0:1;
            ASSERT_TRUE(log.output.leg[side].rearm_required&&log.output.leg[side].limited_nm==0,"large/repeated delay and true input faults still latch");
        }
        ASSERT_TRUE(fabsf(s_last_sent.left.torque_ff_nm)<=.50001f&&fabsf(s_last_sent.right.torque_ff_nm)<=.50001f,"torque cap");
    }
    ASSERT_TRUE(before>100,"nonzero before fault");
    if(!fault)ASSERT_TRUE(after>100,"same START recovers nonzero final commands");
    printf("PASS timing scenario %u: nonzero before=%u after=%u\n",fault,before,after);return true;
}
int main(void){for(unsigned i=0;i<4;i++)if(!timing_case(i))return 1;return 0;}
