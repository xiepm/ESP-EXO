/* Direct-reference testing policy through the actual product command chain. */
#define EXO_ADAPTIVE_MODE_MAIN direct_unused_mode_main
#include "adaptive_mode_replay.c"
#include "exo_phase_control.h"
#include "exo_phase_trace.h"

static bool run_chain(void) {
    ASSERT_TRUE(CONFIG_EXO_PHASE_DIRECT_REFERENCE,"direct policy selected");
    ASSERT_TRUE(mode_begin(EXO_ASSIST_EXEC_ACTIVE,500,100,100),"START");
    exo_phase_control_t control;exo_phase_control_init(&control);
    unsigned nonzero[2]={0},restored[2]={0},compared=0;
    for(unsigned n=0;n<2400;n++) {
        int64_t now=1000000+(int64_t)n*10000;mock_clock=now;
        if(n==1400) {
            ASSERT_TRUE(exo_assist_disarm()==ESP_OK&&exo_controller_disarm()==ESP_OK,"STOP after hard fault");
            ASSERT_TRUE(exo_assist_arm()==ESP_OK&&exo_assist_get_snapshot(&current_assist),"new START clears old latch");
            exo_controller_assist_contract_t c={.execution_state=EXO_ASSIST_EXEC_ACTIVE,
                .activation_epoch=current_assist.activation_epoch,.strategy_id=5,.maximum_assist_torque_mnm=500};
            exo_controller_centers_t centers={0};
            ASSERT_TRUE(exo_controller_arm(&centers,now,&c)==ESP_OK,"controller restart");
        }
        exo_sensor_snapshot_t s={.captured_us=now,.sequence=n+1,.reset_epoch=1,
            .valid_sensor_mask=EXO_SENSOR_LEFT_HIP_KINEMATICS|EXO_SENSOR_RIGHT_HIP_KINEMATICS};
        exo_phase_estimator_output_t e;exo_phase_estimator_output_clear(&e);
        e.coordinate_epoch=1;e.source_snapshot_sequence=n+1;
        for(unsigned i=0;i<2;i++) {
            float phase=fmodf(n*.01f+i*.5f,1),a=2*PI_F*phase;
            *(i?&s.right:&s.left)=make_joint(10+20*cosf(a),-40*PI_F*sinf(a),now,n+1);
            e.side[i]=(exo_phase_estimate_side_t){.phase_01=phase,.frequency_hz=1,
                .phase_timestamp_us=now,.anchor_us=500000,.excursion_deg=40,
                .state=EXO_PHASE_ESTIMATOR_ACQUIRING,.valid=false,.quality_01=0,
                .update_flags=EXO_PHASE_UPDATE_CYCLE_WAIT|EXO_PHASE_UPDATE_ANCHOR_SETTLE};
        }
        if(n==1000)s.left.joint_valid=s.right.joint_valid=false;
        exo_phase_control_output_t out;exo_gait_estimate_t gait;
        uint32_t permit=(n>=800&&n<820)?0:current_assist.activation_epoch;
        exo_phase_control_update(&control,&s,&e,permit,false,&out);
        exo_phase_control_gait(&out,&gait);
        for(unsigned i=0;i<2;i++) {
            ASSERT_TRUE(out.side[i].phase_gate_bypassed,"explicit bypass status");
            ASSERT_TRUE(out.side[i].estimate.phase_01==e.side[i].phase_01,"exact same internal/final phase");
            ASSERT_TRUE(out.side[i].estimate.valid==(n!=1000),"readiness cannot blank finite phase");
            ASSERT_TRUE(out.side[i].assist_allowed==(permit!=0&&n!=1000),"START/input retained; phase gates bypassed");
        }
        exo_adaptive_runtime_update_with_gait(&s,&gait,permit,3,false);
        ASSERT_TRUE(exo_assist_process_tick(&s,&gait,&last_policy)==ESP_OK,"policy");
        ASSERT_TRUE(exo_controller_process_tick(now,&last_policy,s.sequence,gait.sequence,&last_tick)==ESP_OK,"final motor commands");
        exo_adaptive_runtime_finish(last_tick.final_command.left.torque_ff_nm,last_tick.final_command.right.torque_ff_nm,
            last_tick.actuator_b_send_succeeded,last_tick.actuator_a_send_succeeded,100);
        exo_adaptive_log_t log;ASSERT_TRUE(exo_adaptive_runtime_snapshot(&log),"snapshot");
        for(unsigned i=0;i<2;i++) {
            float torque=i?s_last_sent.right.torque_ff_nm:s_last_sent.left.torque_ff_nm;
            ASSERT_TRUE(fabsf(torque)<=.50001f,"configured cap retained");
            if(n>=800&&n<820)ASSERT_TRUE(torque==0,"unarmed zero");
            if(n>=1000&&n<1400) {
                if(torque!=0||!log.output.leg[i].rearm_required)fprintf(stderr,"n=%u i=%u torque=%g rearm=%u faults=%u\n",n,i,torque,log.output.leg[i].rearm_required,log.output.leg[i].faults);
                ASSERT_TRUE(torque==0&&log.output.leg[i].rearm_required,"real input fault stays latched");
            }
            if(n>200&&n<800)nonzero[i]+=fabsf(torque)>.001f;
            if(n>1500)restored[i]+=fabsf(torque)>.001f;
            if(fabsf(log.output.leg[i].raw_profile_nm)>.001f) {
                ASSERT_TRUE(log.output.leg[i].phase_gain==1&&log.output.leg[i].startup_nm==log.output.leg[i].quality_nm,"zero quality never scales assistance");
                ASSERT_TRUE(log.output.leg[i].corrected_phase==e.side[i].phase_01,"actual profile uses internal phase");compared++;
            }
        }
    }
    ASSERT_TRUE(nonzero[0]>200&&nonzero[1]>200&&restored[0]>300&&restored[1]>300&&compared>1000,"nonzero final bilateral assistance and restart");
    printf("PASS direct reference: final nonzero ticks=%u/%u; after STOP/START=%u/%u; profile checks=%u\n",nonzero[0],nonzero[1],restored[0],restored[1],compared);
    return true;
}
static bool invalid_contracts(void) {
    for(unsigned fault=0;fault<9;fault++) {
        exo_phase_control_t s;exo_phase_control_init(&s);
        exo_sensor_snapshot_t in={.captured_us=1000000,.sequence=1,.reset_epoch=1,
            .valid_sensor_mask=EXO_SENSOR_LEFT_HIP_KINEMATICS|EXO_SENSOR_RIGHT_HIP_KINEMATICS};
        in.left=in.right=make_joint(10,0,1000000,1);
        exo_phase_estimator_output_t e;exo_phase_estimator_output_clear(&e);
        e.coordinate_epoch=1;e.source_snapshot_sequence=1;
        for(unsigned i=0;i<2;i++)e.side[i]=(exo_phase_estimate_side_t){.phase_01=.3f,.frequency_hz=1,.phase_timestamp_us=1000000};
        if(fault==0)e.side[0].phase_01=NAN;
        if(fault==1)e.side[0].frequency_hz=0;
        if(fault==2)e.source_snapshot_sequence=2;
        if(fault==3)e.coordinate_epoch=2;
        if(fault==4)in.left.source_timestamp_us=900000;
        if(fault==5)in.left.motor_fault=true;
        if(fault==6)e.side[0].phase_timestamp_us--;
        if(fault==7)in.left.source_timestamp_us++;
        exo_phase_control_output_t out;
        exo_phase_control_update(&s,&in,&e,1,fault==8,&out);
        ASSERT_TRUE(!out.side[0].assist_allowed,"malformed/stale/motor/emergency rejected");
    }
    puts("PASS direct-reference invalid contracts and emergency");return true;
}
int main(void){return run_chain()&&invalid_contracts()?0:1;}
