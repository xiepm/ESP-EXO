#define EXO_ADAPTIVE_MODE_MAIN historical_shadow_mode_main
#include "adaptive_mode_replay.c"
#include "exo_observation_runtime.h"
static exo_joint_command_pair_t commands[1800];
static bool run(bool shadow) {
    ASSERT_TRUE(mode_begin(EXO_ASSIST_EXEC_ACTIVE,15000,100,100),"START");
    ASSERT_TRUE(exo_observation_runtime_init(),"observation init");
    exo_gait_estimator_t e;ASSERT_TRUE(exo_gait_estimator_init(&e,&k_gait_config),"gait init");
    unsigned nonzero=0,observations=0;
    exo_phase_input_cursor_t cursor={0};exo_phase_input_policy_t policy;
    exo_phase_input_default_policy(&policy);
    static exo_phase_estimator_input_t estimator_input;
    for(unsigned n=0;n<1800;n++) {
        int64_t now=10000+(int64_t)n*10000;float a=2*PI_F*n*.01f;
        exo_sensor_snapshot_t s={.captured_us=now,.sequence=n+1,.reset_epoch=1,
            .valid_sensor_mask=EXO_SENSOR_LEFT_HIP_KINEMATICS|EXO_SENSOR_RIGHT_HIP_KINEMATICS};
        s.left=make_joint(10+20*cosf(a),-40*PI_F*sinf(a),now,n+1);
        s.right=make_joint(10+20*cosf(a+PI_F),-40*PI_F*sinf(a+PI_F),now,n+1);
        if(n>=1200&&n<1210)s.left.joint_valid=false;
        if(n>=1500&&n<1520)s.right.joint_sample.velocity_deg_s=601;
        exo_gait_estimate_t g;ASSERT_TRUE(exo_gait_estimator_update(&e,&s,&g),"gait");
        mock_clock=now;
        if(shadow) {
            exo_sensor_snapshot_t before=s;
            exo_observation_runtime_update(&s);
            ASSERT_TRUE(memcmp(&before,&s,sizeof(s))==0,"read-only snapshot");
            exo_observation_runtime_snapshot_t o;
            ASSERT_TRUE(exo_observation_runtime_snapshot(&o),"published observation");
            observations+=o.observation.side[0].phase_geometry.valid;
            ASSERT_TRUE(exo_observation_runtime_prepare_input(&cursor,&policy,now,&estimator_input),"layer 2 inbox adapter");
            ASSERT_TRUE(estimator_input.observation.source_snapshot_sequence==s.sequence,"same snapshot inbox");
        }
        exo_adaptive_runtime_update_with_gait(&s,&g,current_assist.activation_epoch,3,false);
        ASSERT_TRUE(exo_assist_process_tick(&s,&g,&last_policy)==ESP_OK,"policy");
        ASSERT_TRUE(exo_controller_process_tick(now,&last_policy,s.sequence,g.sequence,&last_tick)==ESP_OK,"controller");
        const exo_joint_command_pair_t command=last_tick.final_command;
        if(!shadow)commands[n]=command;
        else {
            const exo_joint_command_t *a[2]={&command.left,&command.right};
            const exo_joint_command_t *b[2]={&commands[n].left,&commands[n].right};
            for(unsigned i=0;i<2;i++)ASSERT_TRUE(a[i]->position_deg==b[i]->position_deg&&
                a[i]->velocity_deg_s==b[i]->velocity_deg_s&&a[i]->torque_ff_nm==b[i]->torque_ff_nm&&
                a[i]->kp==b[i]->kp&&a[i]->kd==b[i]->kd,"SHADOW must preserve every command field");
        }
        nonzero+=fabsf(command.left.torque_ff_nm)>.01f;
        nonzero+=fabsf(command.right.torque_ff_nm)>.01f;
    }
    ASSERT_TRUE(nonzero>700,"nontrivial active output");
    if(shadow)ASSERT_TRUE(observations>1000,"geometry actually ran");
    printf("PASS shadow=%u nonzero=%u geometry_observations=%u\n",shadow,nonzero,observations);
    return true;
}
int main(void){return run(false)&&run(true)?0:1;}
