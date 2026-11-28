/* Exercise final commands through the product chain, not just the estimator. */
#define EXO_ADAPTIVE_MODE_MAIN unused_noise_main
#include "adaptive_mode_replay.c"
static float reference[1800][2];
static bool run(unsigned variant) {
    ASSERT_TRUE(mode_begin(EXO_ASSIST_EXEC_ACTIVE,15000,100,100),"START");
    exo_gait_estimator_t estimator;
    ASSERT_TRUE(exo_gait_estimator_init(&estimator,&k_gait_config),"gait");
    unsigned nonzero[2]={0};
    for(unsigned n=0;n<1800;n++) {
        int64_t now=10000+(int64_t)n*10000;
        float a=n*.01f*2*PI_F;
        float q=10+20*cosf(a),v=-40*PI_F*sinf(a);
        exo_sensor_snapshot_t sensor={.captured_us=now,.sequence=n+1,.reset_epoch=1,
            .valid_sensor_mask=EXO_SENSOR_LEFT_HIP_KINEMATICS|EXO_SENSOR_RIGHT_HIP_KINEMATICS};
        sensor.left=sensor.right=make_joint(q,v,now,n+1);
        /* Model the reported low-speed sign jitter independently of motion.
         * The other side is an exact control. No high-speed safety bypass. */
        if(variant) {
            float noisy=(n%3==0)?-7.45f:(n%3==1)?6.30f:0;
            if(variant==1)sensor.left.joint_sample.velocity_deg_s=noisy;
            else if(variant==2)sensor.right.joint_sample.velocity_deg_s=noisy;
            else sensor.left.joint_sample.position_deg+=(n%2?.06f:-.06f);
        }
        exo_gait_estimate_t gait;
        ASSERT_TRUE(exo_gait_estimator_update(&estimator,&sensor,&gait),"gait tick");
        mock_clock=now;
        exo_adaptive_runtime_update_with_gait(&sensor,&gait,current_assist.activation_epoch,3,false);
        ASSERT_TRUE(exo_assist_process_tick(&sensor,&gait,&last_policy)==ESP_OK,"policy");
        ASSERT_TRUE(exo_controller_process_tick(now,&last_policy,sensor.sequence,gait.sequence,&last_tick)==ESP_OK,"commands");
        exo_adaptive_runtime_finish(s_last_sent.left.torque_ff_nm,s_last_sent.right.torque_ff_nm,true,true,100);
        for(unsigned side=0;side<2;side++) {
            float tau=side?s_last_sent.right.torque_ff_nm:s_last_sent.left.torque_ff_nm;
            if(!variant)reference[n][side]=tau;
            else if(variant<3||side==1)ASSERT_TRUE(fabsf(tau-reference[n][side])<.00001f,"raw low-speed jitter cannot change final torque");
            ASSERT_TRUE(isfinite(tau)&&fabsf(tau)<=15.0001f,"finite bounded torque");
            ASSERT_TRUE(tau*v>=-.001f,"no opposing true sinusoidal motion, even with noisy raw speed");
            nonzero[side]+=fabsf(tau)>.01f;
        }
    }
    ASSERT_TRUE(nonzero[0]>800&&nonzero[1]>800,"meaningful assistance both sides");
    printf("PASS variant %u: raw speed jitter / position jitter checks; nonzero %u/%u\n",
        variant,nonzero[0],nonzero[1]);
    return true;
}
int main(void) {return run(0)&&run(1)&&run(2)&&run(3)?0:1;}
