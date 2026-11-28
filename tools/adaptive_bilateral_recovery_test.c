/* Full product path: measured gait -> runtime -> policy -> final paired commands.
 * Synthetic equal-amplitude legs; checks recovery, not human symmetry claims. */
#define EXO_ADAPTIVE_MODE_MAIN unused_bilateral_mode_main
#include "adaptive_mode_replay.c"
static float swapped_ratio[2];

static float angle(float t,unsigned side,unsigned affected) {
    float local=t-.5f*side;
    float q=10+20*cosf(2*PI_F*local);
    if(side==affected) {
        if(local>=6 && local<=6.1f)q=30-450*(local-6);
        else if(local>6.1f && local<6.2f)
            q=-15+(25+20*cosf(2*PI_F*6.2f))*(local-6.1f)/.1f;
    }
    return q;
}
static bool run(unsigned affected,bool asynchronous) {
    ASSERT_TRUE(mode_begin(EXO_ASSIST_EXEC_ACTIVE,15000,100,100),"bilateral START");
    exo_adaptive_config_t cfg;
    ASSERT_TRUE(exo_adaptive_runtime_config(&cfg,NULL)&&
        cfg.leg[0].maximum_velocity_deg_s==600&&cfg.leg[1].maximum_velocity_deg_s==600,"product speed readback");
    exo_gait_estimator_t estimator;
    ASSERT_TRUE(exo_gait_estimator_init(&estimator,&k_gait_config),"gait init");
    unsigned valid[2]={0},nonzero[2]={0},signs[2][10]={{0}};
    float integral[2]={0}; unsigned total=0;
    const uint32_t epoch=current_assist.activation_epoch;
    for(unsigned n=0;n<2000;n++) {
        const int64_t now=10000+(int64_t)n*10000;
        exo_sensor_snapshot_t s={.captured_us=now,.sequence=n+1,.reset_epoch=1,
            .valid_sensor_mask=EXO_SENSOR_LEFT_HIP_KINEMATICS|EXO_SENSOR_RIGHT_HIP_KINEMATICS};
        for(unsigned i=0;i<2;i++) {
            unsigned sample=asynchronous&&i==affected?n-n%2:n;
            float t=sample*.01f;
            float q=angle(t,i,affected),v=(angle(t+.0001f,i,affected)-angle(t-.0001f,i,affected))/.0002f;
            exo_sensor_joint_snapshot_t *j=i?&s.right:&s.left;
            *j=make_joint(q,v,10000+(uint64_t)sample*10000,sample+1);
            j->age_us=(n-sample)*10000;
        }
        exo_gait_estimate_t g;
        ASSERT_TRUE(exo_gait_estimator_update(&estimator,&s,&g),"gait tick");
        mock_clock=now;
        exo_adaptive_runtime_update_with_gait(&s,&g,epoch,3,false);
        ASSERT_TRUE(exo_assist_process_tick(&s,&g,&last_policy)==ESP_OK,"policy");
        ASSERT_TRUE(exo_controller_process_tick(now,&last_policy,s.sequence,g.sequence,&last_tick)==ESP_OK,"commands");
        exo_adaptive_runtime_finish(s_last_sent.left.torque_ff_nm,s_last_sent.right.torque_ff_nm,true,true,100);
        exo_adaptive_log_t log;ASSERT_TRUE(exo_adaptive_runtime_snapshot(&log),"read runtime");
        ASSERT_TRUE(log.input.permit_epoch==epoch,"same START");
        for(unsigned i=0;i<2;i++) {
            ASSERT_TRUE(!log.output.leg[i].rearm_required,"no spurious latch");
            if(n>=1000) {
                float tau=i?s_last_sent.right.torque_ff_nm:s_last_sent.left.torque_ff_nm;
                valid[i]+=(g.valid_flags&(i?EXO_GAIT_VALID_RIGHT_PHASE:EXO_GAIT_VALID_LEFT_PHASE))!=0;
                nonzero[i]+=fabsf(tau)>.01f;integral[i]+=fabsf(tau);
                if(tau>.01f)signs[i][n/100-10]|=1;
                if(tau<-.01f)signs[i][n/100-10]|=2;
            }
        }
        total+=n>=1000;
    }
    float ratio=integral[0]/integral[1];
    printf("affected=%u async=%u phase=%u/%u of %u nonzero=%u/%u abs-command-ratio=%.5f\n",
        affected,asynchronous,valid[0],valid[1],total,nonzero[0],nonzero[1],ratio);
    for(unsigned i=0;i<2;i++) {
        ASSERT_TRUE(valid[i]==total&&nonzero[i]>500,"both phases and commands recover");
        for(unsigned j=0;j<10;j++)ASSERT_TRUE(signs[i][j]==3,"each leg assisted in both directions every cycle");
    }
    if(!asynchronous)
        ASSERT_TRUE(ratio>.98f&&ratio<1.02f,"matched feedback cadence has matched command magnitude");
    else {
        /* 50 Hz and 100 Hz feedback need not produce equal edge timing.
         * Swap the slower source to distinguish sampling effects from a
         * LEFT/RIGHT implementation bias; both must retain cycle coverage. */
        swapped_ratio[affected]=ratio;
        if(affected==1)ASSERT_TRUE(fabsf(swapped_ratio[0]*swapped_ratio[1]-1)<.01f,
            "slower-source effect follows source cadence, not left/right identity");
    }
    return true;
}
int main(void){return run(0,false)&&run(1,false)&&run(0,true)&&run(1,true)?0:1;}
