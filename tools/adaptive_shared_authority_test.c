/* Product regression: scores cannot change torque; one shared phase authority. */
#define EXO_ADAPTIVE_MODE_MAIN unused_authority_main
#include "adaptive_mode_replay.c"
static float reference_torque[2000][2];
static bool score_run(unsigned variant) {
    ASSERT_TRUE(mode_begin(EXO_ASSIST_EXEC_ACTIVE,15000,100,100),"START");
    exo_gait_estimator_t e;ASSERT_TRUE(exo_gait_estimator_init(&e,&k_gait_config),"gait init");
    unsigned nonzero[2]={0};
    for(unsigned n=0;n<2000;n++) {
        int64_t now=10000+(int64_t)n*10000;float a=n*.01f*2*PI_F;
        exo_sensor_snapshot_t s={.captured_us=now,.sequence=n+1,.reset_epoch=1,
            .valid_sensor_mask=EXO_SENSOR_LEFT_HIP_KINEMATICS|EXO_SENSOR_RIGHT_HIP_KINEMATICS};
        s.left=make_joint(10+20*cosf(a),-40*PI_F*sinf(a),now,n+1);
        s.right=make_joint(10+20*cosf(a+PI_F),-40*PI_F*sinf(a+PI_F),now,n+1);
        exo_gait_estimate_t g;ASSERT_TRUE(exo_gait_estimator_update(&e,&s,&g),"estimate");
        if(variant) {
            const float values[]={0,.01f,.25f,1,NAN,-1,2};
            g.left_confidence_01=values[(n/17)%7];
            g.right_confidence_01=values[(n/23+3)%7];
            g.confidence_01=0;
            if(variant==2)g.valid_flags&=~(EXO_GAIT_VALID_LEFT_CONFIDENCE|EXO_GAIT_VALID_RIGHT_CONFIDENCE|EXO_GAIT_VALID_CONFIDENCE);
        }
        mock_clock=now;
        exo_adaptive_runtime_update_with_gait(&s,&g,current_assist.activation_epoch,3,false);
        ASSERT_TRUE(exo_assist_process_tick(&s,&g,&last_policy)==ESP_OK,"policy");
        ASSERT_TRUE(exo_controller_process_tick(now,&last_policy,s.sequence,g.sequence,&last_tick)==ESP_OK,"commands");
        exo_adaptive_runtime_finish(s_last_sent.left.torque_ff_nm,s_last_sent.right.torque_ff_nm,true,true,100);
        for(unsigned i=0;i<2;i++) {
            float tau=i?s_last_sent.right.torque_ff_nm:s_last_sent.left.torque_ff_nm;
            if(!variant)reference_torque[n][i]=tau;
            else ASSERT_TRUE(tau==reference_torque[n][i],"confidence values and validity must not affect final commands");
            nonzero[i]+=fabsf(tau)>.01f;
        }
    }
    ASSERT_TRUE(nonzero[0]>800&&nonzero[1]>800,"both legs meaningfully assisted");
    printf("PASS score variant %u: final-command equality, nonzero %u/%u\n",variant,nonzero[0],nonzero[1]);
    return true;
}
static bool authority(void) {
    exo_adaptive_engine_t e;exo_adaptive_config_t c=exo_adaptive_standard_walking_preset_for_peak(15);
    ASSERT_TRUE(exo_adaptive_engine_init(&e,&c),"engine");e.walking_mode=true;
    exo_gait_estimator_t estimator;ASSERT_TRUE(exo_gait_estimator_init(&estimator,&k_gait_config),"gait");
    unsigned exposed=0;
    for(unsigned n=0;n<1600;n++) {
        int64_t now=10000+(int64_t)n*10000;float a=n*.01f*2*PI_F;
        exo_sensor_snapshot_t s={.captured_us=now,.sequence=n+1,.reset_epoch=1,
            .valid_sensor_mask=EXO_SENSOR_LEFT_HIP_KINEMATICS|EXO_SENSOR_RIGHT_HIP_KINEMATICS};
        s.left=s.right=make_joint(10+20*cosf(a),-40*PI_F*sinf(a),now,n+1);
        exo_gait_estimate_t g;ASSERT_TRUE(exo_gait_estimator_update(&estimator,&s,&g),"gait tick");
        exo_adaptive_input_t in={.timestamp_us=now,.sequence=n+1,.coordinate_epoch=1,.permit_epoch=1,
            .valid={true,true},.position_deg={s.left.joint_sample.position_deg,s.right.joint_sample.position_deg},
            .velocity_deg_s={s.left.joint_sample.velocity_deg_s,s.right.joint_sample.velocity_deg_s},
            .gait_reference_provided=true,.gait_diagnostic_provided=true,
            .gait_phase_valid={(g.valid_flags&EXO_GAIT_VALID_LEFT_PHASE)!=0,(g.valid_flags&EXO_GAIT_VALID_RIGHT_PHASE)!=0},
            .gait_phase={g.left_phase_01,g.right_phase_01},.gait_confidence={0,1},
            .gait_diagnostic={g.side[0],g.side[1]}};
        if(n>=600) {
            /* Match recorded duplicate veto: intervals=0, age expired;
             * measured shared reference remains valid and moving. */
            e.event[0].intervals=0;e.event[0].last_event_us=1;e.event[0].locked=false;
        }
        exo_adaptive_output_t out;ASSERT_TRUE(exo_adaptive_engine_update(&e,&in,&out),"engine tick");
        if(n>=600) {
            ASSERT_TRUE(out.leg[0].locked&&out.leg[1].locked,"legacy event history must not veto shared phase");
            ASSERT_TRUE(out.leg[0].lambda==out.leg[1].lambda,"legacy readiness must not reset one startup ramp");
            ASSERT_TRUE(out.leg[0].limited_nm==out.leg[1].limited_nm,"identical motion gives identical assistance despite unequal scores and legacy history");
            exposed+=fabsf(out.leg[0].limited_nm)>.01f;
        }
        if(n==1599) {
            exo_adaptive_engine_t baseline=e;
            for(unsigned k=0;k<10;k++) {
                e=baseline;exo_adaptive_input_t bad=in;bad.timestamp_us+=10000;bad.sequence++;
                switch(k) {
                case 0:bad.gait_phase_valid[0]=false;break;
                case 1:bad.gait_diagnostic[0].data_valid=false;break;
                case 2:bad.gait_diagnostic[0].motion=EXO_GAIT_MOTION_STILL;break;
                case 3:bad.permit_epoch=0;break;
                case 4:bad.emergency=true;break;
                case 5:bad.valid[0]=false;break;
                case 6:bad.velocity_deg_s[0]=601;break;
                case 7:bad.position_deg[0]=-41;break;
                case 8:bad.permit_epoch=2;break; /* No origin after the new START yet. */
                default:bad.source_timestamp_us[0]=bad.timestamp_us+1;break;
                }
                ASSERT_TRUE(exo_adaptive_engine_update(&e,&bad,&out),"guard tick");
                ASSERT_TRUE(out.leg[0].limited_nm==0&&out.leg[0].faults,"preserved guards fail closed");
            }
        }
    }
    ASSERT_TRUE(exposed>500,"nontrivial equal bilateral output");
    puts("PASS single phase authority, startup symmetry, zero confidence and preserved guards");return true;
}
int main(int argc,char **argv){
    if(argc==2&&strcmp(argv[1],"authority")==0)return authority()?0:1;
    return score_run(0)&&score_run(1)&&score_run(2)&&authority()?0:1;
}
