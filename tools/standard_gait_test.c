/* Product chain with shared gait reference; no hardware access. */
#define EXO_ADAPTIVE_MODE_MAIN historical_mode_main
#include "adaptive_mode_replay.c"

static bool standard_chain(void) {
    ASSERT_TRUE(mode_begin(EXO_ASSIST_EXEC_ACTIVE,500,100,100),"standard product START");
    exo_adaptive_config_t c;
    ASSERT_TRUE(exo_adaptive_runtime_config(&c,NULL),"preset readback");
    ASSERT_TRUE(c.leg[0].ext_peak_phase==.1f && c.leg[0].flex_peak_phase==.6f,"IC-coordinate timing");
    float flex,ext,desired;
    ASSERT_TRUE(exo_adaptive_profile(&c.leg[0],.1f,1,1,&flex,&ext,&desired) && desired<0,"early stance extension");
    ASSERT_TRUE(exo_adaptive_profile(&c.leg[0],.6f,1,1,&flex,&ext,&desired) && desired>0,"pre/initial swing flexion");
    exo_gait_estimator_t estimator;
    ASSERT_TRUE(exo_gait_estimator_init(&estimator,&k_gait_config),"shared observer init");
    unsigned nonzero=0,matched=0,expired=0;
    for(unsigned n=0;n<2200;n++) {
        int64_t us=10000+(int64_t)n*10000;float a=2*PI_F*.8f*n*.01f;
        exo_sensor_snapshot_t sensor={.captured_us=us,.sequence=n+1,.reset_epoch=1,
            .valid_sensor_mask=EXO_SENSOR_LEFT_HIP_KINEMATICS|EXO_SENSOR_RIGHT_HIP_KINEMATICS};
        sensor.left=make_joint(10+20*cosf(a),-40*PI_F*.8f*sinf(a),(uint64_t)us,n+1);
        sensor.right=make_joint(10+20*cosf(a+PI_F),-40*PI_F*.8f*sinf(a+PI_F),(uint64_t)us,n+1);
        exo_gait_estimate_t gait;
        ASSERT_TRUE(exo_gait_estimator_update(&estimator,&sensor,&gait),"observer tick");
        ASSERT_TRUE(gait.phase_origin==EXO_GAIT_PHASE_ORIGIN_INITIAL_CONTACT_ESTIMATE &&
            (gait.quality_flags&EXO_GAIT_QUALITY_CONTACT_INFERRED),"inferred contact identity");
        /* Independent failures: expired, wrong sequence, wrong coordinate,
         * wrong timestamp, legacy origin, NaN phase; zero quality is observational only. */
        if(n>=2000) {
            switch((n-2000)/25) {
            case 0:gait.valid_flags=0;break;
            case 1:gait.source_snapshot_sequence--;break;
            case 2:gait.source_reset_epoch++;break;
            case 3:gait.timestamp_us--;break;
            case 4:gait.phase_origin=EXO_GAIT_PHASE_ORIGIN_HIP_FLEXION_PEAK;break;
            case 5:gait.left_phase_01=gait.right_phase_01=NAN;break;
            default:gait.left_confidence_01=gait.right_confidence_01=0;break;
            }
        }
        mock_clock=us;
        exo_adaptive_runtime_update_with_gait(&sensor,&gait,current_assist.activation_epoch,3,false);
        ASSERT_TRUE(exo_assist_process_tick(&sensor,&gait,&last_policy)==ESP_OK,"shared policy");
        ASSERT_TRUE(exo_controller_process_tick(us,&last_policy,sensor.sequence,gait.sequence,&last_tick)==ESP_OK,"shared final commands");
        exo_adaptive_runtime_finish(s_last_sent.left.torque_ff_nm,s_last_sent.right.torque_ff_nm,true,true,100);
        exo_adaptive_log_t log;
        ASSERT_TRUE(exo_adaptive_runtime_snapshot(&log),"runtime snapshot");
        for(unsigned i=0;i<2;i++) {
            const exo_adaptive_leg_output_t *o=&log.output.leg[i];
            ASSERT_TRUE(isfinite(o->limited_nm)&&fabsf(o->limited_nm)<=.50001f,"bounded finite output");
            if(n>=2000) {
                if(n<2150)ASSERT_TRUE(o->limited_nm==0 && !o->locked,"invalid shared reference fails closed");
                else ASSERT_TRUE(o->phase_gain==1 && o->confidence==0 && o->locked,"zero quality keeps assistance eligible");
            }
            else if((gait.valid_flags&(i?EXO_GAIT_VALID_RIGHT_PHASE:EXO_GAIT_VALID_LEFT_PHASE)) &&
                    (i?gait.right_confidence_01:gait.left_confidence_01)>0) {
                ASSERT_TRUE(o->corrected_phase==(i?gait.right_phase_01:gait.left_phase_01),"control equals displayed phase");
                if(o->locked)ASSERT_TRUE(o->confidence==(i?gait.right_confidence_01:gait.left_confidence_01),"same quality score");
                matched++;
            } else {ASSERT_TRUE(o->limited_nm==0,"invalid phase cannot drive torque");expired++;}
            nonzero+=fabsf(o->limited_nm)>.005f;
        }
    }
    ASSERT_TRUE(nonzero>200 && matched>2000 && expired>0,"nontrivial exercised shared path");
    printf("PASS shared product phase, quality, guards: nonzero=%u matched=%u invalid=%u\n",nonzero,matched,expired);
    return true;
}
static bool quality_bypass(void) {
    exo_adaptive_config_t c=exo_adaptive_standard_walking_preset_for_peak(.5f);
    exo_adaptive_engine_t e;exo_adaptive_output_t out;
    ASSERT_TRUE(exo_adaptive_engine_init(&e,&c),"engine");e.walking_mode=true;
    exo_adaptive_input_t in={0};
    for(unsigned n=0;n<1010;n++) {
        float a=2*PI_F*n*.01f;
        in=(exo_adaptive_input_t){.timestamp_us=10000+(int64_t)n*10000,.sequence=n+1,
            .coordinate_epoch=1,.permit_epoch=1,.valid={true,true},
            .position_deg={10+20*cosf(a),10+20*cosf(a)},.velocity_deg_s={-40*PI_F*sinf(a),-40*PI_F*sinf(a)},
            .gait_reference_provided=true,.gait_phase_valid={true,true},
            .gait_phase={.1f,.1f},.gait_confidence={.8f,.8f}};
        ASSERT_TRUE(exo_adaptive_engine_update(&e,&in,&out),"warmup");
    }
    exo_adaptive_engine_t low=e;exo_adaptive_output_t high_out,low_out;
    in.timestamp_us+=10000;in.sequence++;
    ASSERT_TRUE(exo_adaptive_engine_update(&e,&in,&high_out),"high quality");
    in.gait_confidence[0]=.2f;
    ASSERT_TRUE(exo_adaptive_engine_update(&low,&in,&low_out),"low quality");
    ASSERT_TRUE(fabsf(high_out.leg[0].profile_nm)>.01f,"nonzero profile");
    ASSERT_TRUE(fabsf(low_out.leg[0].profile_nm-high_out.leg[0].profile_nm)<1e-6f,"quality cannot scale the profile");
    ASSERT_TRUE(low_out.leg[1].profile_nm==high_out.leg[1].profile_nm,"other leg independent");
    ASSERT_TRUE(fabsf(low_out.leg[0].limited_nm)<=fabsf(low_out.leg[0].desired_nm)+1e-6f,"slew history cannot defeat falling quality");
    /* Phase quality stays meaningful when motor velocity stops agreeing;
     * the independent motion/direction stage must still suppress torque. */
    exo_adaptive_engine_t stopped=e;exo_adaptive_output_t stopped_out;
    in.timestamp_us+=10000;in.sequence++;in.velocity_deg_s[0]=0;
    in.gait_confidence[0]=.8f;
    ASSERT_TRUE(exo_adaptive_engine_update(&stopped,&in,&stopped_out),"velocity disagreement");
    ASSERT_TRUE(stopped_out.leg[0].limited_nm==0,"motion gate independent of high phase quality");
    puts("PASS confidence bypass and independent motion gate");return true;
}
int main(void) {return standard_chain() && quality_bypass()?0:1;}
