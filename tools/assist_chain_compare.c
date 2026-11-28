/* Identical 100 Hz synthetic input for frozen 0.11.29 and candidate, no human truth. */
#include "exo_adaptive.h"
#define main metrics_main
#include "gait_stage1_metrics.c"
#undef main
int main(void) {
    puts("scenario,t_s,left_phase,left_quality,left_output,right_output");
    for(unsigned k=0;k<3;k++) {
        exo_gait_estimator_t g;exo_gait_estimate_t estimate;
        exo_adaptive_config_t c=exo_adaptive_standard_walking_preset_for_peak(.5f);
        exo_adaptive_engine_t e;exo_adaptive_output_t out;
        CHECK(exo_gait_estimator_init(&g,&config));CHECK(exo_adaptive_engine_init(&e,&c));e.walking_mode=true;
        scenario s={k==0?"steady":k==1?"cadence_jump":"tiny_motion",1,0,k==1?2:k==2?5:0,10};
        for(unsigned n=1;n<=2200;n++) {
            double t=n*.01;exo_sensor_snapshot_t x=snapshot(t,&s,n);
            CHECK(exo_gait_estimator_update(&g,&x,&estimate));
            exo_adaptive_input_t in={.timestamp_us=x.captured_us,.sequence=n,.coordinate_epoch=1,.permit_epoch=1,
                .valid={true,true},.gait_reference_provided=true,
                .position_deg={x.left.joint_sample.position_deg,x.right.joint_sample.position_deg},
                .velocity_deg_s={x.left.joint_sample.velocity_deg_s,x.right.joint_sample.velocity_deg_s},
                .gait_phase_valid={(estimate.valid_flags&EXO_GAIT_VALID_LEFT_PHASE)!=0,(estimate.valid_flags&EXO_GAIT_VALID_RIGHT_PHASE)!=0},
                .gait_phase={estimate.left_phase_01,estimate.right_phase_01},
                .gait_confidence={estimate.left_confidence_01,estimate.right_confidence_01}};
#ifndef CHAIN_BASELINE
            in.gait_diagnostic_provided=true;
            in.gait_diagnostic[0]=estimate.side[0];in.gait_diagnostic[1]=estimate.side[1];
#endif
            CHECK(exo_adaptive_engine_update(&e,&in,&out));
            for(unsigned side=0;side<2;side++) {
                CHECK(isfinite(out.leg[side].limited_nm));CHECK(fabsf(out.leg[side].limited_nm)<=.50001f);
                CHECK(out.leg[side].limited_nm*in.velocity_deg_s[side]>=-1e-6f);
                if(!in.gait_phase_valid[side]||k==2)CHECK(out.leg[side].limited_nm==0);
#ifndef CHAIN_BASELINE
                const exo_adaptive_leg_output_t *o=&out.leg[side];
                if(!o->faults) {
                    CHECK(fabsf(o->quality_nm-o->startup_nm*o->phase_gain)<1e-6f);
                    CHECK(fabsf(o->motion_nm-o->quality_nm*o->motion_gain)<1e-6f);
                    CHECK(fabsf(o->total_gain-o->lambda*o->phase_gain*o->motion_gain)<1e-6f);
                    CHECK(o->direction_allowed?o->desired_nm==o->motion_nm:o->desired_nm==0);
                    CHECK(fabsf(o->limited_nm)<=fabsf(o->desired_nm)+1e-6f);
                }
#endif
            }
            printf("%s,%.3f,%.6f,%.6f,%.6f,%.6f\n",s.name,t,
                in.gait_phase_valid[0]?estimate.left_phase_01:NAN,estimate.left_confidence_01,
                out.leg[0].limited_nm,out.leg[1].limited_nm);
        }
    }
    return 0;
}
