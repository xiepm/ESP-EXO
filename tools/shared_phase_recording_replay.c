/* Full product path driven by explicitly SYNTHETIC 100 Hz interpolation of
 * exported 10 Hz angles/speeds. A sensitivity study, not device reconstruction. */
#define EXO_ADAPTIVE_MODE_MAIN unused_recording_main
#include "adaptive_mode_replay.c"
#include <stdlib.h>
int main(int argc,char **argv) {
    if(argc!=3)return 2;
    FILE *input=fopen(argv[1],"r"),*trace=fopen(argv[2],"w");if(!input||!trace)return 3;
    if(!mode_begin(EXO_ASSIST_EXEC_ACTIVE,15000,100,100))return 4;
    exo_gait_estimator_t e;if(!exo_gait_estimator_init(&e,&k_gait_config))return 4;
    unsigned n=0;long long now;float ql,vl,qr,vr;
    fprintf(trace,"time_us,side,phase_valid,phase,confidence,locked,faults,lambda,phase_gain,amplitude_gain,speed_gain,raw_nm,startup_nm,quality_nm,motion_nm,desired_nm,torque\n");
    while(fscanf(input,"%lld,%f,%f,%f,%f\n",&now,&ql,&vl,&qr,&vr)==5) {
        ++n;mock_clock=now;
        exo_sensor_snapshot_t s={.captured_us=now,.sequence=n,.reset_epoch=1,
            .valid_sensor_mask=EXO_SENSOR_LEFT_HIP_KINEMATICS|EXO_SENSOR_RIGHT_HIP_KINEMATICS};
        s.left=make_joint(ql,vl,now,n);s.right=make_joint(qr,vr,now,n);
        exo_gait_estimate_t g;if(!exo_gait_estimator_update(&e,&s,&g))return 5;
        exo_adaptive_runtime_update_with_gait(&s,&g,current_assist.activation_epoch,3,false);
        if(exo_assist_process_tick(&s,&g,&last_policy)!=ESP_OK||
           exo_controller_process_tick(now,&last_policy,s.sequence,g.sequence,&last_tick)!=ESP_OK)return 5;
        exo_adaptive_runtime_finish(s_last_sent.left.torque_ff_nm,s_last_sent.right.torque_ff_nm,true,true,100);
        exo_adaptive_log_t log;if(!exo_adaptive_runtime_snapshot(&log))return 5;
        for(unsigned i=0;i<2;i++) {
            const exo_adaptive_leg_output_t *o=&log.output.leg[i];float tau=i?s_last_sent.right.torque_ff_nm:s_last_sent.left.torque_ff_nm;
            float v=i?vr:vl,q=i?qr:ql;
            if(!isfinite(tau)||fabsf(tau)>15.0001f||tau*v < -1e-5f)return 6;
            if((q < -40||q>90||fabsf(v)>600||o->faults)&&tau!=0)return 6;
            fprintf(trace,"%lld,%u,%u,%.8g,%.8g,%u,%u,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g\n",now,i,
                (g.valid_flags&(i?EXO_GAIT_VALID_RIGHT_PHASE:EXO_GAIT_VALID_LEFT_PHASE))!=0,o->corrected_phase,o->confidence,
                o->locked,o->faults,o->lambda,o->phase_gain,o->amplitude_gain,o->speed_gain,o->raw_profile_nm,o->startup_nm,o->quality_nm,o->motion_nm,o->desired_nm,tau);
        }
    }
    fclose(input);fclose(trace);return n>1000?0:7;
}
