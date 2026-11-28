/* Illustrative closed-loop sensitivity sweep. No wearer/device identification.
 * Build this same harness against archived and candidate algorithm sources. */
#include "exo_adaptive.h"
#include <math.h>
#include <stdio.h>
int main(void) {
    puts("peak_nm,inertia,damping,stiffness,stop_phase,late_work_j,last_assist_s,final_q_deg,final_v_deg_s");
    const float peaks[]={.5f,2,5,15},dampings[]={.05f,.3f,.6f,1.2f};
    for(unsigned p=0;p<4;p++)for(unsigned j=0;j<3;j++)
    for(unsigned b=0;b<4;b++)for(unsigned k=0;k<3;k++)for(unsigned phase=0;phase<4;phase++) {
        float inertia=.08f+.04f*j,damping=dampings[b],stiffness=2.5f+2.5f*k;
        exo_adaptive_config_t c=exo_adaptive_walking_preset_for_peak(peaks[p]);
        exo_adaptive_engine_t e;exo_adaptive_output_t out;
        if(!exo_adaptive_engine_init(&e,&c))return 1;
        e.walking_mode=true;
        float q=0,v=0,tau=0,late_work=0,last_assist=0;
        for(unsigned n=0;n<2800;n++) {
            if(n<800) {
                float a=(n*.01f+.25f*phase)*2*EXO_ADAPTIVE_PI;
                q=20*cosf(a);v=-40*EXO_ADAPTIVE_PI*sinf(a);
            } else for(unsigned sub=0;sub<10;sub++) {
                float acceleration=(tau-damping*v*EXO_ADAPTIVE_PI/180-
                    stiffness*q*EXO_ADAPTIVE_PI/180)/inertia;
                v+=acceleration*180/EXO_ADAPTIVE_PI*.001f;q+=v*.001f;
            }
            exo_adaptive_input_t in={.timestamp_us=10000+(int64_t)n*10000,
                .sequence=n+1,.permit_epoch=1,.coordinate_epoch=1,
                .valid={true,true},.position_deg={q+10,q+10},.velocity_deg_s={v,v}};
            if(!exo_adaptive_engine_update(&e,&in,&out))return 2;
            tau=out.leg[0].limited_nm;
            if(!isfinite(tau)||fabsf(tau)>peaks[p]+.0001f)return 3;
            if(n>=800&&fabsf(tau)>.01f)last_assist=(n-800)*.01f;
            if(n>=1800)late_work+=fmaxf(0,tau*v*EXO_ADAPTIVE_PI/180)*.01f;
        }
        printf("%.2f,%.2f,%.2f,%.2f,%.2f,%.6f,%.4f,%.5f,%.5f\n",
            peaks[p],inertia,damping,stiffness,phase*.25f,late_work,last_assist,q,v);
    }
    return 0;
}
