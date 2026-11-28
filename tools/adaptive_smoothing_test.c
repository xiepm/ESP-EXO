/* Synthetic 100 Hz command tests. These are not reconstructed human trials. */
#include "exo_adaptive.h"
#include <stdio.h>
#include <stdlib.h>
#define CHECK(x) do {if(!(x)){fprintf(stderr,"FAIL %d: %s\n",__LINE__,#x);exit(1);}}while(0)
static void shaper_contract(void) {
    exo_assist_smoother_t s={0};float previous=0;
    for(unsigned n=0;n<120;n++) {
        float target=n<60?6:.3f;
        float y=exo_assist_smoother_update(&s,target,previous,6,250,.01f,true);
        CHECK(fabsf(y-previous)<=.60001f&&y>=0&&y<=6);
        if(n==60)CHECK(y>target); /* ordinary falling edges are shaped too */
        if(n==59)CHECK(y>5.99f);
        previous=y;
    }
    CHECK(fabsf(previous-.3f)<.001f);
    CHECK(exo_assist_smoother_update(&s,6,previous,6,250,.01f,false)==0);
    CHECK(s.first==0&&s.second==0);
    float y=exo_assist_smoother_update(&s,6,0,6,10,.01f,true);
    CHECK(y<=.10001f);
    y=exo_assist_smoother_update(&s,6,6,.05f,250,.01f,true);
    CHECK(y<=.05001f); /* tightening motion ceiling wins over slew */
    CHECK(exo_assist_smoother_update(&s,NAN,y,6,250,.01f,true)==0);
    puts("PASS smoothing step up/down, lower slew, hard stop, ceiling and invalid input");
}
static void walking(FILE *trace,unsigned scenario) {
    exo_adaptive_config_t c=exo_adaptive_standard_walking_preset_for_peak(15);
    exo_adaptive_engine_t e;exo_adaptive_output_t out;
    CHECK(exo_adaptive_engine_init(&e,&c));e.walking_mode=true;
    float previous[2]={0};unsigned tails=0,nonzero=0;
    for(unsigned n=0;n<1600;n++) {
        float frequency=scenario==2?2:1;
        float actual=fmodf(n*.01f*frequency,1);
        float jitter=scenario==1?((n/5)%2?.02f:-.02f):0;
        exo_adaptive_input_t in={.timestamp_us=10000+(int64_t)n*10000,.sequence=n+1,
            .permit_epoch=1,.coordinate_epoch=1,.valid={true,true},
            .gait_reference_provided=true,.gait_diagnostic_provided=true,
            .gait_phase_valid={true,true},.gait_confidence={0,0},
            .gaussian={.valid=true,.flags=1,.leg={{{6000,6000,2000,7000,800,800}},{{6000,6000,2000,7000,800,800}}}}};
        for(unsigned i=0;i<2;i++) {
            float p=fmodf(actual+i*.5f,1),a=2*EXO_ADAPTIVE_PI*p;
            in.position_deg[i]=10+20*cosf(a);
            in.velocity_deg_s[i]=-40*EXO_ADAPTIVE_PI*frequency*sinf(a);
            in.gait_phase[i]=fmodf(p+jitter+1,1);
            in.gait_diagnostic[i]=(exo_gait_side_diagnostic_t){.data_valid=true,.phase_valid=true,
                .phase_gate_bypassed=true,.phase_permission_provided=true,.phase_assist_allowed=true,
                .motion=EXO_GAIT_MOTION_TRACKING,.origin_timestamp_us=1,
                .period_s=1/frequency,.excursion_deg=40,.accepted_period_count=4};
        }
        CHECK(exo_adaptive_engine_update(&e,&in,&out));
        for(unsigned i=0;i<2;i++) {
            const exo_adaptive_leg_output_t *o=&out.leg[i];float y=o->limited_nm;
            CHECK(o->corrected_phase==in.gait_phase[i]&&o->phase_gain==1);
            CHECK(fabsf(y)<=6.00001f&&y*e.assist_motion[i].velocity>=0);
            CHECK(fabsf(y)<=6*o->lambda*o->motion_gain+.00001f);
            if(!o->direction_allowed||!o->motion_gain)CHECK(y==0);
#ifndef SMOOTH_BASELINE
            /* Hard motion ceilings may fall faster; ordinary curve descent may not. */
            if(o->direction_allowed&&o->motion_gain==1&&previous[i]*y>0)
                CHECK(fabsf(y-previous[i])<=.6001f);
#endif
            if(n>600) {
                tails+=fabsf(y)>fabsf(o->desired_nm)+.001f;
                nonzero+=fabsf(y)>.1f;
                if(trace)fprintf(trace,"%u,%u,%.3f,%.6f,%.6f,%.6f,%.6f,%.6f,%u\n",
                    scenario,i,n*.01f,in.gait_phase[i],o->raw_profile_nm,o->desired_nm,y,o->motion_gain,o->direction_allowed);
            }
            previous[i]=y;
        }
    }
#ifndef SMOOTH_BASELINE
    CHECK(tails>100);
#endif
    CHECK(nonzero>500);
    printf("PASS synthetic walking scenario %u: nonzero=%u shaped descent=%u\n",scenario,nonzero,tails);
}
int main(int argc,char **argv) {
    FILE *f=argc>1?fopen(argv[1],"w"):NULL;
    if(argc>1)CHECK(f);
    if(f)fprintf(f,"scenario,side,time_s,phase,raw_nm,desired_nm,output_nm,motion_gain,direction_allowed\n");
    shaper_contract();for(unsigned s=0;s<3;s++)walking(f,s);
    if(f)fclose(f);return 0;
}
