/* First-period acquisition and phase fusion. Host only, no actuator access. */
#include "exo_adaptive.h"
#include <math.h>
#include <stdio.h>
#define CHECK(x) do {if(!(x)){fprintf(stderr,"FAIL %d: %s\n",__LINE__,#x);return 1;}}while(0)
static exo_adaptive_input_t sample(unsigned n,float hz,float phase) {
    float a=2*EXO_ADAPTIVE_PI*(n*.01f*hz+phase);
    float q=10+20*cosf(a),v=-40*EXO_ADAPTIVE_PI*hz*sinf(a);
    return (exo_adaptive_input_t){.timestamp_us=10000+(int64_t)n*10000,
        .sequence=n+1,.coordinate_epoch=1,.permit_epoch=1,.valid={true,true},
        .position_deg={q,q},.velocity_deg_s={v,v}};
}
static int acquisition(float peak,float hz,float phase) {
    exo_adaptive_config_t c=exo_adaptive_walking_preset_for_peak(peak);
    exo_adaptive_engine_t e;exo_adaptive_output_t out;
    CHECK(exo_adaptive_engine_init(&e,&c));e.walking_mode=true;
    unsigned early=0,full=0;float first=-1;
    for(unsigned n=0;n<2500;n++) {
        exo_adaptive_input_t in=sample(n,hz,phase);
        CHECK(exo_adaptive_engine_update(&e,&in,&out));
        for(unsigned i=0;i<2;i++) {
            exo_adaptive_leg_output_t *o=&out.leg[i];
            CHECK(isfinite(o->limited_nm)&&fabsf(o->limited_nm)<=peak+.0001f);
            CHECK(o->limited_nm*in.velocity_deg_s[i]>=-1e-6f);
            if(e.event[i].intervals==0)CHECK(o->limited_nm==0);
            if(e.event[i].intervals==1) {
                CHECK(fabsf(o->limited_nm)<=fminf(2,.25f*c.leg[i].torque_limit_nm)+1e-5f);
                CHECK(o->confidence==.5f);
                if(fabsf(o->limited_nm)>.02f)early++;
            }
            if(o->locked) {
                CHECK(fabsf(exo_adaptive_circular_error(2*EXO_ADAPTIVE_PI*
                    (o->corrected_phase-e.event[i].phase_after)))<=.17501f);
                /* A single profile ramp, with no implicit zero-to-zero config fade. */
                float f,x,d;
                CHECK(exo_adaptive_profile(&c.leg[i],o->corrected_phase,1,o->lambda,&f,&x,&d));
                if(e.event[i].intervals>=2)CHECK(fabsf(o->profile_nm-d)<1e-5f);
                if(o->lambda>.99f&&fabsf(o->limited_nm)>.9f*peak)full++;
            }
            if(first<0&&fabsf(o->limited_nm)>.02f)first=n*.01f;
        }
    }
    CHECK(early>5&&full>20);
    printf("PASS staged startup peak=%.2f hz=%.1f phase=%.2f first=%.3fs early_samples=%u full_samples=%u\n",peak,hz,phase,first,early,full);
    return 0;
}
static int fusion_and_configuration(void) {
    exo_adaptive_config_t c=exo_adaptive_walking_preset_for_peak(15);
    exo_adaptive_engine_t a,b;exo_adaptive_output_t x,y;
    CHECK(exo_adaptive_engine_init(&a,&c));a.walking_mode=true;
    for(unsigned n=0;n<1018;n++) {
        exo_adaptive_input_t in=sample(n,1,0);
        CHECK(exo_adaptive_engine_update(&a,&in,&x));
    }
    b=a;b.afo[0].phase_rad=exo_adaptive_wrap(b.afo[0].phase_rad+.2f);
    exo_adaptive_input_t in=sample(1018,1,0);
    CHECK(exo_adaptive_engine_update(&a,&in,&x));
    CHECK(exo_adaptive_engine_update(&b,&in,&y));
    CHECK(fabsf(x.leg[0].corrected_phase-y.leg[0].corrected_phase)>.001f);
    CHECK(fabsf(x.leg[0].limited_nm-y.leg[0].limited_nm)>.01f);
    CHECK(fabsf(x.leg[1].limited_nm-y.leg[1].limited_nm)<1e-6f);
    /* A held source must not repeatedly correct/adapt the AFO. */
    float held_phase=a.afo[0].phase_rad;
    in.source_timestamp_us[0]=in.source_timestamp_us[1]=(uint64_t)in.timestamp_us;
    in.timestamp_us+=10000;in.sequence++;
    CHECK(exo_adaptive_engine_update(&a,&in,&x));
    CHECK(a.afo[0].phase_rad==held_phase);
    /* Live edits still crossfade, and stay inside the final slew/power envelope. */
    c.leg[0].strength=.3f;
    CHECK(exo_adaptive_engine_configure(&a,&c,2));CHECK(a.transition_active[0]);
    float before=a.previous_desired[0],last=x.leg[0].limited_nm;
    in=sample(1020,1,0);
    CHECK(exo_adaptive_engine_update(&a,&in,&x));
    float f,z,d;
    CHECK(exo_adaptive_profile(&c.leg[0],x.leg[0].corrected_phase,1,x.leg[0].lambda,&f,&z,&d));
    float blend=.01f/c.leg[0].transition_s;
    CHECK(fabsf(x.leg[0].profile_nm-((1-blend)*before+blend*d))<1e-4f);
    CHECK(fabsf(x.leg[0].limited_nm-last)<=2.5001f);
    /* Hard fault in acquisition cannot auto-resume even after later good cycles. */
    CHECK(exo_adaptive_engine_init(&a,&c));a.walking_mode=true;
    bool injected=false;
    for(unsigned n=0;n<1500;n++) {
        in=sample(n,1,0);
        if(!injected&&a.event[0].intervals==1){in.valid[0]=false;injected=true;}
        CHECK(exo_adaptive_engine_update(&a,&in,&x));
        if(injected)CHECK(x.leg[0].limited_nm==0&&x.leg[0].rearm_required);
    }
    CHECK(injected);
    puts("PASS AFO changes real torque, bounded phase, held-source idempotence, live-config crossfade, acquisition hard-fault latch");
    return 0;
}
static int zero_limit(void) {
    exo_adaptive_config_t c=exo_adaptive_walking_preset_for_peak(15);
    c.leg[0].torque_limit_nm=c.leg[1].torque_limit_nm=0;
    c.leg[0].enabled=c.leg[1].enabled=0;
    exo_adaptive_engine_t e;exo_adaptive_output_t out;
    CHECK(exo_adaptive_engine_init(&e,&c));e.walking_mode=true;
    for(unsigned n=0;n<1000;n++) {
        exo_adaptive_input_t in=sample(n,1,0);
        CHECK(exo_adaptive_engine_update(&e,&in,&out));
        CHECK(isfinite(out.leg[0].lambda)&&out.leg[0].limited_nm==0&&out.leg[1].limited_nm==0);
    }
    puts("PASS disabled zero torque limit remains finite during acquisition and steady walking");
    return 0;
}
int main(void) {
    CHECK(zero_limit()==0);
    for(unsigned f=0;f<3;f++)for(unsigned p=0;p<3;p++)
        for(unsigned level=0;level<2;level++)
            CHECK(acquisition(level?15.f:.5f,.5f+.5f*f,p*.25f)==0);
    CHECK(fusion_and_configuration()==0);
    return 0;
}
