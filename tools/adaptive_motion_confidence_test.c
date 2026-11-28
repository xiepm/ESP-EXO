/* Continuous walking: no periodic withdrawal or pulse-count timeout. */
#include "exo_adaptive.h"
#include <math.h>
#include <stdio.h>
#define REQUIRE(x) do {if(!(x)){fprintf(stderr,"FAIL %d: %s\n",__LINE__,#x);return 1;}}while(0)
static exo_adaptive_input_t input(unsigned n,float amplitude) {
    float a=n*.01f*2*EXO_ADAPTIVE_PI;
    float q=10+amplitude*cosf(a),v=-amplitude*2*EXO_ADAPTIVE_PI*sinf(a);
    return (exo_adaptive_input_t){.timestamp_us=10000+(int64_t)n*10000,
        .sequence=n+1,.permit_epoch=1,.coordinate_epoch=1,
        .valid={true,true},.position_deg={q,q},.velocity_deg_s={v,v}};
}
static int continuity_and_collapse(void) {
    exo_adaptive_config_t c=exo_adaptive_walking_preset_for_peak(15);
    exo_adaptive_engine_t e;exo_adaptive_output_t out;
    REQUIRE(exo_adaptive_engine_init(&e,&c));e.walking_mode=true;
    unsigned signs[20]={0};float reference=0;
    for(unsigned n=0;n<3000;n++) {
        /* Smoothly shrink the displacement into a 5.8-degree cuff oscillation. */
        float amp=n<2000?20:n<2200?20-(n-2000)*17.1f/200:2.9f;
        exo_adaptive_input_t in=input(n,amp);
        if(n>=2000&&n<2200) {
            float a=n*.01f*2*EXO_ADAPTIVE_PI;
            in.velocity_deg_s[0]-=8.55f*cosf(a);in.velocity_deg_s[1]=in.velocity_deg_s[0];
        }
        REQUIRE(exo_adaptive_engine_update(&e,&in,&out));
        float tau=out.leg[0].limited_nm;
        REQUIRE(isfinite(tau)&&fabsf(tau)<=15.0001f&&tau*in.velocity_deg_s[0]>=-1e-6f);
        if(n>=1000&&n<2000) {
            if(tau>.1f)signs[n/100]|=1;
            if(tau<-.1f)signs[n/100]|=2;
            reference=e.walking_reference_span_deg[0];
        }
        if(n>=2400) {
            REQUIRE(tau==0);
            REQUIRE(e.walking_reference_span_deg[0]>=reference-.001f);
        }
    }
    for(unsigned i=10;i<20;i++)REQUIRE(signs[i]==3);
    puts("PASS 10/10 consecutive cycles assisted in both directions; tiny oscillation cannot retrain excursion reference");
    return 0;
}
static int small_start(void) {
    exo_adaptive_config_t c=exo_adaptive_walking_preset_for_peak(15);
    exo_adaptive_engine_t e;exo_adaptive_output_t out;
    REQUIRE(exo_adaptive_engine_init(&e,&c));e.walking_mode=true;
    for(unsigned n=0;n<2000;n++) {
        exo_adaptive_input_t in=input(n,2.9f);
        REQUIRE(exo_adaptive_engine_update(&e,&in,&out));
        REQUIRE(out.leg[0].limited_nm==0&&out.leg[1].limited_nm==0);
    }
    puts("PASS 5.8-degree peak-to-peak oscillation does not initiate assistance");
    return 0;
}
int main(void) {
    exo_adaptive_config_t c=exo_adaptive_walking_preset_for_peak(15);
    exo_adaptive_event_t event={.initialized=true,.previous_angle_deg=30,
        .trend=1,.phase_trend=1,.peak_deg=30,.peak_us=1000000,
        .last_peak_deg=30,.last_low_deg=-10,.low_deg=-10,
        .period_s=1,.intervals=3,.last_event_us=1000000};
    exo_adaptive_walking_event_update(&event,&c.afo,29,.01f,1010000);
    REQUIRE(event.trend==1&&!event.event); /* still below 5-degree event hysteresis */
    REQUIRE(event.phase_after>0&&event.phase_after<.25f); /* already extending */
    REQUIRE(small_start()==0);REQUIRE(continuity_and_collapse()==0);
    puts("PASS measured phase reversal precedes cadence-event confirmation");
    return 0;
}
