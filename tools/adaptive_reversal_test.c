#include "exo_adaptive.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#define CHECK(x) do {if(!(x)){fprintf(stderr,"FAIL %d: %s\n",__LINE__,#x);exit(1);}}while(0)
static void reversal(bool flex, bool shared) {
    exo_adaptive_config_t c=exo_adaptive_standard_walking_preset_for_peak(15);
    exo_adaptive_engine_t e; exo_adaptive_output_t out;
    CHECK(exo_adaptive_engine_init(&e,&c)); e.walking_mode=true;
    exo_adaptive_input_t in={0};
    unsigned end=flex?1075:1025;
    for(unsigned n=0;n<=end;n++) {
        float a=n*.01f*2*EXO_ADAPTIVE_PI;
        float q=10+20*cosf(a),v=-40*EXO_ADAPTIVE_PI*sinf(a);
        in=(exo_adaptive_input_t){.timestamp_us=10000+(int64_t)n*10000,.sequence=n+1,
            .permit_epoch=1,.coordinate_epoch=1,.valid={true,true},
            .position_deg={q,q},.velocity_deg_s={v,v},
            .gait_reference_provided=true,.gait_phase_valid={true,true},
            .gait_phase={flex?.6f:.1f,flex?.6f:.1f},.gait_confidence={1,1}};
        if(shared) {
            in.gait_diagnostic_provided=true;
            in.gait_diagnostic[0]=in.gait_diagnostic[1]=(exo_gait_side_diagnostic_t){
                .data_valid=true,.phase_valid=true,.motion=EXO_GAIT_MOTION_TRACKING,
                .origin_timestamp_us=20000,.period_s=1,.excursion_deg=40,.accepted_period_count=4};
        }
        CHECK(exo_adaptive_engine_update(&e,&in,&out));
    }
    CHECK(fabsf(out.leg[0].limited_nm)>1);
    if(shared) {
        exo_adaptive_engine_t stop=e;exo_adaptive_input_t stopped=in;exo_adaptive_output_t result;
        for(unsigned k=1;k<=8;k++) {
            stopped.timestamp_us+=10000;stopped.sequence++;
            stopped.velocity_deg_s[0]=k%2?6.3f:-7.45f;
            CHECK(exo_adaptive_engine_update(&stop,&stopped,&result));
            if(k>=3)CHECK(result.leg[0].limited_nm==0);
        }
        exo_adaptive_engine_t protected=e;exo_adaptive_input_t bad=in;
        bad.timestamp_us+=10000;bad.sequence++;bad.velocity_deg_s[0]=601;
        CHECK(exo_adaptive_engine_update(&protected,&bad,&result));
        CHECK(result.leg[0].limited_nm==0&&(result.leg[0].faults&EXO_ADAPTIVE_FAULT_RANGE));
        protected=e;bad=in;bad.timestamp_us+=10000;bad.sequence++;bad.velocity_deg_s[0]=flex?500:-500;
        CHECK(exo_adaptive_engine_update(&protected,&bad,&result));
        CHECK(fabsf(result.leg[0].limited_nm*bad.velocity_deg_s[0]*EXO_ADAPTIVE_PI/180)<=80.001f);
        protected=e;bad=in;
        for(unsigned k=0;k<4;k++) {
            bad.timestamp_us+=10000;bad.sequence++;
            bad.position_deg[0]+=flex?7:-7;bad.velocity_deg_s[0]=0;
            CHECK(exo_adaptive_engine_update(&protected,&bad,&result));
        }
        CHECK(result.leg[0].limited_nm==0&&(result.leg[0].faults&EXO_ADAPTIVE_FAULT_RANGE));
        puts("PASS shared product: stop <=30 ms despite noisy motor speed; raw/derived overspeed and raw power protections retained");
    }
    float sign=flex?1:-1;
    in.timestamp_us+=10000;in.sequence++;
    /* Reversal is below the 5-degree peak confirmation. Reported speed and
     * phase still point in the old direction. The shared motion observer must
     * clear direction immediately; only the legacy path runs the event filter. */
    in.position_deg[0]-=sign*.5f;in.position_deg[1]+=sign*.5f;
    CHECK(exo_adaptive_engine_update(&e,&in,&out));
    printf("%s %s reversal: command=%.6f observed_speed=%.3f opposite_leg=%.6f\n",
        shared?"shared":"legacy",flex?"flexion":"extension",out.leg[0].limited_nm,
        shared?e.assist_motion[0].velocity:e.event[0].filtered_velocity,out.leg[1].limited_nm);
    CHECK(sign*in.velocity_deg_s[0]>0);
    if(shared) {
        CHECK(e.assist_motion[0].velocity==0);
        CHECK(e.event[0].events==0 && !e.afo[0].initialized);
    } else CHECK(sign*e.event[0].filtered_velocity>0);
    CHECK(out.leg[0].limited_nm==0 && !out.leg[0].direction_allowed);
    CHECK(sign*out.leg[1].limited_nm>0);
    /* A repeated still-fresh feedback frame must retain the reversal veto. */
    in.source_timestamp_us[0]=in.timestamp_us;
    in.timestamp_us+=10000;in.sequence++;
    CHECK(exo_adaptive_engine_update(&e,&in,&out));
    CHECK(out.leg[0].limited_nm==0);
    /* Fresh stationary positions with an erroneously high speed cannot assist. */
    for(unsigned n=0;n<10;n++) {
        in.timestamp_us+=10000;in.sequence++;in.source_timestamp_us[0]=in.timestamp_us;
        CHECK(exo_adaptive_engine_update(&e,&in,&out));
        CHECK(out.leg[0].limited_nm==0);
    }
}
int main(void) {
    reversal(true,false);reversal(false,false);
    reversal(true,true);reversal(false,true);
    puts("PASS fresh-angle reversal cuts both signs immediately, held samples stay zero, sides independent");
}
