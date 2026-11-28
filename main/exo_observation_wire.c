#include "exo_observation_wire.h"
#include <math.h>
#include <string.h>
static uint16_t unit(float x) {
    return isfinite(x)?(uint16_t)lroundf(fmaxf(0,fminf(1,x))*10000):UINT16_MAX;
}
static uint16_t duration(float ms) {
    return isfinite(ms)&&ms>=0?(uint16_t)fminf(65535,roundf(ms)):UINT16_MAX;
}
static uint16_t signed_value(float x,float scale) {
    return isfinite(x)?(uint16_t)(int16_t)lroundf(fmaxf(-32767,fminf(32767,x*scale))):0x8000;
}
static void u32(uint16_t *w,uint32_t x) {w[0]=(uint16_t)x;w[1]=(uint16_t)(x>>16);}
static void timestamp(uint16_t *w,int64_t us) {u32(w,(uint32_t)(us/1000));}
bool exo_observation_wire_pack(const exo_motion_observation_t *o,uint8_t state,uint8_t page,uint16_t w[6]) {
    if(!o||!w||state>2||page>14||(page&&state!=2))return false;
    memset(w,0,6*sizeof(*w));
    if(!page) {
        w[0]=o->schema==1?1:EXO_MOTION_OBSERVATION_SCHEMA; /* algorithm contract, independent of outer wire schema */w[1]=state;
        u32(w+2,o->source_snapshot_sequence);timestamp(w+4,o->captured_us);return true;
    }
    const exo_motion_observation_side_t *s=&o->side[(page-1)/7];
    const exo_observed_event_package_t *e=&s->event_package;
    const exo_geometry_event_t *v=&e->own;
    unsigned part=(page-1)%7;
    if(part<2) {
        const exo_observed_phase_t *p=part?&s->phase_geometry:&s->phase_time;
        bool valid=p->valid&&isfinite(p->phase_01)&&p->phase_01>=0&&p->phase_01<1;
        w[0]=valid?unit(p->phase_01):UINT16_MAX;w[1]=unit(p->quality_01);
        w[2]=duration(p->period_s*1000);w[3]=duration((float)p->age_us/1000);
        w[4]=(valid?1:0)|(s->new_sample?2:0);
        w[5]=part?(uint16_t)s->observation_quality.rejection_flags:unit(s->observation_quality.velocity);
    } else if(part==2) {
        w[0]=(uint16_t)(s->observation_quality.rejection_flags>>16);
        u32(w+1,s->source_epoch);u32(w+3,s->source_count);
    } else if(part==3) {
        w[0]=(uint16_t)v->kind|(v->candidate?4:0)|(v->confirmed?8:0)|(v->accepted?16:0)|
            (v->used_for_calibration?32:0)|(v->complete_cycle?64:0);
        for(unsigned i=0;i<4;i++)w[i+1]=(uint16_t)(v->id>>(16*i));
        w[5]=(uint16_t)v->rejection_flags;
    } else if(part==4) {
        timestamp(w,v->te_us);timestamp(w+2,v->tc_us);
        w[4]=duration(v->observed_period_s*1000);w[5]=signed_value(v->reversal_deg,100);
    } else if(part==5) {
        w[0]=(e->contralateral_available?1:0)|(e->period_available?2:0)|(e->event_available?4:0);
        w[1]=unit(e->own_quality);w[2]=e->contralateral_available?unit(e->contralateral_quality):UINT16_MAX;
        w[3]=unit(e->combined_quality);
        w[4]=e->period_available?duration(e->period_ratio*1000):UINT16_MAX;
        w[5]=e->event_available?signed_value(e->event_separation_cycle,10000):0x8000;
    } else {
        timestamp(w,s->source_timestamp_us);timestamp(w+2,s->phase_time.observed_us);
        timestamp(w+4,s->phase_geometry.observed_us);
    }
    return true;
}
