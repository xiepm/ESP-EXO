#ifndef EXO_GAUSSIAN_SHAPE_H
#define EXO_GAUSSIAN_SHAPE_H
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <string.h>
/* Versioned independent shape, not part of the legacy 196-byte adaptive blob.
 * Six u16: ext/flex mNm, ext/flex centre x10000, ext/flex sigma x10000. */
typedef struct { uint16_t value[6]; } exo_gaussian_leg_t;
typedef struct { bool valid; uint8_t flags; uint16_t generation;
    exo_gaussian_leg_t leg[2]; } exo_gaussian_shape_t;
typedef struct { uint16_t token; uint8_t mask, flags; exo_gaussian_shape_t shape; } exo_gaussian_stage_t;
static inline bool exo_gaussian_leg_valid(const exo_gaussian_leg_t *p,uint16_t cap) {
    return p&&p->value[0]<=cap&&p->value[1]<=cap&&p->value[2]<=10000&&p->value[3]<=10000&&
        p->value[4]>=200&&p->value[4]<=3000&&p->value[5]>=200&&p->value[5]<=3000;
}
static inline bool exo_gaussian_stage(exo_gaussian_stage_t *s,const uint8_t *p,uint16_t cap) {
    uint16_t token=(uint16_t)p[14]|((uint16_t)p[15]<<8);
    if(p[0]>1||p[1]>3||!token){s->mask=0;return false;}
    exo_gaussian_leg_t leg;
    for(unsigned k=0;k<6;k++)leg.value[k]=(uint16_t)p[2+2*k]|((uint16_t)p[3+2*k]<<8);
    if(!exo_gaussian_leg_valid(&leg,cap)){s->mask=0;return false;}
    if(s->token!=token){memset(s,0,sizeof(*s));s->token=token;s->flags=p[1];}
    if(s->flags!=p[1]){s->mask=0;return false;}
    s->shape.leg[p[0]]=leg;s->mask|=1U<<p[0];s->shape.flags=p[1];s->shape.valid=true;
    return true;
}
static inline void exo_gaussian_wire(const exo_gaussian_shape_t *s,unsigned page,uint8_t *p) {
    memset(p,0,16);p[0]=page;p[1]=s->flags|(s->valid?4:0);
    for(unsigned k=0;k<6;k++){uint16_t v=s->leg[page%2].value[k];p[2+2*k]=v;p[3+2*k]=v>>8;}
    p[14]=s->generation;p[15]=s->generation>>8;
}
static inline float exo_gaussian_shape_value(const exo_gaussian_shape_t *s,unsigned side,float phase,
    float *flex,float *ext) {
    if(!s||!s->valid||side>1||s->flags>3||!isfinite(phase)||
       !exo_gaussian_leg_valid(&s->leg[side],15000))return NAN;
    const uint16_t *v=s->leg[side].value;float g[2];
    for(unsigned i=0;i<2;i++){
        float d=phase-v[2+i]*.0001f;d-=floorf(d+.5f);
        float w=v[4+i]*.0001f;
        g[i]=(s->flags&1)?expf(-.5f*(d/w)*(d/w)):
            expf((cosf(6.28318530718f*d)-1)/((6.28318530718f*w)*(6.28318530718f*w)));
    }
    float sign=(s->flags&2)?-1:1;
    *ext=-sign*v[0]*.001f*g[0];*flex=sign*v[1]*.001f*g[1];return *ext+*flex;
}
#endif
