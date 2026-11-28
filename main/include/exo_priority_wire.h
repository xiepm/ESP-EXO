#ifndef EXO_PRIORITY_WIRE_H
#define EXO_PRIORITY_WIRE_H
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <math.h>
/* One complete 20-byte notification per side. payload[0] is header flags,
 * payload[1..10] is frame[10..19]. See PRIORITY_DIAGNOSTICS_V1.md. */
#define EXO_PRIORITY_BYTES 11U
static inline void exo_priority_u32(uint8_t *p,uint32_t v) {
    for(unsigned k=0;k<4;k++)p[k]=(uint8_t)(v>>(8*k));
}
static inline bool exo_priority_encode(uint8_t type,uint16_t stream,uint32_t sample,
    unsigned side,const uint8_t p[EXO_PRIORITY_BYTES],uint8_t frame[20]) {
    if((type!=14&&type!=15)||!stream||!sample||side>1||!p||!frame)return false;
    frame[0]=1;frame[1]=type;frame[2]=(uint8_t)side;frame[3]=p[0];
    frame[4]=(uint8_t)stream;frame[5]=(uint8_t)(stream>>8);
    exo_priority_u32(frame+6,sample);memcpy(frame+10,p+1,10);return true;
}
static inline float exo_priority_float(const uint16_t *w) {
    uint32_t b=(uint32_t)w[0]|((uint32_t)w[1]<<16);float f;memcpy(&f,&b,4);return f;
}
/* Capture alongside full auxiliary data, inside the main sample queue: unlike
 * optional detail, the summary cannot be lost by overwriting the sidecar. */
static inline bool exo_afo_summary_pack(const uint16_t *w,uint32_t ms,uint8_t p[EXO_PRIORITY_BYTES]) {
    if(!w||w[0]!=1||w[1]!=120||w[3]>4||w[111]>31)return false;
    uint64_t out=0,sample=0;
    for(unsigned k=0;k<4;k++){out|=(uint64_t)w[8+k]<<(16*k);sample|=(uint64_t)w[24+k]<<(16*k);}
    if((uint32_t)(out/1000)!=ms)return false;
    memset(p,0,EXO_PRIORITY_BYTES);p[0]=(uint8_t)(w[2]&127);exo_priority_u32(p+1,ms);
    uint16_t phase=UINT16_MAX,freq=UINT16_MAX;
    float v=exo_priority_float(w+74),f=exo_priority_float(w+68);
    if(w[2]&32) {
        if((w[2]&63)!=63||w[3]!=2||w[39]!=2||!isfinite(v)||v<0||v>=1)return false;
        phase=(uint16_t)fminf(9999,roundf(v*10000));
    }
    if((w[2]&15)==15) {
        if(!isfinite(f)||f<=0||f>65.534f)return false;
        freq=(uint16_t)lroundf(f*1000);
    }
    p[5]=(uint8_t)phase;p[6]=(uint8_t)(phase>>8);p[7]=(uint8_t)freq;p[8]=(uint8_t)(freq>>8);
    uint64_t age=sample&&sample<=out?(out-sample+3999)/4000:UINT64_MAX;
    p[9]=(uint8_t)(age<255?age:255);p[10]=(uint8_t)(w[3]|(w[111]<<3));
    return true;
}
#endif
