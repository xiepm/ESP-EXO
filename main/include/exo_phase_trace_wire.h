#ifndef EXO_PHASE_TRACE_WIRE_H
#define EXO_PHASE_TRACE_WIRE_H
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <string.h>
#define EXO_PHASE_TRACE_BASE_WORDS 200U
#define EXO_PHASE_TRACE_EVENT_WORDS 28U
#define EXO_PHASE_TRACE_EVENTS 3U
#define EXO_PHASE_TRACE_WORDS 285U
#define EXO_PHASE_TRACE_PAGES 57U
/* Keep the bounded telemetry queue within internal DRAM: schema3 stores up
 * to 3 events per emitted interval (100 ms at 10 Hz), with explicit lost count.
 * Schema1/2 recorded files may contain 4 events and remain readable on the web.
 * schema 3 adds dynamic-state diagnostics at words 170..199; schema 2 adds geometric diagnostics at words 140..169. Type 8; page 0
 * declares the padded word count. Type 9 waveform
 * announces a trace at the same stream/sample key. No raw C struct on wire. */
static inline bool exo_phase_trace_encode(uint16_t stream,uint32_t sample,unsigned side,
    unsigned page,const uint16_t *w,uint8_t frame[20]) {
    if(!stream||!sample||side>1||!w||!frame||w[0]!=3||w[1]<EXO_PHASE_TRACE_BASE_WORDS||
        w[1]>EXO_PHASE_TRACE_WORDS||w[1]%5||page>=w[1]/5)return false;
    frame[0]=1;frame[1]=8;frame[2]=(uint8_t)side;frame[3]=(uint8_t)page;
    frame[4]=(uint8_t)stream;frame[5]=(uint8_t)(stream>>8);
    for(unsigned i=0;i<4;i++)frame[6+i]=(uint8_t)(sample>>(8*i));
    for(unsigned i=0;i<5;i++){uint16_t v=w[page*5+i];frame[10+2*i]=(uint8_t)v;frame[11+2*i]=(uint8_t)(v>>8);}
    return true;
}
/* Type 10: both internal predictions + final-valid/permission bits in ONE
 * priority frame. Optional detailed-page loss cannot hide these core states.
 * flags: 0/1 prediction present, 2/3 permit, 4/5 final reference valid. */
static inline bool exo_phase_core_encode(uint16_t stream,uint32_t sample,uint32_t ms,
    uint16_t epoch,const uint16_t words[2][EXO_PHASE_TRACE_WORDS],uint8_t frame[20]) {
    if(!stream||!sample||!words||!frame)return false;
    memset(frame,0,20);frame[0]=1;frame[1]=10;
    frame[4]=(uint8_t)stream;frame[5]=(uint8_t)(stream>>8);
    for(unsigned k=0;k<4;k++){frame[6+k]=(uint8_t)(sample>>(8*k));frame[10+k]=(uint8_t)(ms>>(8*k));}
    frame[18]=(uint8_t)epoch;frame[19]=(uint8_t)(epoch>>8);
    for(unsigned i=0;i<2;i++) {
        const uint16_t *w=words[i];
        if(!(w[2]&1)||w[0]!=3)return false;
        uint64_t us=0;for(unsigned k=0;k<4;k++)us|=(uint64_t)w[10+k]<<(16*k);
        if((uint32_t)(us/1000)!=ms)return false;
        uint32_t bits=(uint32_t)w[44]|((uint32_t)w[45]<<16);float p;memcpy(&p,&bits,4);
        bool known=isfinite(p)&&p>=0&&p<1,valid=(w[2]&8)!=0,permit=(w[2]&16)!=0;
        if((valid&&!known)||(permit&&!valid))return false;
        uint16_t value=known?(uint16_t)fminf(9999,roundf(p*10000)):UINT16_MAX;
        frame[2]|=(uint8_t)((known<<i)|(permit<<(i+2))|(valid<<(i+4)));
        frame[14+2*i]=(uint8_t)value;frame[15+2*i]=(uint8_t)(value>>8);
    }
    return true;
}
/* Type 11: one same-sample dynamic summary per side, before optional pages.
 * 10..13 control ms; 14..15 Hz*1000, 16..17 signed Hz/s*1000;
 * 18 uncertainty in 0.2 percentage points (255 unavailable).
 * 3 diagnostic flags; 19 state[2:0], mode[4:3], valid[5], wait[6], timeout[7]. */
static inline bool exo_phase_dynamics_encode(uint16_t stream,uint32_t sample,uint32_t ms,
    unsigned side,const uint16_t *w,uint8_t frame[20]) {
    if(!stream||!sample||side>1||!w||w[0]!=3||!(w[2]&1)||!frame)return false;
    uint64_t us=0;for(unsigned k=0;k<4;k++)us|=(uint64_t)w[10+k]<<(16*k);
    if((uint32_t)(us/1000)!=ms)return false;
    memset(frame,0,20);frame[0]=1;frame[1]=11;frame[2]=(uint8_t)side;frame[3]=(uint8_t)w[170];
    frame[4]=(uint8_t)stream;frame[5]=(uint8_t)(stream>>8);
    for(unsigned k=0;k<4;k++){frame[6+k]=(uint8_t)(sample>>(8*k));frame[10+k]=(uint8_t)(ms>>(8*k));}
    float values[3];const unsigned offsets[]={46,172,176};
    for(unsigned k=0;k<3;k++){uint32_t bits=(uint32_t)w[offsets[k]]|((uint32_t)w[offsets[k]+1]<<16);memcpy(&values[k],&bits,4);}
    uint16_t f=UINT16_MAX,rate=0x8000;
    if(w[170]&1) {
        if(!isfinite(values[0])||values[0]<=0||values[0]>3||!isfinite(values[2])||values[2]<0||values[2]>.5f)return false;
        f=(uint16_t)lroundf(values[0]*1000);frame[18]=(uint8_t)lroundf(values[2]*500);
    } else frame[18]=255;
    if(w[170]&2) {
        if(!(w[170]&1)||!isfinite(values[1])||fabsf(values[1])>32)return false;
        rate=(uint16_t)(int16_t)lroundf(values[1]*1000);
    }
    frame[14]=(uint8_t)f;frame[15]=(uint8_t)(f>>8);frame[16]=(uint8_t)rate;frame[17]=(uint8_t)(rate>>8);
    uint32_t updates=(uint32_t)w[94]|((uint32_t)w[95]<<16);
    frame[19]=(uint8_t)(w[68]|(w[171]<<3)|((!!(w[2]&8))<<5)|((!!(updates&128))<<6)|((!!(updates&2048))<<7));
    return true;
}
#endif
