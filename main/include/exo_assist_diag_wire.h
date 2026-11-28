#ifndef EXO_ASSIST_DIAG_WIRE_H
#define EXO_ASSIST_DIAG_WIRE_H
#include <stdint.h>
#include <stdbool.h>
/* schema 1, type 2; [schema,type,side,page,stream:u16,sample:u32,5*u16].
 * Eight pages per side; bound to the ordinary telemetry sample, never latest-state reads. */
#define EXO_ASSIST_DIAG_WORDS 40U
#define EXO_ASSIST_DIAG_PAGES 8U
#define EXO_ASSIST_DIAG_REASONS 16U
enum { EXO_DIAG_NONZERO, EXO_DIAG_LEVEL_ZERO, EXO_DIAG_STOP,
    EXO_DIAG_INPUT, EXO_DIAG_FAULT, EXO_DIAG_PHASE, EXO_DIAG_STARTUP,
    EXO_DIAG_QUALITY, EXO_DIAG_AMPLITUDE, EXO_DIAG_SPEED, EXO_DIAG_DIRECTION,
    EXO_DIAG_PROFILE, EXO_DIAG_LIMIT, EXO_DIAG_REJECT, EXO_DIAG_SEND,
    EXO_DIAG_SMALL };
/* Word0 uses the 0.11.30 snapshot flags; bit10=product algorithm applicable,
 * bit11=window counters saturated. Counts partition executed ticks, not wall time. */
static inline bool exo_assist_diag_encode(uint16_t stream,uint32_t sample,unsigned side,
    unsigned page,const uint16_t words[EXO_ASSIST_DIAG_WORDS],uint8_t frame[20]) {
    if(!stream||!sample||side>1||page>=EXO_ASSIST_DIAG_PAGES||!words||!frame)return false;
    frame[0]=1;frame[1]=2;frame[2]=(uint8_t)side;frame[3]=(uint8_t)page;
    frame[4]=(uint8_t)stream;frame[5]=(uint8_t)(stream>>8);
    for(unsigned i=0;i<4;i++)frame[6+i]=(uint8_t)(sample>>(8*i));
    for(unsigned i=0;i<5;i++){uint16_t v=words[page*5+i];frame[10+2*i]=(uint8_t)v;frame[11+2*i]=(uint8_t)(v>>8);}
    return true;
}
#endif
