#ifndef EXO_AFO_AUX_WIRE_H
#define EXO_AFO_AUX_WIRE_H
#include <stdint.h>
#include <stdbool.h>
#define EXO_AFO_AUX_WORDS 120U
#define EXO_AFO_AUX_PAGES (EXO_AFO_AUX_WORDS/5U)
/* Independent schema 1, type 12; type 13 waveform announces these pages.
 * LE u16 pages; floats are explicit IEEE754 words, IDs/times exact LE u64.
 * No C layout is transmitted. Details in docs/e-bgpo/AFO_AUXILIARY_WIRE_V1.md. */
static inline bool exo_afo_aux_encode(uint16_t stream,uint32_t sample,unsigned side,
    unsigned page,const uint16_t *w,uint8_t frame[20]) {
    if(!stream||!sample||side>1||page>=EXO_AFO_AUX_PAGES||!w||!frame||w[0]!=1||w[1]!=EXO_AFO_AUX_WORDS)return false;
    frame[0]=1;frame[1]=12;frame[2]=(uint8_t)side;frame[3]=(uint8_t)page;
    frame[4]=(uint8_t)stream;frame[5]=(uint8_t)(stream>>8);
    for(unsigned i=0;i<4;i++)frame[6+i]=(uint8_t)(sample>>(8*i));
    for(unsigned i=0;i<5;i++){uint16_t v=w[5*page+i];frame[10+2*i]=(uint8_t)v;frame[11+2*i]=(uint8_t)(v>>8);}
    return true;
}
#endif
