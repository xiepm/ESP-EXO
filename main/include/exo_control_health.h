#ifndef EXO_CONTROL_HEALTH_H
#define EXO_CONTROL_HEALTH_H
#include <stdint.h>
#include <stdbool.h>
#define EXO_HEALTH_WORDS 115U
#define EXO_HEALTH_PAGES 23U
#define EXO_HEALTH_TIMING_WORDS 50U
#define EXO_HEALTH_FAULT_WORDS 32U
/* Advance only whole missed periods. Never rebase onto completion time. */
static inline uint32_t exo_control_skip_ticks(uint32_t scheduled,uint32_t now,uint32_t period) {
    return period ? ((uint32_t)(now-scheduled)/period)*period : 0;
}
static inline void exo_health_u32(uint16_t *w,uint32_t v){w[0]=(uint16_t)v;w[1]=(uint16_t)(v>>16);}
static inline bool exo_health_encode(uint16_t stream,uint32_t sample,unsigned page,
    const uint16_t *words,uint8_t *frame) {
    if(!stream||!sample||page>=EXO_HEALTH_PAGES||!words||!frame)return false;
    frame[0]=1;frame[1]=4;frame[2]=(uint8_t)page;frame[3]=EXO_HEALTH_PAGES;
    frame[4]=(uint8_t)stream;frame[5]=(uint8_t)(stream>>8);
    for(unsigned j=0;j<4;j++)frame[6+j]=(uint8_t)(sample>>(8*j));
    for(unsigned j=0;j<5;j++){uint16_t v=words[page*5+j];frame[10+2*j]=(uint8_t)v;frame[11+2*j]=(uint8_t)(v>>8);}
    return true;
}
typedef struct {
    uint32_t sequence,count,last_period,max_period,last_execution,max_execution;
    uint32_t misses,skips,total_misses,total_skips,last_wake,max_wake,period_count;
    uint64_t periods,execution;
    uint32_t stages[8],max_stages[8];
} exo_control_health_t;
void exo_control_health_record(exo_control_health_t *s,uint32_t sequence,uint32_t period,
    uint32_t execution,const uint32_t stages[8],uint32_t wake,uint32_t missed);
void exo_control_health_take(exo_control_health_t *s,uint16_t words[EXO_HEALTH_TIMING_WORDS]);
#endif
