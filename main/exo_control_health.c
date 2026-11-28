#include "exo_control_health.h"
#include <string.h>
#include <limits.h>
static uint32_t sat(uint64_t x){return x>UINT32_MAX?UINT32_MAX:(uint32_t)x;}
void exo_control_health_record(exo_control_health_t *s,uint32_t seq,uint32_t period,
    uint32_t execution,const uint32_t stages[8],uint32_t wake,uint32_t missed) {
    s->sequence=seq;s->count++;s->period_count+=period>0;s->periods+=period;s->execution+=execution;
    s->last_period=period;if(period>s->max_period)s->max_period=period;
    s->last_execution=execution;if(execution>s->max_execution)s->max_execution=execution;
    s->misses+=missed>0;s->skips+=missed;s->total_misses+=missed>0;s->total_skips+=missed;
    s->last_wake=wake;if(wake>s->max_wake)s->max_wake=wake;
    for(unsigned i=0;i<8;i++){s->stages[i]=stages[i];if(stages[i]>s->max_stages[i])s->max_stages[i]=stages[i];}
}
void exo_control_health_take(exo_control_health_t *s,uint16_t w[EXO_HEALTH_TIMING_WORDS]) {
    memset(w,0,EXO_HEALTH_TIMING_WORDS*sizeof(*w));w[0]=1;w[1]=8;
    const uint32_t v[]={s->sequence,s->count,sat(s->periods),s->last_period,s->max_period,
        s->last_execution,s->max_execution,s->count?sat(s->execution/s->count):0,
        s->misses,s->skips,s->total_misses,s->total_skips};
    for(unsigned i=0;i<12;i++)exo_health_u32(w+2+2*i,v[i]);
    for(unsigned i=0;i<8;i++){w[26+i]=(uint16_t)(s->max_stages[i]>65535?65535:s->max_stages[i]);
        w[34+i]=(uint16_t)(s->stages[i]>65535?65535:s->stages[i]);}
    exo_health_u32(w+42,s->last_wake);exo_health_u32(w+44,s->max_wake);
    exo_health_u32(w+46,10000);exo_health_u32(w+48,s->period_count);
    s->count=0;s->period_count=0;s->periods=0;s->execution=0;s->max_period=0;s->max_execution=0;
    s->misses=0;s->skips=0;s->max_wake=0;memset(s->max_stages,0,sizeof(s->max_stages));
}
