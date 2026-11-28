#ifndef EXO_AFO_AUX_TRACE_H
#define EXO_AFO_AUX_TRACE_H
#include "exo_observation_runtime.h"
#include "exo_afo_aux_wire.h"
typedef struct {
    exo_afo_runtime_snapshot_t latest;
    uint16_t stream,ticks,invalid[2],window_flags[2],new_samples[2],mappings[2];
    uint32_t start_sequence,last_sequence,epoch,generation[2];
    bool present;
} exo_afo_aux_trace_t;
void exo_afo_aux_trace_collect(exo_afo_aux_trace_t *,uint16_t stream,
    const exo_motion_observation_t *,const exo_afo_runtime_snapshot_t *,bool available);
void exo_afo_aux_trace_pack(void *,uint16_t words[2][EXO_AFO_AUX_WORDS]);
#endif
