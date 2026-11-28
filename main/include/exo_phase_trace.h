#ifndef EXO_PHASE_TRACE_H
#define EXO_PHASE_TRACE_H
#include "exo_phase_trace_wire.h"
#include "exo_priority_wire.h"
#include "exo_observation_runtime.h"
#include "exo_assist_diag_wire.h"
typedef struct {
    uint16_t base[2][EXO_PHASE_TRACE_BASE_WORDS];
    uint16_t events[2][EXO_PHASE_TRACE_EVENTS][EXO_PHASE_TRACE_EVENT_WORDS];
    unsigned count[2];
    uint16_t stream, ticks, lost[2], geometry[2], anchors[2], changes[2], resets[2];
    uint32_t start_sequence, last_sequence, epoch, update_flags[2], reject_flags[2];
    float prediction[2], correction[2];
    bool delta_valid[2], have_state;
    uint8_t state[2];
    /* Sticky reset episodes: never drained by telemetry packing. */
    uint8_t reset_latch[2][EXO_PRIORITY_BYTES];
    uint16_t reset_count[2];
    bool resetting[2];
    uint64_t last_event[2];
    float max_backward[2];
    uint32_t max_backward_us[2];
    uint16_t reversal_states[2];
} exo_phase_trace_t;
/* Sole control-task writer. Called on EVERY control tick while trace enabled.
 * pack drains the interval only after telemetry chooses an emitted sample. */
void exo_phase_trace_collect(exo_phase_trace_t *,uint16_t stream,
    const exo_observation_runtime_snapshot_t *,bool diagnostic_valid,
    const uint16_t diagnostic[2][EXO_ASSIST_DIAG_WORDS]);
void exo_phase_reset_pack(void *,uint8_t words[2][EXO_PRIORITY_BYTES]);
void exo_phase_trace_pack(void *,uint16_t words[2][EXO_PHASE_TRACE_WORDS]);
#endif
