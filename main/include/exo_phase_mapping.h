#ifndef EXO_PHASE_MAPPING_H
#define EXO_PHASE_MAPPING_H
#include <stdbool.h>
#include <stdint.h>
#ifndef EXO_GEOMETRY_HISTORY_CAPACITY
#ifdef ESP_PLATFORM
#define EXO_GEOMETRY_HISTORY_CAPACITY 128
#else
#define EXO_GEOMETRY_HISTORY_CAPACITY 512
#endif
#endif
#define EXO_GEOMETRY_LUT_MAX 65
/* phase and all offsets use cycles; history keeps unwrapped phases. */
typedef struct { unsigned count; float x[EXO_GEOMETRY_LUT_MAX], y[EXO_GEOMETRY_LUT_MAX]; float origin_offset; bool reject_unsupported; bool supported[EXO_GEOMETRY_LUT_MAX]; } exo_phase_lut_t;
typedef struct { int64_t t; double phase; uint32_t epoch; } exo_phase_history_point_t;
typedef struct {
    exo_phase_history_point_t history[EXO_GEOMETRY_HISTORY_CAPACITY];
    unsigned head,count; double unwrapped; float last_phase,target,applied;
    bool have_phase; uint64_t last_event_id;
} exo_phase_mapping_t;
bool exo_phase_lut_valid(const exo_phase_lut_t *lut);
float exo_phase_map(const exo_phase_lut_t *lut,float phase);
float exo_phase_wrap_signed(float value);
void exo_phase_mapping_push(exo_phase_mapping_t *s,int64_t t,uint32_t epoch,float phase);
bool exo_phase_mapping_event(exo_phase_mapping_t *s,int64_t te,uint32_t epoch,uint64_t event_id,
                            float limit,float disagreement_limit,float *error);
float exo_phase_mapping_step(exo_phase_mapping_t *s,float dt,float tau,float rate);
#endif
