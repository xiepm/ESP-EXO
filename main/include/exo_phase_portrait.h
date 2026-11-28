#ifndef EXO_PHASE_PORTRAIT_H
#define EXO_PHASE_PORTRAIT_H
#include <stdbool.h>
#include "exo_event_validator.h"
typedef struct {float center,amplitude,velocity_center,period;unsigned cycles;bool initialized;} exo_phase_portrait_t;
typedef struct {float raw_phase,radius,quality,step_distance;bool valid,backward;} exo_phase_portrait_output_t;
void exo_phase_portrait_cycle(exo_phase_portrait_t *,const exo_geometry_event_t *,float alpha);
exo_phase_portrait_output_t exo_phase_portrait_update(const exo_phase_portrait_t *,float q,float v,float radius_min,float radius_max);
#endif
