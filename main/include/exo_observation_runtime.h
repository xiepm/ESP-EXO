#ifndef EXO_OBSERVATION_RUNTIME_H
#define EXO_OBSERVATION_RUNTIME_H
#include "exo_motion_observation.h"
#include "exo_phase_estimator.h"
#include "exo_phase_control.h"
#include "exo_afo_observer.h"
typedef struct {
    exo_motion_observation_t observation;
    exo_phase_estimator_output_t estimate;
    exo_phase_control_output_t control;
    uint32_t input_rejection_flags[2];
    uint32_t execution_us, maximum_execution_us;
} exo_observation_runtime_snapshot_t;
typedef struct {
    exo_afo_aux_output_t observation;
    uint32_t execution_us, maximum_execution_us;
    bool allocation_failed;
} exo_afo_runtime_snapshot_t;
bool exo_observation_runtime_init(void);
/* Single writer: existing control task, after the sensor snapshot is built. */
void exo_observation_runtime_update(const exo_sensor_snapshot_t *);
/* Read-only copy of the latest observation, estimate and permission. */
bool exo_observation_runtime_snapshot(exo_observation_runtime_snapshot_t *);
/* Separate publication avoids adding auxiliary payload to all legacy copies.
 * Join by sequence/coordinate epoch/output_us, never by read order. False means
 * not published or initialization allocation unavailable; no control fallback. */
bool exo_observation_runtime_auxiliary_snapshot(exo_afo_runtime_snapshot_t *);
/* Read-only layer-2 inbox adapter. It validates observations, never estimates
 * phase or writes to the product controller. Caller owns cursor and output. */
bool exo_observation_runtime_prepare_input(exo_phase_input_cursor_t *,
    const exo_phase_input_policy_t *, int64_t target_us, exo_phase_estimator_input_t *);
/* Sole control-task caller; permission is evaluated after the system gate. */
void exo_observation_runtime_control(const exo_sensor_snapshot_t *,uint32_t permit_epoch,
    bool emergency,exo_gait_estimate_t *);
#endif
