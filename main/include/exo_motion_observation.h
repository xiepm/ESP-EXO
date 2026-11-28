#ifndef EXO_MOTION_OBSERVATION_H
#define EXO_MOTION_OBSERVATION_H
#include "exo_geometry_observer.h"
#include "exo_sensor_snapshot.h"

#define EXO_MOTION_OBSERVATION_SCHEMA 2U
#define EXO_OBSERVATION_CLOCK_MONOTONIC_US 1U
typedef enum { EXO_OBSERVATION_HIP_FLEXION_PEAK = 1 } exo_observation_origin_t;

typedef enum {
    EXO_OBSERVATION_TIME_SOURCE_FRAME=1,
    EXO_OBSERVATION_TIME_FILTER_CENTROID=2
} exo_observation_time_basis_t;
enum {
    EXO_EVIDENCE_POSITION=1U, EXO_EVIDENCE_PERIOD_EVENTS=2U,
    EXO_EVIDENCE_PHASE_ANCHOR=4U, EXO_EVIDENCE_CYCLE_NORMALIZATION=8U,
    EXO_EVIDENCE_MOTOR_VELOCITY=16U, EXO_EVIDENCE_OFFLINE_LUT=32U,
    EXO_EVIDENCE_TIME_MAPPING_VALIDATED=64U
};
/* Both phases are OBSERVATIONS at observed_us, not predictions at captured_us.
 * Invalid values are NAN and valid=false. Never substitute the other path. */
typedef struct {
    float phase_01, period_s, quality_01;
    int64_t observed_us;
    uint32_t age_us;
    bool valid;
    /* Source support ends at source_timestamp_us. nominal_us is the frame or
     * difference midpoint before filter timing modelling. observed_us is the
     * declared evaluation time, not a claim of calibrated physical truth. */
    int64_t nominal_us;
    exo_observation_time_basis_t time_basis;
    float filter_tau_s;
    bool timing_model_only;
    uint32_t evidence_mask;
    uint64_t anchor_event_id, period_event_id, normalization_event_id;
    uint64_t online_calibration_event_id; /* zero in first-layer schema 2 */
} exo_observed_phase_t;

typedef struct {
    exo_geometry_event_t own;
    uint32_t source_epoch;
    bool contralateral_available, period_available, event_available;
    float contralateral_angle_deg, contralateral_velocity_deg_s;
    float period_ratio, event_separation_cycle;
    float own_quality, contralateral_quality, combined_quality;
    uint32_t contralateral_source_epoch, contralateral_source_count;
    int64_t contralateral_observed_us;
    uint64_t contralateral_anchor_event_id;
    uint8_t support_mask; /* period=1, configured template=2; separation is diagnostic */
    bool contralateral_timing_model_only;
} exo_observed_event_package_t;

typedef struct {
    float time, geometry, velocity;
    uint32_t rejection_flags;
} exo_observation_quality_t;

typedef struct {
    exo_observed_phase_t phase_time, phase_geometry;
    exo_observed_event_package_t event_package;
    exo_observation_quality_t observation_quality;
    uint32_t source_count, source_epoch;
    int64_t source_timestamp_us;
    bool new_sample;
    exo_geometry_diagnostic_t geometry_diagnostic;
} exo_motion_observation_side_t;

typedef struct {
    uint32_t schema, clock_id, source_snapshot_sequence, coordinate_epoch;
    int64_t captured_us;
    exo_observation_origin_t phase_origin;
    exo_motion_observation_side_t side[2];
} exo_motion_observation_t;

typedef struct {
    exo_geometry_observer_t geometry;
    uint32_t last_sequence;
    int64_t last_captured_us;
} exo_motion_observer_t;

/* Schema 2 requires model_filter_time=true and calibrate_events=false.
 * Explicit first-layer config: identity mapping, position-derived speed until
 * calibrated, no IMU/AFO dependency and no actuator/output-permission fields. */
void exo_motion_observation_default_config(exo_geometry_config_t *config);
bool exo_motion_observer_init(exo_motion_observer_t *, const exo_geometry_config_t *);
bool exo_motion_observer_update(exo_motion_observer_t *, const exo_sensor_snapshot_t *,
                               exo_motion_observation_t *);
#endif
