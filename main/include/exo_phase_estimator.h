#ifndef EXO_PHASE_ESTIMATOR_H
#define EXO_PHASE_ESTIMATOR_H
#include "exo_motion_observation.h"

#define EXO_PHASE_ESTIMATOR_INTERFACE_SCHEMA 1U
enum {
    EXO_PHASE_INPUT_TIME=1U, EXO_PHASE_INPUT_GEOMETRY=2U,
    EXO_PHASE_INPUT_EVENT=4U, EXO_PHASE_INPUT_CROSS=8U
};
enum {
    EXO_PHASE_INPUT_NO_NEW_SOURCE=1U, EXO_PHASE_INPUT_BAD_SOURCE=2U,
    EXO_PHASE_INPUT_TIME_REJECTED=4U, EXO_PHASE_INPUT_GEOMETRY_REJECTED=8U,
    EXO_PHASE_INPUT_EVENT_REJECTED=16U, EXO_PHASE_INPUT_CROSS_REJECTED=32U
};
typedef struct {
    uint32_t max_source_age_us, max_observation_age_us, max_event_age_us;
    uint32_t max_prediction_horizon_us;
    bool allow_modelled_timing;
} exo_phase_input_policy_t;

/* Caller-owned inbox cursor. It deduplicates delivery, not estimator updates.
 * Reset only when intentionally restarting the estimator. */
typedef struct {
    uint32_t sequence, coordinate_epoch;
    int64_t captured_us;
    struct {
        uint32_t count;
        int64_t source_us;
        uint64_t event_id;
    } side[2];
} exo_phase_input_cursor_t;

/* An owned, immutable-by-convention copy. All phases retain their own time;
 * prepare_input never extrapolates, averages, or changes a phase value. */
typedef struct {
    uint32_t schema;
    int64_t target_us;
    exo_motion_observation_t observation;
    uint8_t update_mask[2];
    uint32_t rejection_flags[2];
} exo_phase_estimator_input_t;

typedef enum {
    EXO_PHASE_ESTIMATOR_UNAVAILABLE=0, EXO_PHASE_ESTIMATOR_ACQUIRING,
    EXO_PHASE_ESTIMATOR_LOCKED, EXO_PHASE_ESTIMATOR_DEGRADED,
    EXO_PHASE_ESTIMATOR_REACQUIRE
} exo_phase_estimator_state_t;
enum { EXO_PHASE_UPDATE_PREDICT=1U, EXO_PHASE_UPDATE_GEOMETRY=2U,
    EXO_PHASE_UPDATE_EVENT=4U, EXO_PHASE_UPDATE_SEED=8U,
    EXO_PHASE_UPDATE_SLEW=16U, EXO_PHASE_UPDATE_RESET=32U,
    EXO_PHASE_UPDATE_EVENT_ONLY=64U, EXO_PHASE_UPDATE_CYCLE_WAIT=128U,
    EXO_PHASE_UPDATE_LATE_PERIOD=256U, EXO_PHASE_UPDATE_GEOMETRY_RATE=512U,
    EXO_PHASE_UPDATE_ANCHOR_SETTLE=1024U, EXO_PHASE_UPDATE_SOFT_TIMEOUT=2048U,
    EXO_PHASE_UPDATE_SUPPORTED_EVENT=4096U };
/* State diagnostics for a future IMU motion manager. Never a permission gate.
 * Spread/uncertainty are engineering error indicators, NOT calibrated CIs.
 * Rate describes accepted stride-average frequency changes, not instantaneous
 * body acceleration and not a claim that the first changed stride is known. */
typedef enum { EXO_PHASE_EVIDENCE_NONE=0, EXO_PHASE_EVIDENCE_EVENT_ONLY,
    EXO_PHASE_EVIDENCE_GEOMETRY_FUSED, EXO_PHASE_EVIDENCE_GEOMETRY_STALE
} exo_phase_evidence_mode_t;
enum { EXO_PHASE_DYNAMIC_AVAILABLE=1U, EXO_PHASE_DYNAMIC_RATE_VALID=2U,
    EXO_PHASE_DYNAMIC_EVENT_RESIDUAL=4U, EXO_PHASE_DYNAMIC_GEOMETRY_RESIDUAL=8U };
typedef struct {
    uint16_t flags;
    exo_phase_evidence_mode_t mode;
    float frequency_rate_hz_s, frequency_spread_hz, phase_uncertainty_01;
    float event_residual_rms_01, geometry_residual_rms_01, correction_debt_01;
    uint32_t prediction_horizon_us, event_residual_age_us, geometry_residual_age_us;
    uint32_t event_confirmation_delay_us;
} exo_phase_dynamics_t;
typedef struct {
    exo_phase_dynamics_t dynamics;
    uint32_t update_flags;
    bool delta_valid;
    float prediction_delta, correction_delta;
    float phase_01, frequency_hz, quality_01;
    int64_t phase_timestamp_us, last_observation_us;
    bool valid, predicted;
    uint32_t evidence_mask;
    exo_phase_estimator_state_t state;
    int64_t anchor_us;
    uint64_t anchor_event_id;
    float excursion_deg, geometry_innovation, event_innovation;
    uint32_t rejection_flags;
    uint8_t accepted_cycles;
} exo_phase_estimate_side_t;
typedef struct {
    uint32_t schema, source_snapshot_sequence, coordinate_epoch;
    exo_observation_origin_t phase_origin;
    exo_phase_estimate_side_t side[2];
} exo_phase_estimator_output_t;

/* Initial engineering policy, not a calibrated delay/error budget. */
void exo_phase_input_default_policy(exo_phase_input_policy_t *);
/* false: packet/header rejected or already delivered; cursor unchanged.
 * true: new packet delivered; inspect per-side masks, which may be zero.
 * Receiving an invalid observation still consumes that source frame/event ID.
 * This adapter does not estimate phase; call estimator_update afterwards. */
bool exo_phase_estimator_prepare_input(exo_phase_input_cursor_t *,
    const exo_phase_input_policy_t *, const exo_motion_observation_t *,
    int64_t target_us, exo_phase_estimator_input_t *);
void exo_phase_estimator_output_clear(exo_phase_estimator_output_t *);

/* Fixed-lag phase/frequency observer. Knots retain the piecewise-linear
 * prediction and corrections in the monotonic sensor clock. No heap or I/O.
 * A is diagnostic only; event frequency/anchor evidence is consumed once.
 * Extension peaks are not assumed to occur at 50% of a stride. */
#define EXO_PHASE_HISTORY_CAPACITY 96U
enum {
    EXO_PHASE_REJECT_SOURCE=1U, EXO_PHASE_REJECT_GEOMETRY=2U,
    EXO_PHASE_REJECT_EVENT=4U, EXO_PHASE_REJECT_HISTORY=8U,
    EXO_PHASE_REJECT_TIMEOUT=16U, EXO_PHASE_REJECT_CLOCK=32U,
    EXO_PHASE_REJECT_DOMAIN=64U, EXO_PHASE_REJECT_OUTLIER=128U
};
typedef struct { int64_t us; double phase; float frequency; } exo_phase_knot_t;
typedef struct {
    exo_phase_knot_t history[EXO_PHASE_HISTORY_CAPACITY];
    unsigned count;
    uint64_t event_id, anchor_event_id;
    int64_t anchor_us, geometry_us, source_us, restart_after_us, published_us;
    double published_phase;
    float excursion_deg, quality, geometry_innovation, event_innovation;
    uint32_t evidence_mask, rejection_flags, update_flags;
    uint8_t accepted_cycles;
    bool ever_seeded;
    bool mapped_geometry_seen;
    double anchor_cycle;
    double slew_debt;
    float event_quality, outlier_frequency, rate_phase, anchor_period_s;
    int64_t outlier_us, rate_us;
    uint64_t rate_normalization_id;
    int64_t extension_us;
    /* Event statistics update only on accepted, nonduplicated own cycles. */
    float measured_frequency, frequency_mean, frequency_variance, frequency_rate;
    float event_residual_msq, geometry_residual_msq, timing_error_01;
    int64_t frequency_midpoint_us, event_residual_us, geometry_residual_us;
    uint32_t event_confirmation_delay_us;
    bool rate_valid;

} exo_phase_estimator_side_t;
typedef struct {
    exo_phase_estimator_side_t side[2];
    uint32_t coordinate_epoch, sequence;
    int64_t target_us;
} exo_phase_estimator_t;
void exo_phase_estimator_init(exo_phase_estimator_t *);
/* Monotonic new control time required. Invalid packets fail closed. After
 * source loss or hard timeout (3 periods), fresh cycles are needed to lock.
 * Soft timeout (1.5 periods) invalidates output but retains event history.
 * Default reference is event-normalized TIME phase. Raw geometry is diagnostic;
 * only EXO_EVIDENCE_TIME_MAPPING_VALIDATED may correct phase or tempo.
 * LOCKED/DEGRADED can both be valid with fresh event support. The cycle budget,
 * control-layer motion gate and independent actuator protection still apply.
 * Outputs refer to input.target_us, including delayed observations. */
bool exo_phase_estimator_update(exo_phase_estimator_t *,
    const exo_phase_estimator_input_t *, exo_phase_estimator_output_t *);
#endif
