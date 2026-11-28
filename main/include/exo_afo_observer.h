#ifndef EXO_AFO_OBSERVER_H
#define EXO_AFO_OBSERVER_H
#include "exo_adaptive.h"
#include "exo_motion_observation.h"

#define EXO_AFO_OBSERVER_SCHEMA 1U
#define EXO_AFO_OBSERVER_HISTORY 64U
/* Diagnostic lifecycle only. TRACKING is a provisional fit criterion, not
 * a calibrated gait confidence or permission to assist. */
typedef enum { EXO_AFO_AUX_NO_DATA, EXO_AFO_AUX_ACQUIRING,
    EXO_AFO_AUX_TRACKING, EXO_AFO_AUX_LOST, EXO_AFO_AUX_STOPPED } exo_afo_aux_state_t;
typedef enum { EXO_AFO_ORIGIN_UNMAPPED, EXO_AFO_ORIGIN_OSCILLATOR_COSINE,
    EXO_AFO_ORIGIN_HIP_FLEXION_EVENT } exo_afo_aux_origin_t;
enum {
    EXO_AFO_AUX_INPUT=1U, EXO_AFO_AUX_STALE=2U, EXO_AFO_AUX_SIGNATURE=4U,
    EXO_AFO_AUX_INTERVAL=8U, EXO_AFO_AUX_EPOCH=16U, EXO_AFO_AUX_NUMERIC=32U,
    EXO_AFO_AUX_NO_MOTION=64U, EXO_AFO_AUX_FIT=128U
};
typedef enum { EXO_AFO_MAP_NONE, EXO_AFO_MAP_FIRST_EVENT,
    EXO_AFO_MAP_EVENT_REFRESH, EXO_AFO_MAP_NO_HISTORY,
    EXO_AFO_MAP_EXPIRED } exo_afo_aux_mapping_reason_t;
typedef struct {
    uint32_t source_epoch, position_epoch, source_count, source_age_us;
    int64_t source_us, sample_us, output_us; /* sample_us: last integrated source;
        output_us: publication time. Phases/reconstruction are NOT extrapolated. */
    bool new_sample, data_valid, fresh, oscillator_available, valid;
    exo_afo_aux_state_t state;
    uint32_t reasons, generation, reset_reason;
    int64_t initialized_us;
    bool initialized_this_sample, frequency_rate_valid;
    float sample_dt_s, frequency_hz, frequency_rate_hz_s;
    /* Estimated frequency derivative over accepted source dt, not independently
     * measured cadence acceleration. Initialization has NAN rate. */
    float oscillator_phase_01, reference_phase_01, reference_offset_cycle;
    exo_afo_aux_origin_t oscillator_origin, reference_origin;
    bool reference_valid, time_mapping_validated, mapping_updated;
    exo_afo_aux_mapping_reason_t mapping_reason;
    uint64_t mapping_event_id;
    int64_t mapping_event_us, mapping_confirmation_us;
    uint32_t mapping_event_epoch, evidence_mask;
    /* No event seeding, phase nudges or frequency constraints are applied to
     * this kernel instance. Events change only the explicit reference offset. */
    bool event_initialized_oscillator, event_corrected_oscillator;
    float reconstructed_angle_deg, residual_deg, residual_rms_deg;
    float residual_tau_s, residual_support_s;
    int64_t residual_start_us, residual_end_us;
    float cosine_deg[4], sine_deg[4], fundamental_amplitude_deg;
} exo_afo_aux_side_t;
typedef struct {
    uint32_t schema, clock_id, source_snapshot_sequence, coordinate_epoch;
    int64_t output_us;
    exo_afo_aux_side_t side[2];
} exo_afo_aux_output_t;
typedef struct { int64_t t; float phase; } exo_afo_aux_history_t;
typedef struct {
    exo_afo_t kernel;
    uint32_t epoch, position_epoch, count, generation, reset_reason;
    int64_t source_us, sample_us, initialized_us, last_motion_us;
    float q, velocity, residual_square, support_s;
    bool have_source, stopped, tracked;
    exo_afo_aux_history_t history[EXO_AFO_OBSERVER_HISTORY];
    unsigned head, size;
    uint64_t event_id;
    int64_t event_us, confirmation_us;
    float offset, event_period_s;
    bool mapped;
    exo_afo_aux_mapping_reason_t mapping_reason;
    exo_afo_aux_side_t output;
} exo_afo_aux_context_t;
typedef struct {
    exo_afo_config_t config;
    exo_afo_aux_context_t side[2];
    int64_t last_output_us;
    uint32_t last_sequence;
} exo_afo_observer_t;
void exo_afo_observer_init(exo_afo_observer_t *);
/* Read-only, shared encoder/event evidence; never an independent confidence
 * vote. No permit, motor command or final-reference pointer in this API. */
void exo_afo_observer_update(exo_afo_observer_t *, const exo_sensor_snapshot_t *,
    const exo_motion_observation_t *, exo_afo_aux_output_t *);
#endif
