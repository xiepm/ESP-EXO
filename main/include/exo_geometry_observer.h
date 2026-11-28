#ifndef EXO_GEOMETRY_OBSERVER_H
#define EXO_GEOMETRY_OBSERVER_H
#include "exo_phase_mapping.h"
#include "exo_phase_portrait.h"
#ifndef EXO_GEOMETRY_SAMPLES
#ifdef ESP_PLATFORM
/* 3.84 s at the existing 100 Hz control/snapshot rate. Not a 500 Hz budget. */
#define EXO_GEOMETRY_SAMPLES 384
#else
#define EXO_GEOMETRY_SAMPLES 2048
#endif
#endif
#define EXO_GEOMETRY_RESIDUALS 64
#define EXO_GEOMETRY_PROVISIONAL "PROVISIONAL_NOT_HARDWARE_CALIBRATED"
typedef enum {EXO_GEOMETRY_LEGACY_EVENT_TBE=0,EXO_GEOMETRY_EVENT_PORTRAIT=1,EXO_GEOMETRY_SHADOW=2} exo_geometry_mode_t;
typedef enum {EXO_GEOMETRY_V_NONE=0,EXO_GEOMETRY_V_DIFFERENCE=1,EXO_GEOMETRY_V_MOTOR=2} exo_geometry_velocity_source_t;
enum {EXO_GEOMETRY_INVALID=1,EXO_GEOMETRY_DUPLICATE=2,EXO_GEOMETRY_SIGNATURE=4,
 EXO_GEOMETRY_STALE=8,EXO_GEOMETRY_EPOCH=16,EXO_GEOMETRY_SPEED_UNCALIBRATED=32,
 EXO_GEOMETRY_SPEED_DISAGREEMENT=64,EXO_GEOMETRY_RADIUS=128,
 EXO_GEOMETRY_REVERSE=256,EXO_GEOMETRY_EVENT_DISAGREEMENT=512,
 EXO_GEOMETRY_HISTORY=1024,EXO_GEOMETRY_NO_PERIOD=2048,EXO_GEOMETRY_GAP=4096,
 EXO_GEOMETRY_POSITION_JUMP=8192,EXO_GEOMETRY_MAPPING_UNSUPPORTED=16384,
 EXO_GEOMETRY_EVENT_TIMEOUT=32768,EXO_GEOMETRY_MOTOR_UNAVAILABLE=65536,
 EXO_GEOMETRY_LOCAL_REVERSE=131072};
typedef struct {
    float x,y,radius,center,amplitude,velocity_center,period_s,raw_phase;
    float backward_cycle;
    uint32_t backward_duration_us;
    uint8_t reversal_state; /* 0 normal, 1 local retreat, 2 persistent/large */
    bool available;
} exo_geometry_diagnostic_t;
typedef struct {
    int64_t timestamp_us,now_us;uint32_t count,epoch;
    float angle_deg,motor_velocity_deg_s;bool position_valid,motor_velocity_valid;
} exo_geometry_sample_t;
typedef struct {
    exo_geometry_mode_t mode;exo_event_validator_config_t event;
    float filter_tau_s,normalization_alpha,radius_min,radius_max;
    float correction_limit_cycle,correction_rate_cycle_s,correction_tau_s,disagreement_max_cycle;
    float max_feedback_age_s,max_gap_s,position_jump_deg,backward_tolerance_cycle;
    bool hardware_calibrated;float motor_delay_s,velocity_bias_deg_s,velocity_residual_limit_deg_s;
    float diff_noise_sigma_deg_s,motor_noise_sigma_deg_s;
    bool calibrate_events;
    /* First temporal moment of the causal filter, an approximation, not a
     * hardware-calibrated physical delay. Legacy replay may leave this off. */
    bool model_filter_time;
    exo_phase_lut_t mapping[2];
    /* Explicit calibration assertion: LUT maps motion progress to time phase.
     * An offset or an identity default alone is NOT such a calibration. */
    bool time_mapping_validated[2];
    /* Optional public/train contralateral templates, never a half-cycle lock. */
    bool contra_template_valid[2];float contra_center[2][2],contra_scale[2][2];
} exo_geometry_config_t;
typedef struct {
    float phase_event,phase_portrait_raw,phase_geometry,phase_corrected,event_period_s;
    float v_diff,v_motor,v_selected,velocity_quality,velocity_residual_rms,velocity_residual_p95;
    exo_geometry_velocity_source_t velocity_source;
    int64_t flexion_timestamp_us,extension_timestamp_us,confirmation_timestamp_us;
    float event_confidence,portrait_radius,portrait_quality,contralateral_quality;
    float signed_event_geometry_disagreement,offset_target,offset_applied,observation_quality;
    bool event_valid,portrait_valid,observation_valid,new_sample,contralateral_available;
    uint32_t rejection_flags,source_count,source_epoch;int64_t source_timestamp_us,observation_age_us,velocity_effective_timestamp_us;
    exo_geometry_event_t event;
    /* Time and geometry are separate observations, never each other's fallback. */
    bool time_valid;
    float time_quality,time_period_s,portrait_period_s;
    int64_t time_timestamp_us;
    bool contralateral_period_available,contralateral_event_available;
    float contralateral_angle_deg,contralateral_velocity_deg_s;
    float contralateral_period_ratio,contralateral_event_separation_cycle;
    float corroborated_event_quality;
    int64_t geometry_nominal_timestamp_us, contralateral_observed_us;
    uint64_t anchor_event_id, period_event_id, normalization_event_id;
    uint64_t contralateral_anchor_event_id;
    uint32_t contralateral_source_count;
    uint8_t contralateral_support_mask; /* bit 0 period, bit 1 configured template */
    float filter_tau_s;
    bool filter_time_modelled;
    uint32_t contralateral_source_epoch;
    exo_geometry_diagnostic_t diagnostic;
} exo_geometry_observation_t;
/* Each filtered signal has its own effective timestamp. No raw sample is
 * relabelled as a calibrated observation. */
typedef struct {int64_t t,velocity_t,motor_t;float q,v,motor;} exo_geometry_history_sample_t;
typedef struct {
    bool initialized;uint32_t epoch,count;int64_t last_t,last_evaluation_t;float last_q,q_filtered,v_filtered,motor_filtered;
    exo_event_validator_t event;exo_phase_portrait_t portrait;exo_phase_mapping_t mapping;
    exo_geometry_history_sample_t samples[EXO_GEOMETRY_SAMPLES];unsigned sample_head,sample_count,invalid_portrait_cycles;
    bool have_portrait_phase;float last_portrait_phase,backward_accumulated;
    float last_portrait_q,last_portrait_v;
    int64_t backward_since_us;
    bool reverse_latched;
    float residuals[EXO_GEOMETRY_RESIDUALS];unsigned residual_head,residual_count;
    exo_geometry_observation_t output;
    int64_t q_filter_time_us, v_filter_time_us, motor_filter_time_us;
    uint64_t anchor_event_id, period_event_id, normalization_event_id;
    int64_t time_origin_us;
    float time_period_s,last_time_phase;
} exo_geometry_side_t;
typedef struct {exo_geometry_config_t config;exo_geometry_side_t side[2];bool initialized;} exo_geometry_observer_t;
void exo_geometry_default_config(exo_geometry_config_t *);
bool exo_geometry_observer_init(exo_geometry_observer_t *,const exo_geometry_config_t *);
void exo_geometry_observer_update(exo_geometry_observer_t *,const exo_geometry_sample_t input[2],exo_geometry_observation_t output[2]);
/* No actuator command, product phase pointer, BLE write or output permission exists here. */
#endif
