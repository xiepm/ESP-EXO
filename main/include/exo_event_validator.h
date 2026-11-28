#ifndef EXO_EVENT_VALIDATOR_H
#define EXO_EVENT_VALIDATOR_H
#include <stdbool.h>
#include <stdint.h>
typedef enum { EXO_GEOMETRY_NO_EVENT=0,EXO_GEOMETRY_HIP_FLEXION_PEAK=1,EXO_GEOMETRY_HIP_EXTENSION_PEAK=2 } exo_geometry_event_kind_t;
enum { EXO_EVENT_PERIOD_SHORT=1, EXO_EVENT_PERIOD_LONG=2, EXO_EVENT_LOCAL_REBOUND=4,
    EXO_EVENT_LOW_PROMINENCE=8 };
typedef struct {
    float reversal_deg,excursion_deg,trend_deg_s,min_period_s,max_period_s,period_alpha;
} exo_event_validator_config_t;
typedef struct {
    exo_geometry_event_kind_t kind; bool candidate,confirmed,accepted,used_for_calibration,complete_cycle;
    uint64_t id; int64_t te_us,tc_us; float reversal_deg,period_s,confidence;
    float cycle_min,cycle_max,cycle_velocity_mean;
    float excursion_deg,observed_period_s,excursion_quality,period_quality;
    uint32_t rejection_flags;
    int64_t cycle_start_us;
    /* Sampling-based resolution estimate, not a calibrated confidence bound. */
    uint32_t timing_resolution_us;
} exo_geometry_event_t;
typedef struct {
    bool initialized,have_flex; int trend; float hi,lo,previous_q,previous2_q;
    int64_t hi_us,lo_us,previous_us,previous2_us,last_flex_us,last_extension_us;
    float period_s,cycle_min,cycle_max; double velocity_integral,time_integral;
    uint64_t event_id; unsigned accepted_cycles;
    int64_t short_flex_us;float short_period_s;
    float accepted_excursion;
    uint32_t hi_resolution_us,lo_resolution_us;
    int64_t hi_start_us,lo_start_us;
} exo_event_validator_t;
exo_geometry_event_t exo_event_validator_update(exo_event_validator_t *,const exo_event_validator_config_t *,int64_t t,float q,float v,float dt);
#endif
