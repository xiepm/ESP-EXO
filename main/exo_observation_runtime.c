#include "exo_observation_runtime.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include <limits.h>
#include <stdlib.h>
#include <string.h>

static exo_motion_observer_t s_observer;
typedef struct {
    exo_afo_observer_t observer;
    exo_afo_runtime_snapshot_t work, published;
} auxiliary_runtime_t;
/* Allocated once at init, never on the 100 Hz path. Optional diagnostics must
 * not consume the remaining static DRAM or fail main-estimator initialization. */
static auxiliary_runtime_t *s_auxiliary;
static exo_observation_runtime_snapshot_t s_work, s_published;
static portMUX_TYPE s_lock=portMUX_INITIALIZER_UNLOCKED;
static bool s_ready;
static exo_phase_estimator_t s_estimator;
static exo_phase_control_t s_control;
static exo_phase_input_cursor_t s_cursor;
static exo_phase_input_policy_t s_policy;
static exo_phase_estimator_input_t s_input;
#ifdef ESP_PLATFORM
_Static_assert(sizeof(s_observer)<=40U*1024U,"First-layer context exceeds the 100 Hz RAM budget");
_Static_assert(sizeof(auxiliary_runtime_t)<=4U*1024U,"Auxiliary AFO exceeds RAM budget");
#endif
bool exo_observation_runtime_init(void) {
    exo_geometry_config_t c;
    exo_motion_observation_default_config(&c);
    bool ready=exo_motion_observer_init(&s_observer,&c);
    if(!s_auxiliary)s_auxiliary=calloc(1,sizeof(*s_auxiliary));
    if(s_auxiliary) {
        memset(s_auxiliary,0,sizeof(*s_auxiliary));
        exo_afo_observer_init(&s_auxiliary->observer);
    }
    memset(&s_work,0,sizeof(s_work));
    memset(&s_cursor,0,sizeof(s_cursor));
    exo_phase_estimator_init(&s_estimator);exo_phase_control_init(&s_control);
    exo_phase_input_default_policy(&s_policy);
    portENTER_CRITICAL(&s_lock);
    memset(&s_published,0,sizeof(s_published));s_ready=ready;
    portEXIT_CRITICAL(&s_lock);
    return ready;
}
void exo_observation_runtime_update(const exo_sensor_snapshot_t *in) {
    if(!s_ready||!in)return;
    int64_t begin=esp_timer_get_time();
    (void)exo_motion_observer_update(&s_observer,in,&s_work.observation);
    if(!exo_phase_estimator_prepare_input(&s_cursor,&s_policy,&s_work.observation,
        in->captured_us,&s_input))memset(&s_input,0,sizeof(s_input));
    (void)exo_phase_estimator_update(&s_estimator,&s_input,&s_work.estimate);
    /* Parallel consumer only: no AFO value is fed into the estimator/control.
     * Uses source dt and runs before, independently of, assistance permission. */
    if(s_auxiliary) {
        int64_t auxiliary_begin=esp_timer_get_time();
        exo_afo_observer_update(&s_auxiliary->observer,in,&s_work.observation,&s_auxiliary->work.observation);
        int64_t auxiliary_elapsed=esp_timer_get_time()-auxiliary_begin;
        s_auxiliary->work.execution_us=auxiliary_elapsed<=0?0:
            (uint64_t)auxiliary_elapsed>UINT32_MAX?UINT32_MAX:(uint32_t)auxiliary_elapsed;
        if(s_auxiliary->work.execution_us>s_auxiliary->work.maximum_execution_us)
            s_auxiliary->work.maximum_execution_us=s_auxiliary->work.execution_us;
    }
    memcpy(s_work.input_rejection_flags,s_input.rejection_flags,sizeof(s_work.input_rejection_flags));
    memset(&s_work.control,0,sizeof(s_work.control));
    int64_t elapsed=esp_timer_get_time()-begin;
    s_work.execution_us=elapsed<=0?0:(uint64_t)elapsed>UINT32_MAX?UINT32_MAX:(uint32_t)elapsed;
    if(s_work.execution_us>s_work.maximum_execution_us)s_work.maximum_execution_us=s_work.execution_us;
    portENTER_CRITICAL(&s_lock);
    s_published=s_work;
    if(s_auxiliary)s_auxiliary->published=s_auxiliary->work;
    portEXIT_CRITICAL(&s_lock);
}
bool exo_observation_runtime_auxiliary_snapshot(exo_afo_runtime_snapshot_t *out) {
    if(!out)return false;
    portENTER_CRITICAL(&s_lock);
    if(s_auxiliary)*out=s_auxiliary->published;
    else {memset(out,0,sizeof(*out));out->allocation_failed=true;}
    bool available=s_ready&&out->observation.source_snapshot_sequence>0;
    portEXIT_CRITICAL(&s_lock);return available;
}
bool exo_observation_runtime_snapshot(exo_observation_runtime_snapshot_t *out) {
    if(!out)return false;
    portENTER_CRITICAL(&s_lock);*out=s_published;
    bool available=s_ready&&out->observation.source_snapshot_sequence>0;
    portEXIT_CRITICAL(&s_lock);return available;
}

bool exo_observation_runtime_prepare_input(exo_phase_input_cursor_t *cursor,
    const exo_phase_input_policy_t *policy,int64_t target,exo_phase_estimator_input_t *out) {
    exo_observation_runtime_snapshot_t snapshot;
    if(!exo_observation_runtime_snapshot(&snapshot)) {
        if(out)memset(out,0,sizeof(*out));
        return false;
    }
    return exo_phase_estimator_prepare_input(cursor,policy,&snapshot.observation,target,out);
}

void exo_observation_runtime_control(const exo_sensor_snapshot_t *in,uint32_t permit,
    bool emergency,exo_gait_estimate_t *gait) {
    if(!s_ready||!in) {if(gait)memset(gait,0,sizeof(*gait));return;}
    exo_phase_control_update(&s_control,in,&s_work.estimate,permit,emergency,&s_work.control);
    exo_phase_control_gait(&s_work.control,gait);
    portENTER_CRITICAL(&s_lock);s_published=s_work;portEXIT_CRITICAL(&s_lock);
}
