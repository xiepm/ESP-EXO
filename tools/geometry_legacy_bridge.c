/* Host-only batch adapter around the unchanged production C gait estimator. */
#include <math.h>
#include <stddef.h>
#include "gait_estimator.h"
int geometry_legacy_batch(size_t n, const double *time_s, const double *q,
                          const double *velocity, double *phase) {
    const exo_gait_estimator_config_t config = {
        .filter_alpha=.25f, .trend_velocity_threshold_deg_s=5,
        .motion_velocity_threshold_deg_s=4, .minimum_excursion_deg=6,
        .minimum_period_s=.5f, .maximum_period_s=3,
        .minimum_event_interval_s=.15f, .period_ewma_alpha=.25f,
        .unstable_period_fraction=.35f, .bilateral_period_tolerance_fraction=.25f,
        .minimum_bilateral_phase_separation=.15f, .standing_timeout_us=1500000,
        .phase_timeout_margin_us=300000, .lock_period_count=2};
    exo_gait_estimator_t state;
    if (!exo_gait_estimator_init(&state,&config)) return 0;
    for (size_t i=0;i<n;++i) {
        exo_sensor_snapshot_t s={0};
        s.sequence=(uint32_t)i+1;s.reset_epoch=1;
        s.captured_us=1000000+(int64_t)llround((time_s[i]-time_s[0])*1e6);
        for (int leg=0;leg<2;++leg) {
            exo_sensor_joint_snapshot_t *j=leg?&s.right:&s.left;
            j->source_timestamp_us=(uint64_t)s.captured_us;
            j->source_feedback_count=(uint32_t)i+1;
            j->joint_sample.position_deg=(float)q[2*i+leg];
            j->joint_sample.velocity_deg_s=(float)velocity[2*i+leg];
            if (isfinite(q[2*i+leg])&&isfinite(velocity[2*i+leg]))
                s.valid_sensor_mask|=leg?EXO_SENSOR_RIGHT_HIP_KINEMATICS:EXO_SENSOR_LEFT_HIP_KINEMATICS;
        }
        exo_gait_estimate_t g;
        if (!exo_gait_estimator_update(&state,&s,&g))return 0;
        phase[2*i]=(g.valid_flags&EXO_GAIT_VALID_LEFT_PHASE)?g.left_phase_01:NAN;
        phase[2*i+1]=(g.valid_flags&EXO_GAIT_VALID_RIGHT_PHASE)?g.right_phase_01:NAN;
    }
    return 1;
}
