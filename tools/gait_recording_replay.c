/* Downsampled sensitivity check only. Input: timestamp_us,qL,vL,qR,vR.
 * CSV capture time substitutes for unknown original feedback timestamp; no
 * interpolation or reconstructed 100 Hz samples, no claim of human truth. */
#define main synthetic_test_main
#include "gait_stage1_metrics.c"
#undef main
int main(void) {
    exo_gait_estimator_t e;
    exo_gait_estimate_t g;
    CHECK(exo_gait_estimator_init(&e, &config));
    unsigned seq = 0;
    long long timestamp;
    float ql, vl, qr, vr;
    puts("timestamp_us,left_phase,right_phase,left_quality,right_quality,global_quality,flags");
    while (scanf("%lld,%f,%f,%f,%f", &timestamp, &ql, &vl, &qr, &vr) == 5) {
        exo_sensor_snapshot_t s = {.sequence = ++seq, .captured_us = timestamp, .reset_epoch = 1};
        s.left.joint_sample.position_deg = ql;
        s.left.joint_sample.velocity_deg_s = vl;
        s.right.joint_sample.position_deg = qr;
        s.right.joint_sample.velocity_deg_s = vr;
        s.left.source_timestamp_us = s.right.source_timestamp_us = (uint64_t)timestamp;
        s.left.source_feedback_count = s.right.source_feedback_count = seq;
        if (isfinite(ql) && isfinite(vl))
            s.valid_sensor_mask |= EXO_SENSOR_LEFT_HIP_KINEMATICS;
        if (isfinite(qr) && isfinite(vr))
            s.valid_sensor_mask |= EXO_SENSOR_RIGHT_HIP_KINEMATICS;
        CHECK(exo_gait_estimator_update(&e, &s, &g));
#ifdef GAIT_BASELINE
        float lc = g.confidence_01, rc = g.confidence_01;
#else
        float lc = g.left_confidence_01, rc = g.right_confidence_01;
#endif
        printf("%lld,%.6f,%.6f,%.6f,%.6f,%.6f,%u\n", timestamp,
               (g.valid_flags & EXO_GAIT_VALID_LEFT_PHASE) ? g.left_phase_01 : NAN,
               (g.valid_flags & EXO_GAIT_VALID_RIGHT_PHASE) ? g.right_phase_01 : NAN, lc, rc,
               g.confidence_01, g.quality_flags);
    }
    return 0;
}
