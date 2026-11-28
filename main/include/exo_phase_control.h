#ifndef EXO_PHASE_CONTROL_H
#define EXO_PHASE_CONTROL_H
#include "exo_phase_estimator.h"
#include "exo_assist_motion.h"
#include "gait_estimator.h"
#ifdef ESP_PLATFORM
#include "sdkconfig.h"
#endif
#ifndef CONFIG_EXO_PHASE_DIRECT_REFERENCE
#define CONFIG_EXO_PHASE_DIRECT_REFERENCE 0
#endif
/* Encoder-observable movement states, not foot-contact or IMU classification. */
typedef enum {
    EXO_PHASE_MOTION_NO_DATA=0, EXO_PHASE_MOTION_STANDING,
    EXO_PHASE_MOTION_STARTING, EXO_PHASE_MOTION_MOVING,
    EXO_PHASE_MOTION_STOPPING
} exo_phase_motion_t;
enum {
    EXO_PHASE_GATE_UNARMED=1U, EXO_PHASE_GATE_EMERGENCY=2U,
    EXO_PHASE_GATE_INPUT=4U, EXO_PHASE_GATE_ESTIMATE=8U,
    EXO_PHASE_GATE_MOTION=16U, EXO_PHASE_GATE_NEW_ANCHOR=32U
};
typedef struct {
    exo_phase_estimate_side_t estimate;
    exo_phase_motion_t motion;
    bool assist_allowed;
    bool phase_gate_bypassed;
    uint32_t inhibit_reasons, source_age_us;
} exo_phase_control_side_t;
typedef struct {
    int64_t control_us;
    uint32_t sequence, coordinate_epoch, permit_epoch;
    exo_phase_control_side_t side[2];
} exo_phase_control_output_t;
typedef struct {
    exo_assist_motion_t motion[2];
    int64_t last_motion_us[2], moving_since_us[2], rearm_after_us[2], permit_started_us, last_control_us;
    uint32_t permit_epoch, coordinate_epoch;
} exo_phase_control_t;
void exo_phase_control_init(exo_phase_control_t *);
/* Direct-reference test builds copy finite same-snapshot internal phase without
 * estimator readiness, motion or fresh-anchor gates. Input, START and emergency
 * checks remain; downstream motion/power/range/slew protection still applies.
 * Otherwise permission is an independent AND gate, never a quality score.
 * Output validity remains observable while unarmed; assist_allowed gates
 * phase readiness. Downstream motor/range/power/rearm protection still applies.
 * A new START or input fault requires a later accepted same-side anchor. */
void exo_phase_control_update(exo_phase_control_t *,const exo_sensor_snapshot_t *,
    const exo_phase_estimator_output_t *,uint32_t permit_epoch,bool emergency,
    exo_phase_control_output_t *);
/* Existing consumers receive the one authoritative estimate, with explicit
 * estimator identity and hip-flexion origin. No fallback is performed. */
void exo_phase_control_gait(const exo_phase_control_output_t *,exo_gait_estimate_t *);
#endif
