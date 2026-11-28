#ifndef EXO_BODY_RECORD_H
#define EXO_BODY_RECORD_H
#include "exo_sensors.h"
#include "exo_attitude.h"
#include "exo_observation_runtime.h"
#include <stddef.h>

/* Separate diagnostic stream. No motor command, permission or estimator writes.
 * Fixed explicit LE wire words; never serialize a native C structure. */
#define EXO_BODY_WORDS 192U
#define EXO_BODY_CAPACITY 32U
#define EXO_BODY_HEX_BYTES (EXO_BODY_WORDS*8U+1U)
enum { EXO_BODY_QMI=1U, EXO_BODY_MAG=2U, EXO_BODY_ATTITUDE=4U,
    EXO_BODY_NINE_AXIS=8U, EXO_BODY_MAIN=16U, EXO_BODY_AFO=32U,
    EXO_BODY_NEW_QMI=64U, EXO_BODY_NEW_MAG=128U };
/* NINE_AXIS means bounded host-time skew, not hardware simultaneity. Raw chip
 * axes only. Mounting is explicitly uncalibrated; no waist axes are invented. */
typedef struct {
    exo_sensor_status_t sensors;
    exo_attitude_status_t attitude;
    int64_t published_us;
} exo_body_source_t;
typedef struct { uint32_t word[EXO_BODY_WORDS]; } exo_body_packet_t;
typedef struct { uint32_t session, oldest, latest, overwritten; bool enabled, allocated; } exo_body_bounds_t;
/* Pure packer, useful for replay; source may be NULL. All inputs are read-only. */
void exo_body_record_pack(exo_body_packet_t *,const exo_sensor_snapshot_t *,
    const exo_body_source_t *,const exo_observation_runtime_snapshot_t *,
    const exo_afo_runtime_snapshot_t *);
uint32_t exo_body_record_crc(const exo_body_packet_t *);
void exo_body_record_hex(const exo_body_packet_t *,char out[EXO_BODY_HEX_BYTES]);
/* Allocation once, outside real-time tasks. Stop freezes records, never frees
 * storage while a publisher/capture/reader could be using it. */
bool exo_body_record_start(void);
void exo_body_record_stop(void);
void exo_body_record_bounds(exo_body_bounds_t *);
bool exo_body_record_after(uint32_t session,uint32_t cursor,uint32_t upper,exo_body_packet_t *);
void exo_body_record_publish(const exo_sensor_status_t *,const exo_attitude_status_t *,int64_t published_us);
/* Sole writer: the existing control task, after output handling. */
void exo_body_record_capture(const exo_sensor_snapshot_t *);
#endif
