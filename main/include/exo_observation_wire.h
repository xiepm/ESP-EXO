#ifndef EXO_OBSERVATION_WIRE_H
#define EXO_OBSERVATION_WIRE_H
#include "exo_motion_observation.h"
/* Schema 1: page 0 status, pages 1..7 left, 8..14 right. Six LE u16 words.
 * Page 0 word 0 identifies observation semantics (1 historical, 2 unanchored B
 * with modelled filter timing). This projection omits the full C provenance.
 * State: 0 compiled out, 1 awaiting publication, 2 published (not phase validity).
 * Timestamps: modulo 2^32 milliseconds. Durations saturate at 65535 ms.
 * Unit values: 0..10000, unavailable=65535. Signed values: unavailable=0x8000.
 * This is an instantaneous observation, not an event log or control input. */
bool exo_observation_wire_pack(const exo_motion_observation_t *,uint8_t state,
                               uint8_t page,uint16_t words[6]);
#endif
