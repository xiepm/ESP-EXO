#ifndef EXO_ASSIST_MOTION_H
#define EXO_ASSIST_MOTION_H
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

/* Position-only walking motion evidence, independent per leg. A +/-0.10 deg
 * play band suppresses small reversals without low-pass lag during sustained
 * motion. Velocity spans >=15 ms (normally 20 ms), never one compressed RX
 * interval. Raw motor speed is retained separately for all safety limits.
 * A confirmed reversal clears old direction immediately. Reacquisition takes
 * 20 ms at nominal 100 Hz; slower sources wait for their next samples.
 * No heap, transport or tunable wire ABI. */
typedef struct {
    float q[8], accepted_q, velocity;
    uint64_t us[8], source_us;
    unsigned count;
    int direction;
    bool initialized;
} exo_assist_motion_t;

static inline void exo_assist_motion_reset(exo_assist_motion_t *s) {
    memset(s, 0, sizeof(*s));
}

static inline void exo_assist_motion_update(exo_assist_motion_t *s, float q, uint64_t us) {
    if (!isfinite(q) || us == 0 || (s->initialized &&
        (us < s->source_us || us - s->source_us > 50000))) {
        exo_assist_motion_reset(s);
        return;
    }
    if (s->initialized && us == s->source_us) return;
    if (!s->initialized) {
        s->initialized = true;
        s->accepted_q = q;
    }
    const float old = s->accepted_q;
    if (q > old + .10f) s->accepted_q = q - .10f;
    else if (q < old - .10f) s->accepted_q = q + .10f;
    const float delta = s->accepted_q - old;
    const int direction = delta > 0 ? 1 : delta < 0 ? -1 : 0;
    if (direction && s->direction && direction != s->direction) {
        s->count = 0;
        s->velocity = 0;
    }
    if (direction) s->direction = direction;
    if (s->count == 8) {
        memmove(s->q, s->q + 1, 7 * sizeof(s->q[0]));
        memmove(s->us, s->us + 1, 7 * sizeof(s->us[0]));
        s->count--;
    }
    s->q[s->count] = s->accepted_q;
    s->us[s->count++] = us;
    s->source_us = us;
    s->velocity = 0;
    /* Prefer the newest baseline >=20 ms old. A 15-20 ms source interval is
     * also usable; no division by a tiny interval after an RX burst. */
    int baseline = -1;
    for (unsigned i = 0; i + 1 < s->count; ++i) {
        const uint64_t age = us - s->us[i];
        if (age >= 20000) baseline = (int)i;
    }
    if (baseline < 0) {
        for (unsigned i = 0; i + 1 < s->count; ++i)
            if (us - s->us[i] >= 15000) baseline = (int)i;
    }
    if (baseline >= 0 && us - s->us[baseline] <= 50000) {
        s->velocity = (s->accepted_q - s->q[baseline]) *
            (1000000.0f / (float)(us - s->us[baseline]));
    }
}
#endif
