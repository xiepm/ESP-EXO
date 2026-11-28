#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "exo_telemetry.h"
static void check(float left, float right, bool lv, bool rv, uint16_t le, uint16_t re,
                  uint8_t flags) {
    uint16_t seq, l, r;
    uint8_t f;
    exo_telemetry_sample_t sample;
    assert(exo_telemetry_start(20, EXO_TELEMETRY_CHANNEL_GAIT_CONFIDENCE, &seq));
    exo_telemetry_input_t input = {.timestamp_us = 1000000,
                                   .gait_confidence_01 = {left, right, lv, rv}};
    exo_telemetry_push(&input);
    assert(exo_telemetry_pop(&sample));
    assert(exo_telemetry_get_channel_values(&sample, EXO_TELEMETRY_CHANNEL_GAIT_CONFIDENCE, &l, &r,
                                            &f));
    assert(l == le && r == re && f == flags);
}
int main(void) {
    assert(exo_telemetry_init());
    check(.8f, .25f, true, true, 8000, 2500, 3);
    check(.8f, .25f, true, false, 8000, UINT16_MAX, 1);
    check(0, 0, true, true, 0, 0, 3);
    check(NAN, .25f, true, true, UINT16_MAX, 2500, 2);
    check(.8f, 1.1f, true, true, 8000, UINT16_MAX, 1);
    puts("PASS independent confidence telemetry: unequal, missing, zero, NaN, out-of-range");
}
