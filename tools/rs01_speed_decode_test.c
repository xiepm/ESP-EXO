/* Independent RX vectors through the actual driver. No hardware access.
 * The recorded fault's CAN bytes were NOT saved: 0x4829/0xb7d6 below are
 * inverse-derived candidates, not a capture of the historical frame. */
#define main existing_feedback_test_main
#include "phase10_feedback_frames_replay.c"
#undef main

static twai_message_t feedback_frame(unsigned type, unsigned node,
                                     unsigned velocity) {
    twai_message_t f = {.identifier = (type << 24) | (node << 8) | 0xfd,
        .flags = TWAI_MSG_FLAG_EXTD, .data_length_code = 8,
        .data = {0x80, 0x00, velocity >> 8, velocity & 255,
                 0x80, 0x00, 0x01, 0x90}};
    return f;
}

int main(void) {
    reset();
    unsigned count = 0;
    for (unsigned type_index = 0; type_index < 2; ++type_index) {
        for (unsigned side = 0; side < 2; ++side) {
            for (unsigned raw = 0; raw <= 65535; ++raw) {
                twai_message_t f = feedback_frame(type_index ? 24 : 2,
                                                 side ? 0x20 : 0x10, raw);
                exo_actuator_id_t updated = EXO_ACTUATOR_COUNT;
                rs01_feedback_snapshot_t before, actual, other;
                assert(rs01_get_feedback((exo_actuator_id_t)(1-side), &before));
                assert(rs01_process_can_frame(&f, &updated) == RS01_RX_EVENT_FEEDBACK);
                assert(updated == (exo_actuator_id_t)side);
                assert(rs01_get_feedback(updated, &actual));
                assert(rs01_get_feedback((exo_actuator_id_t)(1-side), &other));
                const double expected = -44.0 + 88.0 * raw / 65535.0;
                assert(fabs(actual.sample.velocity_rad_s - expected) < 0.00002);
                assert(other.feedback_count == before.feedback_count);
                assert(other.sample.velocity_rad_s == before.sample.velocity_rad_s);
                ++count;
            }
        }
    }
    printf("PASS %u private RX vectors: all 16-bit codes, type 2/24, both slots\n", count);

    /* Actual rad->degree utility; right direction inversion must happen once. */
    twai_message_t f = feedback_frame(24, 0x20, 0xb7d6);
    assert(rs01_process_can_frame(&f, NULL) == RS01_RX_EVENT_FEEDBACK);
    rs01_feedback_snapshot_t actual;
    assert(rs01_get_feedback(EXO_ACTUATOR_B, &actual));
    const float right_speed = -exo_radians_to_degrees(actual.sample.velocity_rad_s);
    assert(fabsf(right_speed - (-1099.767822265625f)) < 0.001f);
    printf("PASS inverse-derived candidate B7D6 -> %.6f rad/s -> %.6f deg/s\n",
           actual.sample.velocity_rad_s, right_speed);

    /* Invalid destination, truncated payload, RTR and parameter replies cannot
     * replace the previous motion feedback with unrelated data. */
    const uint32_t old_count = actual.feedback_count;
    f.identifier ^= 1;
    assert(rs01_process_can_frame(&f, NULL) == RS01_RX_EVENT_INVALID);
    f.identifier ^= 1; f.data_length_code = 7;
    assert(rs01_process_can_frame(&f, NULL) == RS01_RX_EVENT_INVALID);
    f.data_length_code = 8; f.flags |= TWAI_MSG_FLAG_RTR;
    assert(rs01_process_can_frame(&f, NULL) == RS01_RX_EVENT_INVALID);
    f.flags = TWAI_MSG_FLAG_EXTD; f.identifier = 0x110020fd;
    assert(rs01_process_can_frame(&f, NULL) == RS01_RX_EVENT_PARAMETER);
    assert(rs01_get_feedback(EXO_ACTUATOR_B, &actual));
    assert(actual.feedback_count == old_count);
    puts("PASS malformed/parameter frames cannot overwrite motion feedback");
    return 0;
}
