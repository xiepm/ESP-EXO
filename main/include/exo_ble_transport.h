#pragma once
#include <stdint.h>
#include <stdbool.h>
#define EXO_BLE_TELEMETRY_MAX_AGE_MS 250U
/* Batch only after client opt-in. Every chunk is complete 20-byte v1 frames. */
static inline uint8_t exo_ble_telemetry_batch_capacity(uint16_t mtu, bool batch) {
    if (!batch || mtu < 43U) return 1U;
    uint16_t n = (mtu - 3U) / 20U;
    return (uint8_t)(n > 7U ? 7U : n);
}
/* A short yield for legacy MTU23, not a per-channel 10ms throughput ceiling. */
static inline uint32_t exo_ble_telemetry_gap_ms(uint8_t rate_hz, uint16_t mask) {
    (void)rate_hz; (void)mask; return 1U;
}

/* Optional trace pages must yield the next waveform slot, even under backpressure.
 * Reserve 10 ms for scheduling the next sample; all pages share this deadline. */
static inline uint32_t exo_ble_telemetry_detail_budget_ms(uint8_t rate_hz) {
    uint32_t period=rate_hz?1000U/rate_hz:100U;
    return period>EXO_BLE_TELEMETRY_MAX_AGE_MS?EXO_BLE_TELEMETRY_MAX_AGE_MS:
        period>10U?period-10U:1U;
}
