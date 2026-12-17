#ifndef VSS_H
#define VSS_H
#include "sensor_data.h"

typedef struct {
    uint32_t last_us, period_us, pulses, errors;
    bool have_pulse, have_period;
} vss_capture_t;
typedef struct {
    float metres_per_pulse;
    uint32_t minimum_period_us, stale_us;
    volatile uint32_t last_us, period_us, pulses, capture_errors;
    volatile bool have_pulse, have_period;
    bool configured;
    uint32_t consumed_pulses, consumed_capture_errors, last_sample_us;
    uint32_t previous_periods_us[2];
} vss_t;
bool vss_configure(vss_t *v, float metres_per_pulse, uint32_t minimum_period_us, uint32_t stale_us);
void vss_init(vss_t *v);
/* Caller must provide a genuine microsecond clock and confirmed hardware route. */
void vss_pulse_isr(vss_t *v, uint32_t now_us);
void vss_capture_lost_isr(vss_t *v);
/* Call with the pulse IRQ excluded to take a coherent snapshot. */
vss_capture_t vss_capture_snapshot(const vss_t *v);
void vss_update_from_capture(vss_t *v, const vss_capture_t *capture,
                             uint32_t now_us, uint32_t now_ms, vss_data_t *out);
void vss_update(vss_t *v, uint32_t now_us, uint32_t now_ms, vss_data_t *out);
#endif
