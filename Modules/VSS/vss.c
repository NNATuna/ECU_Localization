#include "vss.h"
#include <math.h>
#include <string.h>
void vss_init(vss_t *v) { memset(v, 0, sizeof(*v)); }
bool vss_configure(vss_t *v, float metres_per_pulse, uint32_t minimum_period_us, uint32_t stale_us)
{
    vss_init(v);
    if (!isfinite(metres_per_pulse) || metres_per_pulse <= 0.0f ||
        !minimum_period_us || stale_us <= minimum_period_us || stale_us > INT32_MAX) return false;
    v->metres_per_pulse = metres_per_pulse;
    v->minimum_period_us = minimum_period_us; v->stale_us = stale_us;
    v->configured = true;
    return true;
}
void vss_pulse_isr(vss_t *v, uint32_t now_us)
{
    uint32_t period;
    if (!v->configured) return;
    if (!v->have_pulse) { v->last_us = now_us; v->have_pulse = true; v->pulses++; return; }
    period = now_us - v->last_us;
    if (period < v->minimum_period_us) return;
    v->last_us = now_us; v->pulses++;
    v->period_us = period;
    v->have_period = period < v->stale_us;
}

void vss_capture_lost_isr(vss_t *v)
{
    v->capture_errors++;
    /* Reacquire from two edges whose timestamps are known. */
    v->have_pulse = false;
    v->have_period = false;
}

static uint32_t median_period(uint32_t a, uint32_t b, uint32_t newest)
{
    const uint32_t low = a < b ? a : b;
    const uint32_t high = a < b ? b : a;
    if (newest < low) return low;
    if (newest > high) return high;
    return newest;
}

vss_capture_t vss_capture_snapshot(const vss_t *v)
{
    return (vss_capture_t){v->last_us, v->period_us, v->pulses, v->capture_errors,
                           v->have_pulse, v->have_period};
}

void vss_update_from_capture(vss_t *v, const vss_capture_t *c,
                             uint32_t now_us, uint32_t now_ms, vss_data_t *out)
{
    if (!v->configured) { out->info.valid = false; out->info.status = SENSOR_NOT_CONFIGURED; return; }
    const uint32_t capture_errors = c->errors - v->consumed_capture_errors;
    out->info.errors += capture_errors;
    v->consumed_capture_errors = c->errors;
    out->pulses = c->pulses;
    const uint32_t pulse_age_us = now_us - c->last_us;
    if (c->have_pulse && pulse_age_us >= v->stale_us) {
        out->info.valid = false; out->info.status = SENSOR_STALE;
    } else if (c->have_period && v->consumed_pulses != c->pulses) {
        const uint32_t period_us = c->period_us;
        if (!out->info.valid || v->previous_periods_us[0] == 0U ||
            (uint32_t)(c->last_us - v->last_sample_us) >= v->stale_us) {
            v->previous_periods_us[0] = period_us;
            v->previous_periods_us[1] = period_us;
        }
        const uint32_t filtered_us = median_period(v->previous_periods_us[0],
                                                   v->previous_periods_us[1], period_us);
        v->previous_periods_us[0] = v->previous_periods_us[1];
        v->previous_periods_us[1] = period_us;
        out->speed_mps = v->metres_per_pulse * 1000000.0f / (float)filtered_us;
        if (isfinite(out->speed_mps)) {
#if APP_UART_RAW_ENABLED
            out->filtered_period_us = filtered_us;
#endif
            v->last_sample_us = c->last_us;
            sample_accept(&out->info, now_ms - pulse_age_us / 1000U);
        } else {
            out->info.valid = false; out->info.status = SENSOR_BAD_DATA; out->info.errors++;
        }
    } else if (out->info.valid) {
        /* An overcapture or a lone edge never refreshes the last estimate. */
        if ((uint32_t)(now_us - v->last_sample_us) >= v->stale_us) {
            out->info.valid = false;
            out->info.status = SENSOR_STALE;
        }
    } else if (!c->have_pulse && capture_errors != 0U) {
        out->info.status = SENSOR_IO_ERROR;
    } else if (!c->have_period && (c->have_pulse || out->info.status == SENSOR_NOT_CONFIGURED)) {
        out->info.status = SENSOR_STARTING;
    }
    v->consumed_pulses = c->pulses;
}

void vss_update(vss_t *v, uint32_t now_us, uint32_t now_ms, vss_data_t *out)
{
    const vss_capture_t capture = vss_capture_snapshot(v);
    vss_update_from_capture(v, &capture, now_us, now_ms, out);
}
