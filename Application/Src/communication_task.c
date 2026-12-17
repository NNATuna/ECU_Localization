#include "communication_task.h"
#include "app_config.h"
#include "can_protocol.h"
#if APP_CAN_V2_ENABLED
#include "can_protocol_v2.h"
#include "sensor_task.h"
#endif
#include "main.h"
#include <string.h>

#if APP_FREERTOS_ENABLED
#include "FreeRTOS.h"
#include "task.h"
#include "sensor_task.h"
#include "app.h"
#endif

static can_stats_t stats;

#if APP_CAN_ENABLED
#include "can.h"
#if APP_CAN_V2_ENABLED
static can_frame_t frames[CAN_V2_GROUP_FRAMES];
static uint32_t sent_at[CAN_V2_GROUP_COUNT], sent_seq[4], group_start;
static bool sent_valid[4], config_sent;
static uint8_t sent_quality, group_budget, frame_count;
#else
static can_frame_t frames[CAN_PROTOCOL_FRAMES];
static uint32_t last_cycle;
#define frame_count CAN_PROTOCOL_FRAMES
#endif
static uint32_t last_recovery;
#if !APP_CAN_V2_ENABLED
static uint32_t pending_since[3];
#endif
static bool pending[3], aborting[3], started, was_bus_off, configured;
static unsigned next_frame;
static uint8_t cycle;

#if APP_CAN_V2_ENABLED
/* Select an eligible group using end-of-read/estimate age and its TX deadline.
 * A group is marked consumed once encoded, including after abort or bus loss. */
static void prepare_v2(uint32_t now, const sensor_data_t *s, ecu_state_t state)
{
    const sensor_timing_t *t = &s->timing;
    const uint32_t seq[] = {t->imu.output_seq, t->mag.output_seq, t->vss_estimate_seq,
                            s->gnss.info.sequence};
    const uint32_t stamps[] = {t->imu.output_us, t->mag.output_us, t->vss_estimate_us};
    const bool valid[] = {s->imu.info.valid, s->mag.info.valid,
                          s->vss.info.valid, s->gnss.info.valid};
    const uint32_t us = (uint32_t)sensor_task_raw_time_us();
    can_v2_kind_t best = CAN_V2_GROUP_COUNT;
    uint32_t best_budget = UINT32_MAX;
    for (can_v2_kind_t kind = CAN_V2_IMU; kind < CAN_V2_GROUP_COUNT; ++kind) {
        uint32_t budget = can_v2_deadline_ms[kind];
        const bool periodic = (uint32_t)(now - sent_at[kind]) >= budget;
        if (kind <= CAN_V2_GNSS) {
            const bool changed = sent_valid[kind] != valid[kind];
            if (kind < CAN_V2_GNSS && valid[kind]) {
                if (!changed && seq[kind] == sent_seq[kind]) continue;
                const uint32_t age_ms = (us - stamps[kind]) / 1000U;
                if (age_ms >= budget) {
                    stats.dropped += can_v2_frame_count[kind];
                    sent_seq[kind] = seq[kind];
                    sent_valid[kind] = true;
                    continue;
                }
                budget -= age_ms;
            } else if (!periodic && !changed &&
                       (kind != CAN_V2_GNSS || seq[kind] == sent_seq[kind])) {
                continue;
            }
        } else if (!periodic &&
                   (kind != CAN_V2_CONFIG || (config_sent && t->quality == sent_quality))) {
            continue;
        }
        if (budget < best_budget) {
            best = kind;
            best_budget = budget;
        }
    }

    if (best == CAN_V2_GROUP_COUNT) return;
    if (best <= CAN_V2_GNSS) {
        sent_seq[best] = seq[best];
        sent_valid[best] = valid[best];
    }
    if (best == CAN_V2_CONFIG) {
        sent_quality = t->quality;
        config_sent = true;
    }
    sent_at[best] = now;
    can_v2_encode(best, s, state, &stats, now, cycle++, frames);
    frame_count = can_v2_frame_count[best];
    group_start = now;
    group_budget = (uint8_t)best_budget;
    next_frame = 0U;
}
#endif

/* TX-only polling design: leave all CAN NVIC/notification interrupts disabled.
 * Read completion flags before clearing them, so tx_ok means actual ACKed TX. */
static void poll_mailboxes(uint32_t now)
{
    unsigned i;
    uint32_t tsr = hcan.Instance->TSR;
    for (i = 0; i < 3U; ++i) {
        uint32_t complete = CAN_TSR_RQCP0 << (8U * i);
        if (!pending[i]) continue;
        if (tsr & complete) {
            if (!aborting[i]) {
                if (tsr & (CAN_TSR_TXOK0 << (8U * i))) {
                    stats.tx_ok++;
                    stats.status = SENSOR_OK;
                } else {
                    stats.tx_error++;
                    stats.status = SENSOR_IO_ERROR;
#if APP_CAN_V2_ENABLED
                    stats.dropped += 1U + frame_count - next_frame;
                    next_frame = frame_count;
#endif
                }
            }
            hcan.Instance->TSR = complete; /* Write-one-to-clear. */
            pending[i] = aborting[i] = false;
        } else if (!aborting[i] &&
#if APP_CAN_V2_ENABLED
                   (uint32_t)(now - group_start) >= group_budget) {
#else
                   (uint32_t)(now - pending_since[i]) >= APP_CAN_TX_TIMEOUT_MS) {
#endif
            HAL_CAN_AbortTxRequest(&hcan, 1UL << i);
            aborting[i] = true;
            stats.tx_error++;
            stats.status = SENSOR_IO_ERROR;
#if APP_CAN_V2_ENABLED
            stats.dropped += 1U + frame_count - next_frame;
            next_frame = frame_count;
#endif
        }
    }
}
#endif

const can_stats_t *communication_task_stats(void) { return &stats; }

void communication_task_init(uint32_t now)
{
    memset(&stats, 0, sizeof(stats));
#if APP_CAN_ENABLED
    memset(pending, 0, sizeof(pending));
    memset(aborting, 0, sizeof(aborting));
#if APP_CAN_V2_ENABLED
    frame_count = 0;
    for (unsigned kind = 0; kind < CAN_V2_GROUP_COUNT; ++kind) sent_at[kind] = now;
    memset(sent_seq, 0, sizeof(sent_seq));
    memset(sent_valid, 0, sizeof(sent_valid));
    config_sent = false;
#else
    last_cycle = now;
#endif
    next_frame = frame_count;
    cycle = 0;
    started = false;
    was_bus_off = false;
    configured = hcan.Init.AutoBusOff == ENABLE && !(hcan.Instance->IER & CAN_IER_TMEIE);
    if (!configured) {
        stats.status = SENSOR_BAD_DATA;
        return;
    }
    started = HAL_CAN_Start(&hcan) == HAL_OK;
    stats.status = started ? SENSOR_STARTING : SENSOR_IO_ERROR;
    if (!started) stats.tx_error++;
    last_recovery = now;
#else
    (void)now;
#endif
}

void communication_task_poll(uint32_t now, const sensor_data_t *data, ecu_state_t state)
{
#if APP_CAN_ENABLED
    unsigned i;
    uint32_t mailbox;
    CAN_TxHeaderTypeDef header = {0};

    if (!configured) return;
    poll_mailboxes(now);

    if (!started) {
        if ((uint32_t)(now - last_recovery) >= APP_CAN_RECOVERY_MS) {
            last_recovery = now;
            started = HAL_CAN_Start(&hcan) == HAL_OK;
            if (!started) stats.tx_error++;
        }
        return;
    }

    if (hcan.Instance->ESR & CAN_ESR_BOFF) {
        if (!was_bus_off) {
            was_bus_off = true;
            stats.bus_off++;
            stats.dropped += frame_count - next_frame;
            next_frame = frame_count;
#if APP_CAN_V2_ENABLED
            for (i = 0; i < 3U; ++i) {
                if (pending[i] && !aborting[i]) {
                    aborting[i] = true;
                    stats.dropped++;
                }
            }
#endif
            HAL_CAN_AbortTxRequest(&hcan, CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);
        }
        stats.status = SENSOR_IO_ERROR;
        return; /* ABOM configured by CubeMX: recovery requires bus recessive bits. */
    }
    was_bus_off = false;

#if APP_CAN_V2_ENABLED
    if (next_frame < frame_count && (uint32_t)(now - group_start) >= group_budget) {
        stats.dropped += frame_count - next_frame;
        next_frame = frame_count;
    }
    for (i = 0; i < 3U; ++i) if (pending[i]) { stats.busy++; return; }
    if (next_frame == frame_count) prepare_v2(now, data, state);
#else
    if ((uint32_t)(now - last_cycle) >= APP_CAN_PERIOD_MS) {
        last_cycle = now;
        stats.dropped += CAN_PROTOCOL_FRAMES - next_frame;
        for (i = 0; i < CAN_PROTOCOL_FRAMES; ++i)
            can_protocol_encode(i, data, state, &stats, now, cycle, &frames[i]);
        cycle++;
        next_frame = 0;
    }
#endif

    if (next_frame >= frame_count) return;

    /* Single outstanding request: avoids a completion/reuse race between the
     * TSR snapshot above and HAL's choice of a newly freed mailbox. */
#if !APP_CAN_V2_ENABLED
    for (i = 0; i < 3U; ++i) if (pending[i]) { stats.busy++; return; }
#endif
    if (!HAL_CAN_GetTxMailboxesFreeLevel(&hcan)) { stats.busy++; return; }

    header.StdId = frames[next_frame].id;
    header.IDE = CAN_ID_STD;
    header.RTR = CAN_RTR_DATA;
    header.DLC = frames[next_frame].dlc;

    if (HAL_CAN_AddTxMessage(&hcan, &header, frames[next_frame].data, &mailbox) != HAL_OK) {
        stats.tx_error++;
        stats.status = SENSOR_IO_ERROR;
#if APP_CAN_V2_ENABLED
        stats.dropped += frame_count - next_frame;
        next_frame = frame_count;
#else
        next_frame++;
#endif
        return;
    }

    for (i = 0; i < 3U; ++i) {
        if (mailbox == (1UL << i)) {
            pending[i] = true;
            aborting[i] = false;
#if !APP_CAN_V2_ENABLED
            pending_since[i] = now;
#endif
        }
    }
    next_frame++;
#else
    (void)now;
    (void)data;
    (void)state;
#endif
}

#if APP_FREERTOS_ENABLED
void communication_task_entry(void *argument)
{
    (void)argument;
    TickType_t xLastWakeTime = xTaskGetTickCount();
#if APP_CAN_V2_ENABLED
    const TickType_t xPeriod = pdMS_TO_TICKS(1U);
#else
    const TickType_t xPeriod = pdMS_TO_TICKS(APP_CAN_PERIOD_MS);
#endif

    for (;;) {
        vTaskDelayUntil(&xLastWakeTime, xPeriod);
        const TickType_t tick = xTaskGetTickCount();
        if ((TickType_t)(tick - xLastWakeTime) >= xPeriod) xLastWakeTime = tick;
        const uint32_t now = HAL_GetTick();

        sensor_data_t snapshot;
        ecu_state_t state = app_state();

        if (sensor_task_get_snapshot(&snapshot, APP_CAN_V2_ENABLED ? 0U : 5U)) {
            communication_task_poll(now, &snapshot, state);
#if APP_CAN_ENABLED && !APP_CAN_V2_ENABLED
            /* Drain remaining frames in the cycle without busy-wait */
            for (int sub = 0; sub < CAN_PROTOCOL_FRAMES; ++sub) {
                if (next_frame >= CAN_PROTOCOL_FRAMES) break;
                vTaskDelay(pdMS_TO_TICKS(1));
                const uint32_t sub_now = HAL_GetTick();
                communication_task_poll(sub_now, &snapshot, state);
            }
#endif
        }
    }
}
#endif
