#include "can_protocol_v2.h"

#if APP_CAN_V2_ENABLED
const uint8_t can_v2_frame_count[CAN_V2_GROUP_COUNT] = {3U, 2U, 3U, 4U, 1U, 1U};
const uint8_t can_v2_deadline_ms[CAN_V2_GROUP_COUNT] = {10U, 20U, 50U, 100U, 100U, 100U};

static const uint16_t ids[CAN_V2_GROUP_COUNT][CAN_V2_GROUP_FRAMES] = {
    [CAN_V2_IMU] = {0x208U, 0x200U, 0x201U},
    [CAN_V2_MAG] = {0x209U, 0x202U},
    [CAN_V2_VSS] = {0x20aU, 0x206U, 0x20bU},
    [CAN_V2_GNSS] = {0x20cU, 0x203U, 0x204U, 0x205U},
    [CAN_V2_HEARTBEAT] = {0x207U},
    [CAN_V2_CONFIG] = {0x20dU}
};

static void put32(uint8_t *d, uint32_t value)
{
    for (unsigned byte = 0; byte < 4U; ++byte) d[byte] = (uint8_t)(value >> (8U * byte));
}

static void metadata(can_frame_t *frame, uint16_t id, uint32_t us, uint32_t sequence)
{
    *frame = (can_frame_t){.id = id, .dlc = 8U};
    put32(frame->data, us);
    put32(frame->data + 4, sequence);
}

void can_v2_encode(can_v2_kind_t kind, const sensor_data_t *s, ecu_state_t state,
                   const can_stats_t *stats, uint32_t now, uint8_t cycle,
                   can_frame_t frames[CAN_V2_GROUP_FRAMES])
{
    const sensor_timing_t *t = &s->timing;
    switch (kind) {
    case CAN_V2_IMU:
    case CAN_V2_MAG: {
        const bool is_imu = kind == CAN_V2_IMU;
        const sample_timing_t *sample = is_imu ? &t->imu : &t->mag;
        const bool valid = is_imu ? s->imu.info.valid : s->mag.info.valid;
        metadata(&frames[0], ids[kind][0], valid ? sample->output_us : 0U, sample->output_seq);
        can_protocol_encode(is_imu ? 0U : 2U, s, state, stats, now, cycle, &frames[1]);
        frames[1].data[7] = (uint8_t)sample->output_seq;
        if (is_imu) {
            can_protocol_encode(1U, s, state, stats, now, cycle, &frames[2]);
            frames[2].data[7] = (uint8_t)sample->output_seq;
        }
        break;
    }
    case CAN_V2_VSS: {
        const bool estimate = s->vss.info.valid;
        const bool capture = estimate && t->vss_capture_valid;
        const uint8_t tag = (uint8_t)t->vss_estimate_seq;
        metadata(&frames[0], ids[kind][0], estimate ? t->vss_estimate_us : 0U, t->vss_estimate_seq);
        can_protocol_encode(6U, s, state, stats, now, cycle, &frames[1]);
        frames[1].data[3] = tag;
        metadata(&frames[2], ids[kind][2], capture ? t->vss_capture_us : 0U,
                 capture ? t->vss_capture_seq : 0U);
        frames[2].data[7] = tag; /* Capture sequence low24 + estimate tag. */
        break;
    }
    case CAN_V2_GNSS:
        metadata(&frames[0], ids[kind][0], s->gnss.info.valid ? t->gnss_us : 0U,
                 s->gnss.info.sequence | ((uint32_t)cycle << 8U));
        for (unsigned i = 0; i < 3U; ++i)
            can_protocol_encode(3U + i, s, state, stats, now, cycle, &frames[i + 1U]);
        break;
    case CAN_V2_HEARTBEAT:
        can_protocol_encode(7U, s, state, stats, now, cycle, &frames[0]);
        frames[0].data[0] = CAN_V2_VERSION;
        break;
    case CAN_V2_CONFIG:
        frames[0] = (can_frame_t){
            .id = ids[kind][0], .dlc = 8U,
            .data = {CAN_V2_VERSION, t->profile, t->calibration_mask, 0, t->filter_mask,
                     t->quality, APP_SENSOR_CONFIG_REVISION & 0xffU,
                     APP_SENSOR_CONFIG_REVISION >> 8U}
        };
        break;
    default:
        break;
    }
}

bool can_v2_check_frame(can_v2_assembly_t *g, can_v2_kind_t kind,
                        const can_frame_t *frame, uint32_t arrival_ms)
{
    if ((unsigned)kind >= CAN_V2_GROUP_COUNT || frame->dlc != 8U) {
        g->next = 0U;
        return false;
    }
    if (frame->id == ids[kind][0]) {
        g->start_ms = arrival_ms;
        g->sequence = frame->data[4];
        g->cycle = frame->data[5];
        const bool single = can_v2_frame_count[kind] == 1U;
        g->next = single ? 0U : 1U;
        return single && frame->data[0] == CAN_V2_VERSION;
    }
    if (g->next == 0U || frame->id != ids[kind][g->next] ||
        (uint32_t)(arrival_ms - g->start_ms) >= can_v2_deadline_ms[kind]) {
        g->next = 0U;
        return false;
    }
    if (kind == CAN_V2_GNSS) {
        const unsigned offset = g->next == 3U ? 6U : 5U;
        if (frame->data[offset] != g->sequence || frame->data[offset + 1U] != g->cycle) {
            g->next = 0U;
            return false;
        }
    } else {
        const unsigned offset = kind == CAN_V2_VSS && g->next == 1U ? 3U : 7U;
        if (frame->data[offset] != g->sequence) {
            g->next = 0U;
            return false;
        }
    }
    if (++g->next != can_v2_frame_count[kind]) return false;
    g->next = 0U;
    return true;
}

bool can_v2_unwrap(uint64_t previous, uint32_t low, uint32_t max_delta, uint64_t *out)
{
    const uint32_t elapsed = low - (uint32_t)previous;
    if (max_delta > INT32_MAX || elapsed > max_delta || previous > UINT64_MAX - elapsed)
        return false;
    *out = previous + elapsed;
    return true;
}
#endif
