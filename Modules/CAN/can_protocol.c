#include "can_protocol.h"
#include <limits.h>
#include <math.h>
#include <string.h>
static void put16(uint8_t *p, uint16_t n) { p[0] = (uint8_t)n; p[1] = (uint8_t)(n >> 8); }
static void put32(uint8_t *p, uint32_t n)
{
    unsigned i;
    for (i = 0; i < 4U; ++i) p[i] = (uint8_t)(n >> (8U * i));
}
static uint16_t scaled(float value, float scale, bool valid)
{
    float n = value * scale;
    if (!valid || !isfinite(n)) return 0x8000U;
    if (n > 32767.0f) n = 32767.0f;
    if (n < -32767.0f) n = -32767.0f;
    return (uint16_t)(int16_t)(n >= 0.0f ? n + 0.5f : n - 0.5f);
}
static void vector(can_frame_t *f, vector3_t v, float scale, const sample_info_t *info)
{
    put16(f->data, scaled(v.x, scale, info->valid));
    put16(f->data + 2, scaled(v.y, scale, info->valid));
    put16(f->data + 4, scaled(v.z, scale, info->valid));
    f->data[6] = (uint8_t)info->status;
    f->data[7] = info->sequence;
}
bool can_protocol_encode(unsigned index, const sensor_data_t *s, ecu_state_t state,
                         const can_stats_t *stats, uint32_t now, uint8_t cycle, can_frame_t *f)
{
    if (!s || !stats || !f || index >= CAN_PROTOCOL_FRAMES) return false;
    memset(f, 0, sizeof(*f)); f->id = (uint16_t)(0x200U + index); f->dlc = 8;
    switch (index) {
    case 0: vector(f, s->imu.accel_g, 1000.0f, &s->imu.info); break;
    case 1: vector(f, s->imu.gyro_dps, 10.0f, &s->imu.info); break;
    case 2: vector(f, s->mag.field_ut, 10.0f, &s->mag.info); break;
    case 3: case 4:
        put32(f->data, s->gnss.info.valid && s->gnss.fix ?
              (uint32_t)(index == 3U ? s->gnss.latitude_e7 : s->gnss.longitude_e7) : 0x80000000UL);
        f->data[4] = (uint8_t)s->gnss.info.status; f->data[5] = s->gnss.info.sequence;
        f->data[6] = cycle;
        if (s->gnss.info.valid) {
            uint32_t age = (now - s->gnss.info.updated_ms) / 100U;
            f->data[7] = age > 254U ? 254U : (uint8_t)age;
        } else f->data[7] = 255U;
        break;
    case 5:
        f->data[0] = (uint8_t)s->gnss.info.status;
        f->data[1] = s->gnss.info.valid && s->gnss.fix ? 1U : 0U;
        f->data[2] = s->gnss.quality_valid ? s->gnss.fix_quality : 255U;
        f->data[3] = s->gnss.quality_valid ? s->gnss.satellites : 255U;
        put16(f->data + 4, s->gnss.quality_valid ? s->gnss.hdop_centi : UINT16_MAX);
        f->data[6] = s->gnss.info.sequence; f->data[7] = cycle;
        break;
    case 6:
        if (s->vss.info.valid && isfinite(s->vss.speed_mps) && s->vss.speed_mps >= 0.0f) {
            float speed = s->vss.speed_mps * 100.0f;
            put16(f->data, speed >= 65534.0f ? 65534U : (uint16_t)(speed + 0.5f));
        } else put16(f->data, UINT16_MAX);
        f->data[2] = (uint8_t)s->vss.info.status; f->data[3] = s->vss.info.sequence;
        put32(f->data + 4, s->vss.pulses);
        break;
    default:
        f->data[0] = CAN_PROTOCOL_VERSION; f->data[1] = (uint8_t)state;
        f->data[2] = (uint8_t)stats->status; f->data[3] = cycle;
        put32(f->data + 4, now);
        break;
    }
    return true;
}
