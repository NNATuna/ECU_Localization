#include "log_protocol.h"
#include <string.h>

uint16_t log_crc16(const uint8_t *data, size_t length)
{
    uint16_t crc = 0xffffU;
    while (length--) {
        crc ^= (uint16_t)*data++ << 8;
        for (unsigned bit = 0; bit < 8U; ++bit) {
            const uint16_t polynomial = (crc & 0x8000U) ? 0x1021U : 0U;
            crc = (uint16_t)((crc << 1) ^ polynomial);
        }
    }
    return crc;
}

size_t research_frame(uint8_t *out, size_t capacity, uint8_t type, uint32_t seq,
                      uint64_t timestamp, const uint8_t *payload, uint8_t length)
{
    if (out == NULL || payload == NULL || length > RESEARCH_MAX_PAYLOAD ||
        capacity < RESEARCH_OVERHEAD + length || type < RESEARCH_IMU || type > RESEARCH_BOOT)
        return 0;
    out[0] = RESEARCH_SYNC_0;
    out[1] = RESEARCH_SYNC_1;
    out[2] = RESEARCH_VERSION;
    out[3] = type;
    out[4] = length;
    for (unsigned i = 0; i < 4U; ++i) out[5U + i] = (uint8_t)(seq >> (8U * i));
    for (unsigned i = 0; i < 8U; ++i) out[9U + i] = (uint8_t)(timestamp >> (8U * i));
    memcpy(out + 17U, payload, length);
    const uint16_t crc = log_crc16(out + 2U, 15U + length);
    out[17U + length] = (uint8_t)crc;
    out[18U + length] = (uint8_t)(crc >> 8U);
    return RESEARCH_OVERHEAD + length;
}
