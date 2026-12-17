#ifndef LOG_PROTOCOL_H
#define LOG_PROTOCOL_H

#include <stddef.h>
#include <stdint.h>

#define RESEARCH_SYNC_0 0xa5U
#define RESEARCH_SYNC_1 0x5aU
#define RESEARCH_VERSION 1U
#define RESEARCH_MAX_PAYLOAD 62U
#define RESEARCH_OVERHEAD 19U

enum {
    RESEARCH_IMU = 1U, RESEARCH_CONFIG = 2U, RESEARCH_DIAG = 3U,
    RESEARCH_TIMING = 4U, RESEARCH_BOOT = 5U
};

uint16_t log_crc16(const uint8_t *data, size_t length);
size_t research_frame(uint8_t *out, size_t capacity, uint8_t type, uint32_t seq,
                      uint64_t timestamp, const uint8_t *payload, uint8_t length);

#endif
