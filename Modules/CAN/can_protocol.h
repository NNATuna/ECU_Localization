#ifndef CAN_PROTOCOL_H
#define CAN_PROTOCOL_H
#include "sensor_data.h"
#define CAN_PROTOCOL_VERSION 1U
#define CAN_PROTOCOL_FRAMES 8U
typedef struct { uint16_t id; uint8_t dlc; uint8_t data[8]; } can_frame_t;
/* Explicit little-endian encoding. frame index 0..7 => ID 0x200..0x207. */
bool can_protocol_encode(unsigned index, const sensor_data_t *s, ecu_state_t state,
                         const can_stats_t *stats, uint32_t now, uint8_t cycle, can_frame_t *out);
#endif
