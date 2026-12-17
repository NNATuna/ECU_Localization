#ifndef CAN_PROTOCOL_V2_H
#define CAN_PROTOCOL_V2_H

#include "can_protocol.h"

#define CAN_V2_VERSION 2U
#define CAN_V2_GROUP_FRAMES 4U

typedef enum {
    CAN_V2_IMU, CAN_V2_MAG, CAN_V2_VSS, CAN_V2_GNSS,
    CAN_V2_HEARTBEAT, CAN_V2_CONFIG, CAN_V2_GROUP_COUNT
} can_v2_kind_t;

extern const uint8_t can_v2_frame_count[CAN_V2_GROUP_COUNT];
extern const uint8_t can_v2_deadline_ms[CAN_V2_GROUP_COUNT];

void can_v2_encode(can_v2_kind_t kind, const sensor_data_t *snapshot, ecu_state_t state,
                   const can_stats_t *stats, uint32_t now, uint8_t cycle,
                   can_frame_t frames[CAN_V2_GROUP_FRAMES]);

typedef struct {
    uint32_t start_ms;
    uint8_t next, sequence, cycle;
} can_v2_assembly_t;

/* Feed frames for one group kind. Return true after a complete matching group. */
bool can_v2_check_frame(can_v2_assembly_t *group, can_v2_kind_t kind,
                        const can_frame_t *frame, uint32_t arrival_ms);
/* False means the delta exceeds the caller's forward window (reset/reorder). */
bool can_v2_unwrap(uint64_t previous, uint32_t low, uint32_t max_delta, uint64_t *out);

#endif
