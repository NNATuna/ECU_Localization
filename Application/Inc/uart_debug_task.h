#ifndef UART_DEBUG_TASK_H
#define UART_DEBUG_TASK_H
#include "sensor_data.h"
#include "app_config.h"

typedef struct { uint32_t sent, busy, errors, truncated; } uart_debug_stats_t;

void uart_debug_task_init(uint32_t now);
void uart_debug_task_poll(uint32_t now, const sensor_data_t *data, ecu_state_t state, const can_stats_t *can);
const uart_debug_stats_t *uart_debug_task_stats(void);

/* FreeRTOS task entry point */
void uart_debug_task_entry(void *argument);

#if APP_UART_RAW_ENABLED
typedef enum {
    RAW_IMU, RAW_MAG, RAW_GNSS, RAW_VSS, RAW_PULSE, RAW_TEMP,
    RAW_ECU, RAW_CAN, RAW_DIAG, RAW_BOOT,
#if APP_SENSOR_PIPELINE_ENABLED
    RAW_CONFIG, RAW_TIMING,
#if APP_UART_EXTENDED_LOG
    RAW_INPUT_IMU, RAW_INPUT_MAG, RAW_INPUT_VSS,
#endif
#endif
    RAW_TYPE_COUNT
} uart_raw_type_t;

/* Bit i marks payload field i as available. Missing fields are sent as NA. */
void uart_raw_enqueue(uart_raw_type_t type, uint64_t time_us, uint16_t present,
                      const uint32_t *fields);
uint64_t sensor_task_raw_time_us(void);
#endif

#endif
