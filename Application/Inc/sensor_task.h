#ifndef SENSOR_TASK_H
#define SENSOR_TASK_H
#include "sensor_data.h"
#include <stdbool.h>

void sensor_task_init(uint32_t now);
/* Allocate RTOS objects only after all blocking HAL boot operations finish. */
void sensor_task_sync_init(void);
/* Owns TIM3 update/capture flags together to resolve capture at rollover. */
void sensor_task_vss_timer_isr(void);
void sensor_task_poll(uint32_t now);
const sensor_data_t *sensor_task_data(void); /* Direct pointer for cooperative / single-thread */

/* Thread-safe snapshot copy: locks mutex, copies data to out_snapshot, unlocks mutex */
bool sensor_task_get_snapshot(sensor_data_t *out_snapshot, uint32_t timeout_ms);

/* FreeRTOS task entry point */
void sensor_task_entry(void *argument);

/* Probe non-reserved 7-bit addresses (0x08..0x77), up to max_count results.
   Call before scheduler start to avoid concurrent access by SensorTask. */
uint8_t sensor_task_i2c_scan(uint8_t *found, uint8_t max_count);

/* ISR hook for GNSS DMA / UART IDLE line event notification */
void sensor_task_gnss_dma_event_isr(void);
#if APP_UART_RAW_ENABLED || APP_SENSOR_PIPELINE_ENABLED || APP_RUNTIME_DIAGNOSTICS
uint64_t sensor_task_raw_time_us(void);
#endif

#endif
