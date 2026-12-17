#ifndef COMMUNICATION_TASK_H
#define COMMUNICATION_TASK_H
#include "sensor_data.h"

void communication_task_init(uint32_t now);
void communication_task_poll(uint32_t now, const sensor_data_t *data, ecu_state_t state);
const can_stats_t *communication_task_stats(void);

/* FreeRTOS task entry point */
void communication_task_entry(void *argument);

#endif
