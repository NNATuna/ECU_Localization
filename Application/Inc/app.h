#ifndef APP_H
#define APP_H
#include "sensor_data.h"
#include "app_config.h"

void app_init(void);
void app_poll(void);
#if APP_RUNTIME_DIAGNOSTICS
void app_runtime_poll(uint32_t now);
#endif
ecu_state_t app_state(void);
void app_set_state(ecu_state_t new_state);
void app_update_state_and_led(uint32_t now, const sensor_data_t *data);

#if APP_FREERTOS_ENABLED
void app_freertos_init(void);
#endif

#endif
