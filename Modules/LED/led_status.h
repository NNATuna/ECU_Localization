#ifndef LED_STATUS_H
#define LED_STATUS_H
#include "sensor_data.h"
void led_status_update(ecu_state_t state, uint32_t now);
#endif
