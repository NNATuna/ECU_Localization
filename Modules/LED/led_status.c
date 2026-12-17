#include "led_status.h"
#include "app_config.h"
#if APP_LED_ENABLED
#include "main.h"
#endif
void led_status_update(ecu_state_t state, uint32_t now)
{
#if APP_LED_ENABLED
    bool green = state == ECU_RUNNING ? (now % 1000U < 100U) : (now % 500U < 250U);
    bool red = state == ECU_DEGRADED && (now % 500U < 250U);
    HAL_GPIO_WritePin(LED_GREEN_GPIO_Port, LED_GREEN_Pin,
                     green == (bool)APP_LED_ACTIVE_HIGH ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED_RED_GPIO_Port, LED_RED_Pin,
                     red == (bool)APP_LED_ACTIVE_HIGH ? GPIO_PIN_SET : GPIO_PIN_RESET);
#else
    (void)state; (void)now;
#endif
}
