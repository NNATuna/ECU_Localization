#include "app.h"
#include "sensor_task.h"
#include "communication_task.h"
#include "uart_debug_task.h"
#include "led_status.h"
#include "main.h"

#if APP_FREERTOS_ENABLED
#include "FreeRTOS.h"
#include "task.h"
static TaskHandle_t sensor_task_handle = NULL;
static TaskHandle_t comm_task_handle = NULL;
static TaskHandle_t debug_task_handle = NULL;
#endif

static ecu_state_t state;
static uint32_t boot_ms;

#if APP_RUNTIME_DIAGNOSTICS
/* Read these from the debugger during the dedicated instrumentation build. */
volatile struct {
    uint32_t heap_free_bytes, heap_min_bytes, cpu_permille;
    uint32_t stack_sensor_words, stack_comm_words, stack_debug_words;
    uint32_t task_count, idle_stack_words, fault;
    TaskHandle_t fault_task;
} app_runtime_stats;

uint32_t app_runtime_time_us(void)
{
    return (uint32_t)sensor_task_raw_time_us();
}

void vApplicationStackOverflowHook(TaskHandle_t task, char *name)
{
    (void)name;
    app_runtime_stats.fault_task = task;
    app_runtime_stats.fault = 1U;
    Error_Handler();
}

void vApplicationMallocFailedHook(void)
{
    app_runtime_stats.fault = 2U;
    Error_Handler();
}

void app_runtime_poll(uint32_t now)
{
    static uint32_t last_ms, previous_total, previous_idle;
    if ((uint32_t)(now - last_ms) < 1000U) return;
    last_ms = now;
    app_runtime_stats.heap_free_bytes = xPortGetFreeHeapSize();
    app_runtime_stats.heap_min_bytes = xPortGetMinimumEverFreeHeapSize();
    app_runtime_stats.stack_sensor_words = uxTaskGetStackHighWaterMark(sensor_task_handle);
    app_runtime_stats.stack_comm_words = uxTaskGetStackHighWaterMark(comm_task_handle);
    app_runtime_stats.stack_debug_words = uxTaskGetStackHighWaterMark(debug_task_handle);

    TaskStatus_t tasks[8];
    uint32_t total;
    const TaskHandle_t idle = xTaskGetIdleTaskHandle();
    const UBaseType_t task_count = uxTaskGetSystemState(tasks, 8U, &total);
    app_runtime_stats.task_count = task_count;
    for (UBaseType_t i = 0; i < task_count; ++i) {
        if (tasks[i].xHandle != idle) continue;
        app_runtime_stats.idle_stack_words = tasks[i].usStackHighWaterMark;
        const uint32_t elapsed = total - previous_total;
        const uint32_t idle_time = tasks[i].ulRunTimeCounter - previous_idle;
        if (elapsed && idle_time <= elapsed)
            app_runtime_stats.cpu_permille = 1000U - (uint32_t)((uint64_t)idle_time * 1000U / elapsed);
        previous_total = total;
        previous_idle = tasks[i].ulRunTimeCounter;
        break;
    }
}
#endif

ecu_state_t app_state(void) { return state; }
void app_set_state(ecu_state_t new_state) { state = new_state; }

void app_update_state_and_led(uint32_t now, const sensor_data_t *data)
{
    if ((uint32_t)(now - boot_ms) >= 500U) {
        state = (data->imu.info.valid && data->mag.info.valid && data->gnss.info.valid &&
                 communication_task_stats()->status == SENSOR_OK) ? ECU_RUNNING : ECU_DEGRADED;
    }
    led_status_update(state, now);
}

#if APP_FREERTOS_ENABLED
void app_freertos_init(void)
{
    BaseType_t ret;
    sensor_task_sync_init();

    ret = xTaskCreate(sensor_task_entry,
                      "SensorTask",
                      APP_TASK_SENSOR_STACK_WORDS,
                      NULL,
                      APP_TASK_SENSOR_PRIO,
                      &sensor_task_handle);
    if (ret != pdPASS) { Error_Handler(); }

    ret = xTaskCreate(communication_task_entry,
                      "CommTask",
                      APP_TASK_COMM_STACK_WORDS,
                      NULL,
                      APP_TASK_COMM_PRIO,
                      &comm_task_handle);
    if (ret != pdPASS) { Error_Handler(); }

    ret = xTaskCreate(uart_debug_task_entry,
                      "DebugTask",
                      APP_TASK_DEBUG_STACK_WORDS,
                      NULL,
                      APP_TASK_DEBUG_PRIO,
                      &debug_task_handle);
    if (ret != pdPASS) { Error_Handler(); }

    /* main.c starts the scheduler through the CubeMX CMSIS-RTOS wrapper. */
}
#endif

void app_init(void)
{
    boot_ms = HAL_GetTick();
    state = ECU_STARTING;
    sensor_task_init(boot_ms);
    communication_task_init(boot_ms);
    uart_debug_task_init(boot_ms);

#if APP_FREERTOS_ENABLED
    app_freertos_init();
#endif
}

void app_poll(void)
{
    uint32_t now = HAL_GetTick();
    const sensor_data_t *data;
    sensor_task_poll(now);
    data = sensor_task_data();
    app_update_state_and_led(now, data);
    communication_task_poll(now, data, state);
    uart_debug_task_poll(now, data, state, communication_task_stats());
}
