#include "sensor_task.h"
#include "app_config.h"
#include "mpu6050.h"
#include "hmc5883l.h"
#include "gnss.h"
#include "vss.h"
#include "tim.h"
#include "app.h"
#include "uart_debug_task.h"
#if APP_SENSOR_PIPELINE_ENABLED
#include "sensor_pipeline.h"
#endif
#include <string.h>

#if APP_FREERTOS_ENABLED
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
static SemaphoreHandle_t sensor_mutex = NULL;
static TaskHandle_t sensor_task_handle = NULL;
#endif

#if APP_I2C_ENABLED
#include "i2c.h"
static mpu6050_t imu;
static hmc5883l_t mag;
static uint32_t imu_attempt, mag_attempt, imu_read, mag_read, imu_ready, mag_ready;

static void i2c_recovery_delay(void)
{
    /* Keep each GPIO clock phase safely longer than the I2C minimum. */
    for (volatile uint32_t i = 0; i < 1000U; ++i) { __NOP(); }
}

void sensor_task_i2c_recover(void)
{
    GPIO_InitTypeDef gpio = {0};
    const uint16_t scl = GPIO_PIN_6;
    const uint16_t sda = GPIO_PIN_7;

    /* A slave may hold SDA low after an interrupted transfer. Release I2C1
       before clocking it out through open-drain GPIOs. Never drive either
       line high against another device. */
    HAL_I2C_DeInit(&hi2c1);
    HAL_GPIO_WritePin(GPIOB, scl | sda, GPIO_PIN_SET);
    gpio.Pin = scl | sda;
    gpio.Mode = GPIO_MODE_OUTPUT_OD;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &gpio);
    i2c_recovery_delay();

    if (HAL_GPIO_ReadPin(GPIOB, scl) == GPIO_PIN_SET &&
        HAL_GPIO_ReadPin(GPIOB, sda) == GPIO_PIN_RESET) {
        for (unsigned pulse = 0; pulse < 9U; ++pulse) {
            HAL_GPIO_WritePin(GPIOB, scl, GPIO_PIN_RESET);
            i2c_recovery_delay();
            HAL_GPIO_WritePin(GPIOB, scl, GPIO_PIN_SET);
            i2c_recovery_delay();
            if (HAL_GPIO_ReadPin(GPIOB, scl) == GPIO_PIN_RESET ||
                HAL_GPIO_ReadPin(GPIOB, sda) == GPIO_PIN_SET) break;
        }

        if (HAL_GPIO_ReadPin(GPIOB, scl) == GPIO_PIN_SET &&
            HAL_GPIO_ReadPin(GPIOB, sda) == GPIO_PIN_SET) {
            HAL_GPIO_WritePin(GPIOB, scl, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(GPIOB, sda, GPIO_PIN_RESET);
            i2c_recovery_delay();
            HAL_GPIO_WritePin(GPIOB, scl, GPIO_PIN_SET);
            i2c_recovery_delay();
            HAL_GPIO_WritePin(GPIOB, sda, GPIO_PIN_SET); /* STOP */
            i2c_recovery_delay();
        }
    }

    MX_I2C1_Init();
}

uint8_t sensor_task_i2c_scan(uint8_t *found, uint8_t max_count)
{
    uint8_t count = 0;
    if (found == NULL || max_count == 0) return 0;
    /* Skip reserved 7-bit addresses. Call before scheduler start: this bus
       is otherwise owned by SensorTask. */
    for (uint8_t addr = 0x08U; addr <= 0x77U; ++addr) {
        if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(addr << 1), 1, 10) == HAL_OK) {
            found[count++] = addr;
            if (count >= max_count) break;
        }
    }
    return count;
}
#endif

#if APP_GNSS_ENABLED
#include "usart.h"
static gnss_receiver_t receiver;
static uint32_t rx_attempt, gnss_start;

#if APP_GNSS_DMA_ENABLED
static uint8_t gnss_dma_buf[APP_GNSS_DMA_BUF_SIZE];
static uint32_t gnss_dma_tail;
static volatile uint32_t gnss_dma_wraps;
static volatile bool gnss_dma_started;

static uint32_t gnss_dma_head(void)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    uint32_t wraps = gnss_dma_wraps;
    uint32_t remaining = __HAL_DMA_GET_COUNTER(huart1.hdmarx);
    if (__HAL_DMA_GET_FLAG(huart1.hdmarx, DMA_FLAG_TC5)) {
        ++wraps;
        remaining = __HAL_DMA_GET_COUNTER(huart1.hdmarx);
        if (remaining == 0U) remaining = APP_GNSS_DMA_BUF_SIZE;
    }
    __set_PRIMASK(mask);
    return wraps * APP_GNSS_DMA_BUF_SIZE + APP_GNSS_DMA_BUF_SIZE - remaining;
}
#else
static uint8_t rx_byte;
static volatile bool rx_armed;
#endif

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart != &huart1) return;
#if APP_GNSS_DMA_ENABLED
    gnss_dma_wraps++;
    sensor_task_gnss_dma_event_isr();
#else
    gnss_rx_byte_isr(&receiver, rx_byte, HAL_GetTick());
    rx_armed = HAL_UART_Receive_IT(&huart1, &rx_byte, 1) == HAL_OK;
#endif
}

void HAL_UART_RxHalfCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart != &huart1) return;
#if APP_GNSS_DMA_ENABLED
    sensor_task_gnss_dma_event_isr();
#endif
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (uart != &huart1) return;
    receiver.rx_errors++;
#if APP_GNSS_DMA_ENABLED
    gnss_dma_started = false;
#else
    /* Main loop aborts/rearms after HAL has completed its error handling. */
    rx_armed = false;
#endif
}
#endif

static sensor_data_t data;
#if APP_FREERTOS_ENABLED
static sensor_data_t published_data;
#endif
static vss_t vss;
#if APP_SENSOR_PIPELINE_ENABLED
static sensor_pipeline_t pipeline;
static vss_data_t vss_input;
static uint32_t last_vss_estimate;
static volatile uint32_t capture_seq;
#if APP_I2C_ENABLED
static bool mag_retry;
#endif
#endif
#if APP_UART_RAW_ENABLED || APP_SENSOR_PIPELINE_ENABLED || APP_RUNTIME_DIAGNOSTICS
typedef uint64_t timer_us_t;
#else
typedef uint32_t timer_us_t;
#endif
static volatile timer_us_t vss_timer_base_us;

/* TIM3 is dedicated to VSS. Service faster than one 65.536 ms wrap.
 * Capture is classified against CNT when an update is also pending, so an
 * edge immediately before wrap remains in the previous timer epoch. */
void sensor_task_vss_timer_isr(void)
{
    uint32_t flags = TIM3->SR;
    uint32_t capture = TIM3->CCR3;
    uint32_t counter = TIM3->CNT;
    timer_us_t base = vss_timer_base_us;
    TIM3->SR = ~(flags & (TIM_SR_UIF | TIM_SR_CC3IF | TIM_SR_CC3OF));
    if (flags & TIM_SR_UIF) vss_timer_base_us = base + 65536U;
    if (flags & TIM_SR_CC3OF) {
        vss_capture_lost_isr(&vss);
#if APP_UART_RAW_ENABLED
        const uint32_t fields[] = {0, 0, 2, vss.capture_errors, vss.pulses};
        const timer_us_t now = vss_timer_base_us + counter;
        uart_raw_enqueue(RAW_PULSE, now, 0x1eU, fields);
#endif
    } else if (flags & TIM_SR_CC3IF) {
        if ((flags & TIM_SR_UIF) && capture <= counter) base += 65536U;
#if APP_UART_RAW_ENABLED || APP_SENSOR_PIPELINE_ENABLED
        const bool have_period = vss.have_pulse;
        const uint32_t period = (uint32_t)(base + capture) - vss.last_us;
        const bool accepted = have_period && period >= vss.minimum_period_us &&
                              period < vss.stale_us;
#endif
        vss_pulse_isr(&vss, (uint32_t)(base + capture));
#if APP_SENSOR_PIPELINE_ENABLED
        if (accepted) capture_seq++;
#endif
#if APP_UART_RAW_ENABLED
        const uint32_t reason = !have_period ? 3U : period < vss.minimum_period_us ? 1U :
                                accepted ? 0U : 4U;
        const uint32_t fields[] = {period, accepted, reason, vss.capture_errors, vss.pulses};
        uart_raw_enqueue(RAW_PULSE, base + capture, have_period ? 0x1fU : 0x1eU, fields);
#endif
    }
}

/* Caller masks interrupts so base, pending update, and counter agree. */
static timer_us_t vss_now_us(void)
{
    timer_us_t base = vss_timer_base_us;
    uint32_t counter = TIM3->CNT;
    if (TIM3->SR & TIM_SR_UIF) {
        base += 65536U;
        counter = TIM3->CNT;
    }
    return base + counter;
}

#if APP_UART_RAW_ENABLED || APP_SENSOR_PIPELINE_ENABLED || APP_RUNTIME_DIAGNOSTICS
uint64_t sensor_task_raw_time_us(void)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const uint64_t now = vss_now_us();
    __set_PRIMASK(mask);
    return now;
}
#endif

#if APP_UART_RAW_ENABLED
#if APP_UART_MODE == UART_RAW_TO_ESP
static uint32_t raw_milli(float value)
{
    return (uint32_t)(int32_t)(value * 1000.0f);
}
#endif

#if APP_I2C_ENABLED
static void imu_record(uart_raw_type_t type, const imu_data_t *sample,
                       sensor_status_t result, uint64_t t_us, bool include_counts)
{
    const bool valid = result == SENSOR_OK;
    const uint32_t fields[] = {
        sample->accel_raw[0], sample->accel_raw[1], sample->accel_raw[2],
        sample->gyro_raw[0], sample->gyro_raw[1], sample->gyro_raw[2],
#if APP_UART_MODE != UART_RESEARCH
        raw_milli(sample->accel_g.x), raw_milli(sample->accel_g.y), raw_milli(sample->accel_g.z),
        raw_milli(sample->gyro_dps.x), raw_milli(sample->gyro_dps.y), raw_milli(sample->gyro_dps.z),
#else
        0U, 0U, 0U, 0U, 0U, 0U,
#endif
        sample->temp_raw, valid, result
    };
    uint16_t present = valid ? 0x6fc0U : 0x6000U;
    if (include_counts && (valid || sample->raw_available)) present |= 0x103fU;
    uart_raw_enqueue(type, t_us, present, fields);
}

static void temperature_record(const imu_data_t *sample, sensor_status_t result, uint64_t t_us)
{
    static uint64_t last_temp_us;
    if (last_temp_us == 0U || t_us - last_temp_us >= 1000000U) {
        const bool valid = result == SENSOR_OK;
        const bool temp_valid = valid && imu.mpu6050_detected;
        const uint32_t temp[] = {36530 + (int32_t)sample->temp_raw * 1000 / 340,
                                temp_valid, valid && !temp_valid ? SENSOR_NOT_CONFIGURED : result};
        uart_raw_enqueue(RAW_TEMP, t_us, temp_valid ? 0x7U : 0x6U, temp);
        last_temp_us = t_us;
    }
}

#if APP_UART_MODE == UART_RAW_TO_ESP
static void mag_record(uart_raw_type_t type, const mag_data_t *mag,
                       sensor_status_t result, uint64_t t_us, bool include_counts)
{
    const bool overflow = include_counts && mag->overflow;
    const bool valid = result == SENSOR_OK && !overflow;
    const uint32_t fields[] = {mag->axes_raw[0], mag->axes_raw[1], mag->axes_raw[2],
        raw_milli(mag->field_ut.x), raw_milli(mag->field_ut.y), raw_milli(mag->field_ut.z),
        valid, overflow ? SENSOR_BAD_DATA : result, overflow};
    uint16_t present = 0xc0U;
    if (include_counts && mag->raw_available) present |= 0x107U;
    if (overflow) present |= 0x100U;
    if (valid) present |= 0x38U;
    uart_raw_enqueue(type, t_us, present, fields);
}
#endif
#endif

#if APP_UART_MODE == UART_RAW_TO_ESP
static void vss_record(uart_raw_type_t type, const vss_data_t *sample,
                       uint64_t time_us, bool include_periods)
{
    const bool valid = sample->info.valid;
    const uint32_t period = vss.previous_periods_us[1];
    const uint32_t fields[] = {
        include_periods && valid ? raw_milli(vss.metres_per_pulse * 1000000.0f / (float)period) : 0U,
        valid ? raw_milli(sample->speed_mps) : 0U,
        period, sample->filtered_period_us, sample->pulses, sample->info.sequence,
        (uint32_t)time_us - vss.last_sample_us, valid, sample->info.status
    };
    uint16_t present = 0x1b0U;
    if (valid) present |= include_periods ? 0x4fU : 0x42U;
    uart_raw_enqueue(type, time_us, present, fields);
}
#endif

#if APP_GNSS_ENABLED
static void raw_gnss_record(const gnss_data_t *gnss)
{
    const bool quality = gnss->quality_valid && gnss->quality_utc_ms == gnss->utc_ms;
    const bool fix = gnss->fix && gnss->info.valid;
    const uint32_t date = gnss->date_ddmmyy;
    const uint32_t fields[] = {gnss->latitude_e7, gnss->longitude_e7, 0, 0, 0,
        fix, gnss->fix_quality, gnss->satellites, gnss->hdop_centi, gnss->utc_ms,
        (2000U + date % 100U) * 10000U + date / 100U % 100U * 100U + date / 10000U,
        gnss->info.valid, gnss->info.status};
    uint16_t present = 0x1820U;
    if (fix) present |= 0x3U;
    if (quality) present |= 0x40U;
    if (quality && gnss->satellites != 255U) present |= 0x80U;
    if (quality && gnss->hdop_centi != UINT16_MAX) present |= 0x100U;
    if (gnss->utc_valid) present |= 0x200U;
    if (gnss->date_valid) present |= 0x400U;
    uart_raw_enqueue(RAW_GNSS, sensor_task_raw_time_us(), present, fields);
}
#endif
#endif

#if APP_GNSS_ENABLED
static void process_gnss_byte(uint8_t byte, uint32_t received_ms)
{
#if APP_SENSOR_PIPELINE_ENABLED
    const uint8_t sequence = data.gnss.info.sequence;
#endif
    const bool updated = gnss_process_byte(&receiver, byte, received_ms, &data.gnss);
#if APP_SENSOR_PIPELINE_ENABLED
    if (updated && data.gnss.info.sequence != sequence)
        data.timing.gnss_us = (uint32_t)sensor_task_raw_time_us();
#endif
#if APP_UART_RAW_ENABLED
    if (updated) raw_gnss_record(&data.gnss);
#else
    (void)updated;
#endif
}
#endif


const sensor_data_t *sensor_task_data(void) { return &data; }

void sensor_task_sync_init(void)
{
#if APP_FREERTOS_ENABLED
    if (sensor_mutex == NULL) sensor_mutex = xSemaphoreCreateMutex();
    if (sensor_mutex == NULL) Error_Handler();
#endif
}

bool sensor_task_get_snapshot(sensor_data_t *out_snapshot, uint32_t timeout_ms)
{
    if (out_snapshot == NULL) return false;
#if APP_FREERTOS_ENABLED
    if (sensor_mutex != NULL) {
        if (xSemaphoreTake(sensor_mutex, pdMS_TO_TICKS(timeout_ms)) == pdTRUE) {
            memcpy(out_snapshot, &published_data, sizeof(*out_snapshot));
            xSemaphoreGive(sensor_mutex);
            return true;
        }
        return false;
    }
#endif
    (void)timeout_ms;
    memcpy(out_snapshot, &data, sizeof(data));
    return true;
}

void sensor_task_gnss_dma_event_isr(void)
{
#if APP_FREERTOS_ENABLED
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    if (sensor_task_handle != NULL) {
        vTaskNotifyGiveFromISR(sensor_task_handle, &xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
#endif
}

void sensor_task_init(uint32_t now)
{
    memset(&data, 0, sizeof(data));
#if APP_SENSOR_PIPELINE_ENABLED
    if (!sensor_pipeline_init(&pipeline)) Error_Handler();
    memset(&vss_input, 0, sizeof(vss_input));
    last_vss_estimate = now;
    capture_seq = 0;
    data.timing.profile = APP_FILTER_PROFILE;
    data.timing.calibration_mask = pipeline.calibration->valid_mask;
    data.timing.filter_mask = APP_FILTER_MASK;
    data.timing.quality = QUALITY_IMU_WARMUP | QUALITY_MAG_WARMUP | QUALITY_VSS_WARMUP;
#endif
    vss_configure(&vss, APP_VSS_METRES_PER_PULSE,
                  APP_VSS_MINIMUM_PERIOD_US, APP_VSS_STALE_US);
    __HAL_TIM_DISABLE(&htim3);
    MODIFY_REG(TIM3->CCMR2, TIM_CCMR2_IC3F, APP_VSS_INPUT_FILTER << TIM_CCMR2_IC3F_Pos);
    __HAL_TIM_SET_COUNTER(&htim3, 0);
    __HAL_TIM_CLEAR_FLAG(&htim3, TIM_FLAG_UPDATE | TIM_FLAG_CC3 | TIM_FLAG_CC3OF);
    vss_timer_base_us = 0;
    __HAL_TIM_ENABLE_IT(&htim3, TIM_IT_UPDATE);
    if (HAL_TIM_IC_Start_IT(&htim3, TIM_CHANNEL_3) != HAL_OK) Error_Handler();
    data.gnss.satellites = 255;
    data.gnss.hdop_centi = UINT16_MAX;


#if APP_I2C_ENABLED
    sensor_task_i2c_recover();
    memset(&imu, 0, sizeof(imu));
    memset(&mag, 0, sizeof(mag));
    imu_attempt = mag_attempt = now - APP_RETRY_MS;
    imu_read = mag_read = now;
#if APP_SENSOR_PIPELINE_ENABLED
    mag_retry = false;
#endif
    data.imu.info.status = data.mag.info.status = SENSOR_STARTING;
#endif

#if APP_GNSS_ENABLED
    gnss_init(&receiver);
    rx_attempt = now - 100U;
    gnss_start = now;
    data.gnss.info.status = SENSOR_STARTING;
#if APP_GNSS_DMA_ENABLED
    gnss_dma_tail = 0;
    gnss_dma_wraps = 0;
    if (HAL_UART_Receive_DMA(&huart1, gnss_dma_buf, APP_GNSS_DMA_BUF_SIZE) == HAL_OK) {
        gnss_dma_started = true;
        __HAL_UART_ENABLE_IT(&huart1, UART_IT_IDLE);
    } else {
        gnss_dma_started = false;
        data.gnss.info.status = SENSOR_IO_ERROR;
        data.gnss.info.errors++;
    }
#else
    rx_armed = false;
#endif
#endif
    (void)now;
#if APP_FREERTOS_ENABLED
    published_data = data;
#endif
}

#if APP_I2C_ENABLED
static void failed(sample_info_t *info, sensor_status_t result)
{
    info->valid = false;
    info->status = result;
    info->errors++;
}
#endif

void sensor_task_poll(uint32_t now)
{
#if APP_I2C_ENABLED
    sensor_status_t result;
    if (!imu.ready && (uint32_t)(now - imu_attempt) >= APP_RETRY_MS) {
        imu_attempt = now;
        if (hi2c1.State != HAL_I2C_STATE_READY || (hi2c1.Instance->SR2 & I2C_SR2_BUSY)) {
            sensor_task_i2c_recover();
        }
        result = mpu6050_init(&imu, &hi2c1);
        imu_ready = now;
        if (!imu.ready) failed(&data.imu.info, result);
        else data.imu.info.status = SENSOR_STARTING;
    }
    if (imu.ready && (uint32_t)(now - imu_ready) >= 100U && (uint32_t)(now - imu_read) >= APP_IMU_PERIOD_MS) {
        imu_read = now;
#if APP_SENSOR_PIPELINE_ENABLED
        imu_data_t sample = {0};
        result = mpu6050_read(&imu, &sample, now);
        const uint64_t sample_us = sensor_task_raw_time_us();
#if APP_UART_MODE == UART_RAW_TO_ESP && APP_UART_RAW_ENABLED
        const sensor_status_t previous_status = data.imu.info.status;
#endif
        const bool published = sensor_pipeline_imu(&pipeline, &data, &sample, result, (uint32_t)sample_us);
#if APP_UART_RAW_ENABLED
        if (result != SENSOR_STARTING) {
            temperature_record(&sample, result, sample_us);
#if APP_UART_MODE == UART_RESEARCH
            imu_record(RAW_IMU, &sample, result, sample_us, true);
#endif
        }
#if APP_UART_MODE == UART_RAW_TO_ESP
        if (published || data.imu.info.status != previous_status)
            imu_record(RAW_IMU, &data.imu, data.imu.info.status, sample_us, false);
#if APP_UART_EXTENDED_LOG
        if (result != SENSOR_STARTING &&
            (result != SENSOR_OK || data.timing.imu.raw_seq % (APP_IMU_RAW_HZ / APP_IMU_OUTPUT_HZ) == 0U))
            imu_record(RAW_INPUT_IMU, &sample, result, sample_us, true);
#endif
#else
        (void)published;
#endif
#else
        (void)published;
#endif
        if (result == SENSOR_IO_ERROR) {
#else
        result = mpu6050_read(&imu, &data.imu, now);
#if APP_UART_RAW_ENABLED
        if (result != SENSOR_STARTING) {
            const uint64_t sample_us = sensor_task_raw_time_us();
            imu_record(RAW_IMU, &data.imu, result, sample_us, true);
            temperature_record(&data.imu, result, sample_us);
        }
#endif
        if (result == SENSOR_IO_ERROR || result == SENSOR_BAD_DATA) {
            failed(&data.imu.info, result);
#endif
            imu.ready = false;
            imu_attempt = now;
        }
    }
    if (!mag.ready && (uint32_t)(now - mag_attempt) >= APP_RETRY_MS) {
        mag_attempt = now;
        if (hi2c1.State != HAL_I2C_STATE_READY || (hi2c1.Instance->SR2 & I2C_SR2_BUSY)) {
            sensor_task_i2c_recover();
        }
        result = hmc5883l_init(&mag, &hi2c1);
        mag_ready = now;
        if (!mag.ready) failed(&data.mag.info, result);
        else {
            data.mag.info.status = SENSOR_STARTING;
#if APP_SENSOR_PIPELINE_ENABLED
            const uint8_t rate = mag.type == MAG_TYPE_HMC5883L ? 15U : APP_MAG_RAW_HZ;
            if (!sensor_pipeline_set_mag_rate(&pipeline, rate)) Error_Handler();
            data.timing.mag_odr = rate;
#endif
        }
    }
    const bool mag_due = (uint32_t)(now - mag_read) >= APP_MAG_PERIOD_MS;
#if APP_SENSOR_PIPELINE_ENABLED
    if (mag.ready && (uint32_t)(now - mag_ready) >= 100U &&
        (mag_due || (mag_retry && (uint32_t)(now - mag_read) >= APP_IMU_PERIOD_MS))) {
        if (mag_due) mag_read = now;
        mag_retry = false;
#else
    if (mag.ready && (uint32_t)(now - mag_ready) >= 100U && mag_due) {
        mag_read = now;
#endif
#if APP_SENSOR_PIPELINE_ENABLED
        mag_data_t sample = {0};
        result = hmc5883l_read(&mag, &sample, now);
        mag_retry = mag_due && result == SENSOR_STARTING;
        const uint64_t sample_us = sensor_task_raw_time_us();
        const bool published = sensor_pipeline_mag(&pipeline, &data, &sample, result, (uint32_t)sample_us);
#if APP_UART_RAW_ENABLED && APP_UART_MODE == UART_RAW_TO_ESP
        if (published || (result != SENSOR_STARTING && !data.mag.info.valid))
            mag_record(RAW_MAG, &data.mag, data.mag.info.status, sample_us, false);
#if APP_UART_EXTENDED_LOG
        if (result != SENSOR_STARTING)
            mag_record(RAW_INPUT_MAG, &sample, result, sample_us, true);
#endif
#else
        (void)published;
#endif
        if (result == SENSOR_IO_ERROR) {
#else
        result = hmc5883l_read(&mag, &data.mag, now);
#if APP_UART_RAW_ENABLED
        if (result != SENSOR_STARTING)
            mag_record(RAW_MAG, &data.mag, result, sensor_task_raw_time_us(), true);
#endif
        if (result == SENSOR_IO_ERROR || result == SENSOR_BAD_DATA) {
            failed(&data.mag.info, result);
#endif
            mag.ready = false;
            mag_attempt = now;
        }
    }
    sample_expire(&data.imu.info, now, APP_IMU_TIMEOUT_MS);
    sample_expire(&data.mag.info, now, APP_MAG_TIMEOUT_MS);
#if APP_DEBUG_ENABLED && APP_UART_MODE == UART_PC
    data.imu_i2c = imu.last_transfer;
    data.imu_primary_probe = imu.primary_probe;
    data.mag_i2c = mag.last_transfer;
#endif
#endif

#if APP_GNSS_ENABLED
#if APP_GNSS_DMA_ENABLED
    if (!gnss_dma_started) {
        if ((uint32_t)(now - rx_attempt) >= 100U) {
            rx_attempt = now;
            HAL_UART_AbortReceive(&huart1);
            receiver.collecting = false;
            if (receiver.rx_errors != receiver.seen_rx_errors) {
                data.gnss.info.errors += receiver.rx_errors - receiver.seen_rx_errors;
                receiver.seen_rx_errors = receiver.rx_errors;
                data.gnss.info.valid = data.gnss.fix = false;
                data.gnss.info.status = SENSOR_IO_ERROR;
            }
            gnss_dma_tail = gnss_dma_wraps = 0;
            if (HAL_UART_Receive_DMA(&huart1, gnss_dma_buf, APP_GNSS_DMA_BUF_SIZE) == HAL_OK) {
                gnss_dma_started = true;
                gnss_dma_tail = 0;
                __HAL_UART_ENABLE_IT(&huart1, UART_IT_IDLE);
            } else {
                data.gnss.info.valid = false;
                data.gnss.info.status = SENSOR_IO_ERROR;
                data.gnss.info.errors++;
            }
        }
    } else {
        const uint32_t dma_head = gnss_dma_head();
        if (dma_head - gnss_dma_tail >= APP_GNSS_DMA_BUF_SIZE) {
            receiver.collecting = false;
            gnss_dma_tail = dma_head;
            data.gnss.info.valid = data.gnss.fix = false;
            data.gnss.info.status = SENSOR_IO_ERROR;
            data.gnss.info.errors++;
        }
        unsigned budget = APP_GNSS_POLL_BUDGET;
        while (gnss_dma_tail != dma_head && budget--) {
            const uint8_t byte = gnss_dma_buf[gnss_dma_tail % APP_GNSS_DMA_BUF_SIZE];
            ++gnss_dma_tail;
            process_gnss_byte(byte, now);
        }
    }
#else
    {
        unsigned budget = APP_GNSS_POLL_BUDGET;
        uint8_t byte;
        bool available;
        uint32_t mask, received_ms;
        if (!rx_armed && (uint32_t)(now - rx_attempt) >= 100U) {
            rx_attempt = now;
            HAL_UART_AbortReceive(&huart1);
            rx_armed = HAL_UART_Receive_IT(&huart1, &rx_byte, 1) == HAL_OK;
            if (!rx_armed) {
                data.gnss.info.valid = false;
                data.gnss.info.status = SENSOR_IO_ERROR;
                data.gnss.info.errors++;
            }
        }
        while (budget--) {
            mask = __get_PRIMASK();
            __disable_irq();
            if (receiver.overflow != receiver.seen_overflow || receiver.rx_errors != receiver.seen_rx_errors) {
                receiver.seen_overflow = receiver.overflow;
                receiver.seen_rx_errors = receiver.rx_errors;
                receiver.tail = receiver.head;
                receiver.collecting = false;
                data.gnss.info.valid = false;
                data.gnss.fix = false;
                data.gnss.info.status = SENSOR_IO_ERROR;
                data.gnss.info.errors++;
            }
            available = gnss_take_byte(&receiver, &byte, &received_ms);
            __set_PRIMASK(mask);
            if (!available) break;
            process_gnss_byte(byte, received_ms);
        }
    }
#endif
    if (data.gnss.info.status == SENSOR_STARTING && (uint32_t)(now - gnss_start) >= APP_GNSS_TIMEOUT_MS)
        data.gnss.info.status = SENSOR_STALE;
    gnss_expire(&receiver, now, &data.gnss);
#endif

    {
        const uint32_t mask = __get_PRIMASK();
        __disable_irq();
        const timer_us_t now_us = vss_now_us();
        const vss_capture_t capture = vss_capture_snapshot(&vss);
#if APP_SENSOR_PIPELINE_ENABLED
        const uint32_t sequence = capture_seq;
#endif
        __set_PRIMASK(mask);
#if APP_SENSOR_PIPELINE_ENABLED
        vss_data_t *const input = &vss_input;
#else
        vss_data_t *const input = &data.vss;
#endif
        vss_update_from_capture(&vss, &capture, (uint32_t)now_us, now, input);
#if APP_SENSOR_PIPELINE_ENABLED
        if ((uint32_t)(now - last_vss_estimate) >= 1000U / APP_VSS_OUTPUT_HZ) {
            last_vss_estimate = now;
            if (capture.have_period && input->info.valid) {
                data.timing.vss_capture_us = vss.last_sample_us;
                data.timing.vss_capture_seq = sequence;
            }
            data.timing.vss_capture_valid = input->info.valid;
            sensor_pipeline_vss(&pipeline, &data, input, (uint32_t)now_us);
#if APP_UART_RAW_ENABLED && APP_UART_MODE == UART_RAW_TO_ESP
            vss_record(RAW_VSS, &data.vss, now_us, false);
#if APP_UART_EXTENDED_LOG
            vss_record(RAW_INPUT_VSS, input, now_us, true);
#endif
#endif
        } else if (!input->info.valid) {
            data.timing.vss_capture_valid = false;
            sensor_pipeline_vss(&pipeline, &data, input, (uint32_t)now_us);
        }
#elif APP_UART_RAW_ENABLED && APP_UART_MODE == UART_RAW_TO_ESP
        static uint32_t last_vss_ms;
        if ((uint32_t)(now - last_vss_ms) >= 50U) {
            last_vss_ms = now;
            vss_record(RAW_VSS, input, now_us, true);
        }
#endif
    }
#if APP_FREERTOS_ENABLED
    if (sensor_mutex != NULL && xSemaphoreTake(sensor_mutex, portMAX_DELAY) == pdTRUE) {
        published_data = data;
        xSemaphoreGive(sensor_mutex);
    }
#endif
}

#if APP_FREERTOS_ENABLED
void sensor_task_entry(void *argument)
{
    (void)argument;
    sensor_task_handle = xTaskGetCurrentTaskHandle();
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(APP_IMU_PERIOD_MS);
    uint32_t last_health = HAL_GetTick();

    for (;;) {
        vTaskDelayUntil(&xLastWakeTime, xPeriod);
        const TickType_t tick = xTaskGetTickCount();
        if ((TickType_t)(tick - xLastWakeTime) >= xPeriod) xLastWakeTime = tick;
        const uint32_t now = HAL_GetTick();

        /* Consume any wake notifications from GNSS DMA / IDLE ISR */
        ulTaskNotifyTake(pdTRUE, 0);

        /* Perform I/O and sensor calculations without holding mutex */
        sensor_task_poll(now);

        /* Update system state and LED */
        if ((uint32_t)(now - last_health) >= 20U) {
            last_health = now;
            app_update_state_and_led(now, &data);
        }
    }
}
#endif
