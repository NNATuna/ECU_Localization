#include "uart_debug_task.h"
#include "sensor_task.h"
#include "app_config.h"
#include <string.h>

#if APP_UART_MODE == UART_PC && APP_I2C_ENABLED
#include "i2c.h"
#endif
#if (APP_UART_MODE == UART_PC || APP_UART_RAW_ENABLED) && APP_CAN_ENABLED
#include "can.h"
#endif

#if APP_FREERTOS_ENABLED
#include "FreeRTOS.h"
#include "task.h"
#include "sensor_task.h"
#include "communication_task.h"
#include "app.h"
#endif

static uart_debug_stats_t stats;

#if APP_DEBUG_ENABLED
#include "usart.h"
#include <stdio.h>
#include <math.h>

#ifndef APP_DEBUG_UART
#error "Confirm debug pins and define APP_DEBUG_UART as a generated UART handle"
#endif

extern UART_HandleTypeDef APP_DEBUG_UART;
#if APP_UART_RAW_ENABLED
#include "log_protocol.h"
#if APP_SENSOR_PIPELINE_ENABLED
#include "calibration_config.h"
#endif

#if APP_SENSOR_PIPELINE_ENABLED
#define RAW_QUEUE_SIZE 12U
#define RAW_TX_BUFFER_SIZE 256U
#else
#define RAW_QUEUE_SIZE 16U
#define RAW_TX_BUFFER_SIZE 512U
#endif
#define RAW_MAX_FIELDS 15U

typedef struct {
    char id;
    uint8_t count;
    uint16_t signed_fields;
} raw_schema_t;

static const raw_schema_t raw_schemas[RAW_TYPE_COUNT] = {
    [RAW_IMU]  = {'I', 15, 0x1fffU},
    [RAW_MAG]  = {'M',  9, 0x003fU},
    [RAW_GNSS] = {'G', 13, 0x0007U},
    [RAW_VSS]  = {'V',  9, 0},
    [RAW_PULSE]= {'P',  5, 0},
    [RAW_TEMP] = {'T',  3, 0x0001U},
    [RAW_ECU]  = {'E',  7, 0},
    [RAW_CAN]  = {'C',  8, 0},
    [RAW_DIAG] = {'D',  9, 0},
    [RAW_BOOT] = {'B', 10, 0},
#if APP_SENSOR_PIPELINE_ENABLED
    [RAW_CONFIG] = {'X', 15, 0},
    [RAW_TIMING] = {'Y',  5, 0},
#if APP_UART_EXTENDED_LOG
    [RAW_INPUT_IMU] = {'F', 15, 0x1fffU},
    [RAW_INPUT_MAG] = {'J', 9, 0x003fU},
    [RAW_INPUT_VSS] = {'W', 9, 0},
#endif
#endif
};

typedef struct {
    uint64_t time_us;
    uint32_t seq;
    uint16_t present;
    uint8_t type;
    uint32_t fields[RAW_MAX_FIELDS];
} raw_record_t;

static raw_record_t raw_queue[RAW_QUEUE_SIZE];
static uint32_t raw_sequences[RAW_TYPE_COUNT];
static uint32_t raw_dropped, raw_highwater;
#if APP_SENSOR_PIPELINE_ENABLED
static uint32_t raw_tx_bytes;
static uint16_t raw_tx_batch_bytes;
#endif
static uint8_t raw_head, raw_tail, raw_count;
static bool raw_ready, raw_transmitting, raw_resync;
static uint32_t last_boot, last_diag, raw_tx_start, raw_tx_timeout;
static uint8_t raw_tx_records;
static uint8_t raw_buffer[RAW_TX_BUFFER_SIZE];

void uart_raw_enqueue(uart_raw_type_t type, uint64_t time_us, uint16_t present,
                      const uint32_t *fields)
{
#if APP_UART_MODE == UART_RESEARCH
    if (type != RAW_IMU && type != RAW_CONFIG && type != RAW_DIAG &&
        type != RAW_TIMING && type != RAW_BOOT)
        return;
#endif
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (raw_ready) {
        const uint32_t seq = ++raw_sequences[type];
        /* Leave slots for configuration and diagnostics under pulse bursts. */
#if APP_SENSOR_PIPELINE_ENABLED
        const unsigned limit = type >= RAW_ECU && type <= RAW_TIMING
                             ? RAW_QUEUE_SIZE : RAW_QUEUE_SIZE - 4U;
#else
        const unsigned limit = type >= RAW_ECU ? RAW_QUEUE_SIZE : RAW_QUEUE_SIZE - 4U;
#endif
        if (raw_count < limit) {
            raw_record_t *r = &raw_queue[raw_head];
            r->type = type;
            r->time_us = time_us;
            r->seq = seq;
            r->present = present;
            memcpy(r->fields, fields, raw_schemas[type].count * sizeof(*fields));
            raw_head = (raw_head + 1U) % RAW_QUEUE_SIZE;
            if (++raw_count > raw_highwater) raw_highwater = raw_count;
        } else {
            raw_dropped++;
        }
    }
    __set_PRIMASK(mask);
}

#if APP_UART_MODE != UART_RESEARCH
static uint8_t *raw_decimal(uint8_t *out, uint64_t value)
{
    uint8_t digits[20];
    unsigned count = 0;
    do {
        digits[count++] = (uint8_t)('0' + value % 10U);
        value /= 10U;
    } while (value != 0U);
    while (count) *out++ = digits[--count];
    return out;
}

/* Includes '$', TYPE, delimiters, seq, t_us, CRC and LF. */
static size_t raw_line_bound(uart_raw_type_t type)
{
    return 40U + raw_schemas[type].count * 12U;
}

static size_t raw_format(uint8_t *out, size_t capacity, const raw_record_t *record)
{
    const raw_schema_t *schema = &raw_schemas[record->type];
    if (raw_line_bound(record->type) > capacity) return 0;
    uint8_t *p = out;
    *p++ = '$';
    *p++ = (uint8_t)schema->id;
    *p++ = ',';
    p = raw_decimal(p, record->seq);
    *p++ = ',';
    p = raw_decimal(p, record->time_us);
    for (unsigned i = 0; i < schema->count; ++i) {
        const unsigned bit = 1U << i;
        *p++ = ',';
        if (!(record->present & bit)) {
            *p++ = 'N';
            *p++ = 'A';
        } else {
            uint32_t value = record->fields[i];
            if ((schema->signed_fields & bit) && value > INT32_MAX) {
                *p++ = '-';
                value = 0U - value;
            }
            p = raw_decimal(p, value);
        }
    }
    const uint16_t crc = log_crc16(out + 1U, (size_t)(p - out - 1));
    static const char hex[] = "0123456789ABCDEF";
    *p++ = '*';
    for (int shift = 12; shift >= 0; shift -= 4) *p++ = (uint8_t)hex[(crc >> shift) & 0xfU];
    *p++ = '\n';
    return (size_t)(p - out);
}
#else
static size_t raw_line_bound(uart_raw_type_t type)
{
    return RESEARCH_OVERHEAD + (type == RAW_IMU ? 16U : 2U + 4U * raw_schemas[type].count);
}

static size_t raw_format(uint8_t *out, size_t capacity, const raw_record_t *record)
{
    uint8_t payload[RESEARCH_MAX_PAYLOAD];
    uint8_t type, length = (uint8_t)(raw_line_bound(record->type) - RESEARCH_OVERHEAD);
    if (record->type == RAW_IMU) {
        type = RESEARCH_IMU;
        for (unsigned i = 0; i < 7U; ++i) {
            const unsigned field = i == 6U ? 12U : i;
            const uint32_t value = record->present & (1U << field) ? record->fields[field] : 0U;
            payload[2U * i] = (uint8_t)value;
            payload[2U * i + 1U] = (uint8_t)(value >> 8U);
        }
        payload[14] = (uint8_t)record->fields[13];
        payload[15] = (uint8_t)record->fields[14];
    } else {
        type = record->type == RAW_CONFIG ? RESEARCH_CONFIG :
               record->type == RAW_DIAG ? RESEARCH_DIAG :
               record->type == RAW_BOOT ? RESEARCH_BOOT : RESEARCH_TIMING;
        payload[0] = (uint8_t)record->present;
        payload[1] = (uint8_t)(record->present >> 8U);
        for (unsigned i = 0; i < raw_schemas[record->type].count; ++i)
            for (unsigned byte = 0; byte < 4U; ++byte)
                payload[2U + 4U * i + byte] = (uint8_t)(record->fields[i] >> (8U * byte));
    }
    return research_frame(out, capacity, type, record->seq, record->time_us, payload, length);
}
#endif

#if APP_SENSOR_PIPELINE_ENABLED && (APP_UART_EXTENDED_LOG || APP_UART_MODE == UART_RESEARCH)
static void raw_config_record(void)
{
    sensor_data_t snapshot;
    if (!sensor_task_get_snapshot(&snapshot, 0U)) return;
    const uint32_t fields[] = {
        APP_FILTER_PROFILE, APP_IMU_RAW_HZ,
        APP_UART_MODE == UART_RESEARCH ? APP_IMU_RAW_HZ : APP_IMU_OUTPUT_HZ,
        APP_IMU_OUTPUT_HZ, snapshot.timing.mag_odr, APP_VSS_OUTPUT_HZ,
        (uint32_t)(APP_ACCEL_LPF_HZ * 1000.0f), (uint32_t)(APP_GYRO_LPF_HZ * 1000.0f),
        (uint32_t)(APP_MAG_LPF_HZ * 1000.0f), (uint32_t)(APP_VSS_LPF_HZ * 1000.0f),
        snapshot.timing.calibration_mask, APP_FILTER_MASK,
        APP_SENSOR_CONFIG_REVISION, APP_CALIBRATION_REVISION, 1U
    };
    uart_raw_enqueue(RAW_CONFIG, sensor_task_raw_time_us(),
                     snapshot.timing.mag_odr == 0U ? 0x7fefU : 0x7fffU, fields);
}
#endif

static void raw_boot_record(uint32_t boot_marker)
{
    const uint32_t fields[] = {1, boot_marker, 1000U / (APP_MPU_SAMPLE_DIV + 1U), 0,
        APP_MPU_DLPF, 2U << APP_MPU_ACCEL_FS, 250U << APP_MPU_GYRO_FS, 0,
        APP_UART_RAW_BAUD, (uint32_t)(APP_VSS_METRES_PER_PULSE * 1000000.0f + 0.5f)};
    const uint16_t present = APP_I2C_ENABLED ? 0x377U : 0x303U;
    uart_raw_enqueue(RAW_BOOT, sensor_task_raw_time_us(), present, fields);
#if APP_SENSOR_PIPELINE_ENABLED && (APP_UART_EXTENDED_LOG || APP_UART_MODE == UART_RESEARCH)
    raw_config_record();
#endif
}

static void raw_diagnostics(uint32_t now, ecu_state_t state, const can_stats_t *can)
{
    sensor_data_t data;
    if (!sensor_task_get_snapshot(&data, 0U)) return;

    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const uint32_t dropped = raw_dropped, highwater = raw_highwater;
    const can_stats_t can_snapshot = *can;
    __set_PRIMASK(mask);
    const uint64_t time_us = sensor_task_raw_time_us();
    const uint32_t ecu[] = {now, state, data.imu.info.status, data.mag.info.status,
                           data.gnss.info.status, data.vss.info.status, can_snapshot.status};
    const uint32_t diag[] = {0, data.imu.info.errors, data.mag.info.errors,
        data.gnss.info.errors, data.vss.info.errors, stats.errors, dropped, highwater,
        stats.truncated};
#if APP_CAN_ENABLED
    const uint32_t esr = hcan.Instance->ESR;
#endif
    const uint32_t can_fields[8] = {
        can_snapshot.tx_ok, can_snapshot.tx_error, can_snapshot.busy, can_snapshot.bus_off,
        can_snapshot.dropped,
#if APP_CAN_ENABLED
        (esr & CAN_ESR_LEC) >> CAN_ESR_LEC_Pos,
        (esr & CAN_ESR_TEC) >> CAN_ESR_TEC_Pos,
        (esr & CAN_ESR_REC) >> CAN_ESR_REC_Pos
#endif
    };
    uart_raw_enqueue(RAW_ECU, time_us, 0x7fU, ecu);
    uart_raw_enqueue(RAW_DIAG, time_us, 0x1feU, diag);
#if APP_SENSOR_PIPELINE_ENABLED && (APP_UART_EXTENDED_LOG || APP_UART_MODE == UART_RESEARCH)
    const uint32_t timing[] = {data.timing.imu.missed, data.timing.mag.missed,
        data.timing.imu.duplicates, data.timing.mag.duplicates, raw_tx_bytes};
    uart_raw_enqueue(RAW_TIMING, time_us, 0x1fU, timing);
#endif
#if APP_CAN_ENABLED
    uart_raw_enqueue(RAW_CAN, time_us, 0xffU, can_fields);
#else
    uart_raw_enqueue(RAW_CAN, time_us, 0x1fU, can_fields);
#endif
}

static void raw_poll(uint32_t now, ecu_state_t state, const can_stats_t *can)
{
    if ((uint32_t)(now - last_boot) >= 5000U) {
        last_boot = now;
        raw_boot_record(0U);
    }
    if ((uint32_t)(now - last_diag) >= 1000U) {
        last_diag = now;
        raw_diagnostics(now, state, can);
    }

    if (raw_transmitting) {
        if (APP_DEBUG_UART.gState == HAL_UART_STATE_READY) {
            raw_transmitting = false;
            if (APP_DEBUG_UART.ErrorCode == HAL_UART_ERROR_NONE) {
                stats.sent += raw_tx_records;
#if APP_SENSOR_PIPELINE_ENABLED
                raw_tx_bytes += raw_tx_batch_bytes;
#endif
                raw_resync = false;
            } else {
                stats.errors++;
                raw_resync = true;
            }
        } else if ((uint32_t)(now - raw_tx_start) >= raw_tx_timeout) {
            stats.errors++;
            raw_resync = true;
            if (HAL_UART_AbortTransmit(&APP_DEBUG_UART) != HAL_OK) return;
            raw_transmitting = false;
        } else {
            return;
        }
    }

    if (APP_DEBUG_UART.gState != HAL_UART_STATE_READY) {
        stats.busy++;
        return;
    }
    size_t used = 0;
    raw_tx_records = 0;
#if APP_UART_MODE != UART_RESEARCH
    if (raw_resync) raw_buffer[used++] = '\n'; /* End a line cut short by an aborted TX. */
#endif
    for (;;) {
        raw_record_t record;
        const uint32_t mask = __get_PRIMASK();
        __disable_irq();
        const bool available = raw_count != 0U;
        if (available) record = raw_queue[raw_tail];
        __set_PRIMASK(mask);
        if (!available) break;

        const size_t bound = raw_line_bound(record.type);
        if (bound <= sizeof(raw_buffer) && bound > sizeof(raw_buffer) - used) break;
        const size_t length = raw_format(raw_buffer + used, sizeof(raw_buffer) - used, &record);
        __disable_irq();
        raw_tail = (raw_tail + 1U) % RAW_QUEUE_SIZE;
        raw_count--;
        __set_PRIMASK(mask);
        if (length == 0U) stats.truncated++;
        else {
            used += length;
            raw_tx_records++;
        }
    }
    if (!used) return;

#if APP_DEBUG_DMA_ENABLED
    const HAL_StatusTypeDef result = HAL_UART_Transmit_DMA(&APP_DEBUG_UART, raw_buffer, (uint16_t)used);
#else
    const HAL_StatusTypeDef result = HAL_UART_Transmit_IT(&APP_DEBUG_UART, raw_buffer, (uint16_t)used);
#endif
    if (result != HAL_OK) {
        stats.errors++;
        return;
    }
    raw_tx_start = now;
#if APP_SENSOR_PIPELINE_ENABLED
    raw_tx_batch_bytes = (uint16_t)used;
#endif
    raw_tx_timeout = ((uint32_t)used * 10000U + APP_UART_RAW_BAUD - 1U) / APP_UART_RAW_BAUD + 20U;
    raw_transmitting = true;
}

#else /* UART_PC diagnostic log. */
static char buffer[1024];
static uint32_t last_log, tx_start, tx_timeout;
static bool transmitting;

static long fixed(float value, float scale)
{
    float n = value * scale;
    if (!isfinite(n) || n > 2147483000.0f || n < -2147483000.0f) return 0;
    return (long)n;
}

static const char *status_name(sensor_status_t status)
{
    static const char *const names[] = {"NOT_CONFIGURED", "STARTING", "OK", "NO_FIX", "STALE", "IO_ERROR", "BAD_DATA"};
    return (unsigned)status < sizeof(names) / sizeof(names[0]) ? names[status] : "UNKNOWN";
}

#if APP_I2C_ENABLED && APP_I2C_BOOT_SCAN_ENABLED
static void boot_i2c_scan(void)
{
    uint8_t addresses[112]; /* Every non-reserved 7-bit address fits. */
    uint8_t count;
    int n;

#if APP_GNSS_ENABLED
    if (&APP_DEBUG_UART == &huart1) return;
#endif
    /* app_init calls this after sensor_task_init has recovered the bus,
       and before creating tasks. Blocking UART here needs no DMA/IRQ. */
    if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_6) == GPIO_PIN_RESET ||
        HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7) == GPIO_PIN_RESET ||
        (hi2c1.Instance->SR2 & I2C_SR2_BUSY) != 0U) {
        static const char message[] = "[I2C SCAN] skipped: bus busy, check SCL/SDA\r\n";
        (void)HAL_UART_Transmit(&APP_DEBUG_UART, (uint8_t *)message,
                                sizeof(message) - 1U, 100U);
        return;
    }

    count = sensor_task_i2c_scan(addresses, sizeof(addresses));
    for (uint8_t i = 0; i < count; ++i) {
        const char *hint = "unknown device";
        if (addresses[i] == 0x68U || addresses[i] == 0x69U) hint = "possible MPU";
        else if (addresses[i] == 0x1EU) hint = "possible HMC5883L";
        else if (addresses[i] == 0x0DU) hint = "possible QMC5883L";
        else if (addresses[i] == 0x2CU) hint = "possible QMC5883P";
        n = snprintf(buffer, sizeof(buffer), "[I2C SCAN] 7-bit=0x%02X (%s)\r\n",
                     (unsigned)addresses[i], hint);
        if (n > 0 && (size_t)n < sizeof(buffer))
            (void)HAL_UART_Transmit(&APP_DEBUG_UART, (uint8_t *)buffer, (uint16_t)n, 100U);
    }
    n = snprintf(buffer, sizeof(buffer), "[I2C SCAN] done: %u device(s)\r\n", (unsigned)count);
    if (n > 0 && (size_t)n < sizeof(buffer))
        (void)HAL_UART_Transmit(&APP_DEBUG_UART, (uint8_t *)buffer, (uint16_t)n, 100U);
}
#endif
#endif
#endif

const uart_debug_stats_t *uart_debug_task_stats(void) { return &stats; }

void uart_debug_task_init(uint32_t now)
{
    memset(&stats, 0, sizeof(stats));
#if APP_UART_RAW_ENABLED
    APP_DEBUG_UART.Init.BaudRate = APP_UART_RAW_BAUD;
    APP_DEBUG_UART.Init.Mode = UART_MODE_TX;
    if (HAL_UART_Init(&APP_DEBUG_UART) != HAL_OK) Error_Handler();
    last_boot = last_diag = now;
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    raw_ready = true;
    raw_boot_record(1U);
    __set_PRIMASK(mask);
#elif APP_DEBUG_ENABLED
    last_log = now;
    transmitting = false;
#if APP_I2C_ENABLED && APP_I2C_BOOT_SCAN_ENABLED
    boot_i2c_scan();
#endif
#else
    (void)now;
#endif
}

void uart_debug_task_poll(uint32_t now, const sensor_data_t *d, ecu_state_t state, const can_stats_t *can)
{
#if APP_UART_RAW_ENABLED
    (void)d;
    raw_poll(now, state, can);
#elif APP_DEBUG_ENABLED
    int n;
#if APP_GNSS_ENABLED
    if (&APP_DEBUG_UART == &huart1) { stats.errors++; return; }
#endif

    if (transmitting) {
        if (APP_DEBUG_UART.gState == HAL_UART_STATE_READY) {
            stats.sent++;
            transmitting = false;
        } else if ((uint32_t)(now - tx_start) >= tx_timeout) {
            HAL_UART_AbortTransmit(&APP_DEBUG_UART);
            stats.errors++;
            transmitting = false;
        } else {
            return;
        }
    }

    if ((uint32_t)(now - last_log) < APP_DEBUG_PERIOD_MS) return;
    last_log = now;

    if (APP_DEBUG_UART.gState != HAL_UART_STATE_READY) {
        stats.busy++;
        return;
    }

    n = snprintf(buffer, sizeof(buffer),
        "[ECU] uptime=%lu ms state=%u\r\n"
#if APP_I2C_ENABLED
        "[I2C] err=0x%lx sr2=0x%x scl=%u sda=%u\r\n"
#endif
        "[IMU] acc=(%ld,%ld,%ld) mg gyro=(%ld,%ld,%ld) mdps valid=%u status=%s\r\n"
        "[MAG] xyz=(%ld,%ld,%ld) nT valid=%u status=%s\r\n"
        "[GNSS] fix=%u lat_e7=%ld lon_e7=%ld sats=%u status=%s\r\n"
        "[VSS] speed=%ld mm/s valid=%u status=%s\r\n"
        "[CAN] status=%s tx_ok=%lu tx_error=%lu busy=%lu bus_off=%lu dropped=%lu"
#if APP_CAN_ENABLED
        " boff=%u lec=%lu tec=%lu rec=%lu"
#endif
        "\r\n",
        (unsigned long)now, (unsigned)state,
#if APP_I2C_ENABLED
        (unsigned long)hi2c1.ErrorCode, (unsigned)(hi2c1.Instance ? hi2c1.Instance->SR2 : 0),
        (unsigned)((GPIOB->IDR & GPIO_PIN_6) != 0U), (unsigned)((GPIOB->IDR & GPIO_PIN_7) != 0U),
#endif
        fixed(d->imu.accel_g.x, 1000), fixed(d->imu.accel_g.y, 1000), fixed(d->imu.accel_g.z, 1000),
        fixed(d->imu.gyro_dps.x, 1000), fixed(d->imu.gyro_dps.y, 1000), fixed(d->imu.gyro_dps.z, 1000),
        (unsigned)d->imu.info.valid, status_name(d->imu.info.status),
        fixed(d->mag.field_ut.x, 1000), fixed(d->mag.field_ut.y, 1000), fixed(d->mag.field_ut.z, 1000),
        (unsigned)d->mag.info.valid, status_name(d->mag.info.status),
        (unsigned)(d->gnss.fix && d->gnss.info.valid),
        (long)(d->gnss.info.valid ? d->gnss.latitude_e7 : INT32_MIN),
        (long)(d->gnss.info.valid ? d->gnss.longitude_e7 : INT32_MIN),
        (unsigned)(d->gnss.quality_valid ? d->gnss.satellites : 255), status_name(d->gnss.info.status),
        fixed(d->vss.speed_mps, 1000), (unsigned)d->vss.info.valid, status_name(d->vss.info.status),
        status_name(can->status), (unsigned long)can->tx_ok, (unsigned long)can->tx_error,
        (unsigned long)can->busy, (unsigned long)can->bus_off, (unsigned long)can->dropped
#if APP_CAN_ENABLED
        , (unsigned)((hcan.Instance->ESR & CAN_ESR_BOFF) != 0U),
        (unsigned long)((hcan.Instance->ESR & CAN_ESR_LEC) >> CAN_ESR_LEC_Pos),
        (unsigned long)((hcan.Instance->ESR & CAN_ESR_TEC) >> CAN_ESR_TEC_Pos),
        (unsigned long)((hcan.Instance->ESR & CAN_ESR_REC) >> CAN_ESR_REC_Pos)
#endif
        );

    if (n < 0 || (size_t)n >= sizeof(buffer)) {
        stats.truncated++;
        return;
    }

#if APP_I2C_ENABLED
    const i2c_transfer_t *const transfers[] = {&d->imu_primary_probe, &d->imu_i2c, &d->mag_i2c};
    const char *const labels[] = {"IMU probe", "IMU", "MAG"};
    for (size_t i = 0; i < sizeof(transfers) / sizeof(transfers[0]); ++i) {
        const i2c_transfer_t *t = transfers[i];
        const size_t available = sizeof(buffer) - (size_t)n;
        int written;
        if (t->operation) {
            written = snprintf(buffer + n, available,
                "[I2C %s] %c addr=0x%02X reg=0x%02X len=%u hal=%u err=0x%lX value=0x%02X\r\n",
                labels[i], t->operation, (unsigned)t->address, (unsigned)t->reg,
                (unsigned)t->length, (unsigned)t->hal_status, (unsigned long)t->error, (unsigned)t->value);
        } else {
            written = snprintf(buffer + n, available, "[I2C %s] no transaction recorded\r\n", labels[i]);
        }
        if (written < 0 || (size_t)written >= available) {
            stats.truncated++;
            return;
        }
        n += written;
    }
#endif

    /* 8N1 budget, use <=50% of one log period. Refuse logs at inadequate baud. */
    if (!APP_DEBUG_UART.Init.BaudRate) {
        stats.errors++;
        return;
    }

    tx_timeout = ((uint32_t)n * 10000U + APP_DEBUG_UART.Init.BaudRate - 1U) / APP_DEBUG_UART.Init.BaudRate + 20U;
    if (tx_timeout > APP_DEBUG_PERIOD_MS / 2U) {
        stats.truncated++;
        return;
    }

#if APP_DEBUG_DMA_ENABLED
    if (HAL_UART_Transmit_DMA(&APP_DEBUG_UART, (uint8_t *)buffer, (uint16_t)n) == HAL_OK) {
        transmitting = true;
        tx_start = now;
    } else {
        stats.errors++;
    }
#else
    if (HAL_UART_Transmit_IT(&APP_DEBUG_UART, (uint8_t *)buffer, (uint16_t)n) == HAL_OK) {
        transmitting = true;
        tx_start = now;
    } else {
        stats.errors++;
    }
#endif
#else
    (void)now;
    (void)d;
    (void)state;
    (void)can;
#endif
}

#if APP_FREERTOS_ENABLED
void uart_debug_task_entry(void *argument)
{
    (void)argument;
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(APP_DEBUG_PERIOD_MS);

    for (;;) {
        vTaskDelayUntil(&xLastWakeTime, xPeriod);
        const TickType_t tick = xTaskGetTickCount();
        if ((TickType_t)(tick - xLastWakeTime) >= xPeriod) xLastWakeTime = tick;
        const uint32_t now = HAL_GetTick();

        ecu_state_t state = app_state();
        const can_stats_t *can = communication_task_stats();

#if APP_UART_RAW_ENABLED
        uart_debug_task_poll(now, NULL, state, can);
#else
        sensor_data_t snapshot;
        if (sensor_task_get_snapshot(&snapshot, 10U)) {
            uart_debug_task_poll(now, &snapshot, state, can);
        }
#endif
#if APP_RUNTIME_DIAGNOSTICS
        app_runtime_poll(now);
#endif
    }
}
#endif
