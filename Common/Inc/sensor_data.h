#ifndef SENSOR_DATA_H
#define SENSOR_DATA_H
#include <stdbool.h>
#include <stdint.h>
#include "app_config.h"

#if APP_I2C_ENABLED && APP_DEBUG_ENABLED && APP_UART_MODE == UART_PC
typedef struct {
    uint32_t error;
    uint8_t address, reg, length, hal_status, value;
    char operation;
} i2c_transfer_t;
#endif

/* Values are also the on-wire status enumeration. */
typedef enum {
    SENSOR_NOT_CONFIGURED = 0, SENSOR_STARTING = 1, SENSOR_OK = 2,
    SENSOR_NO_FIX = 3, SENSOR_STALE = 4, SENSOR_IO_ERROR = 5,
    SENSOR_BAD_DATA = 6
} sensor_status_t;
typedef enum { ECU_STARTING = 0, ECU_RUNNING = 1, ECU_DEGRADED = 2 } ecu_state_t;
typedef struct {
    sensor_status_t status;
    uint32_t updated_ms; /* Last successful measurement, STM32 monotonic clock. */
    uint32_t errors;
    uint8_t sequence;    /* Increment only on a new measurement, modulo 256. */
    bool valid;
} sample_info_t;
typedef struct { float x, y, z; } vector3_t;
typedef struct {
    sample_info_t info;
    vector3_t accel_g, gyro_dps;
#if APP_UART_RAW_ENABLED
    int16_t accel_raw[3], gyro_raw[3], temp_raw;
    bool raw_available;
#endif
} imu_data_t;
typedef struct {
    sample_info_t info;
    vector3_t field_ut;
#if APP_UART_RAW_ENABLED
    int16_t axes_raw[3];
    bool raw_available, overflow;
#endif
} mag_data_t;
typedef struct {
    sample_info_t info;
    int32_t latitude_e7, longitude_e7; /* Degrees * 10^7. */
    uint32_t utc_ms;                 /* UTC milliseconds since midnight. */
    uint32_t date_ddmmyy;
    uint16_t hdop_centi;             /* HDOP * 100; UINT16_MAX = unknown. */
    uint8_t satellites, fix_quality; /* 255 = unknown satellite count. */
    bool fix, utc_valid, date_valid, quality_valid;
    uint32_t quality_ms;
    uint32_t quality_utc_ms;
    bool quality_seen;
    uint32_t report_ms; /* Last accepted GGA/RMC reception, including no-fix. */
    bool report_valid;
} gnss_data_t;
typedef struct {
    sample_info_t info;
    float speed_mps;
    uint32_t pulses;
#if APP_UART_RAW_ENABLED
    uint32_t filtered_period_us;
#endif
} vss_data_t;
typedef struct {
    uint32_t raw_us, raw_seq, output_us, output_seq, missed, duplicates;
} sample_timing_t; /* Source clock low 32 bits, microseconds. */
typedef struct {
    sample_timing_t imu, mag;
    uint32_t vss_estimate_us, vss_estimate_seq;
    uint32_t vss_capture_us, vss_capture_seq;
    uint32_t gnss_us;
    uint8_t profile, calibration_mask, filter_mask, quality, mag_odr;
    bool vss_capture_valid;
} sensor_timing_t;
enum {
    QUALITY_MAG_ANOMALY = 1U, QUALITY_IMU_WARMUP = 2U,
    QUALITY_MAG_WARMUP = 4U, QUALITY_VSS_WARMUP = 8U
};
typedef struct {
    imu_data_t imu;
    mag_data_t mag;
    gnss_data_t gnss;
    vss_data_t vss;
#if APP_I2C_ENABLED && APP_DEBUG_ENABLED && APP_UART_MODE == UART_PC
    i2c_transfer_t imu_i2c, imu_primary_probe, mag_i2c;
#endif
#if APP_SENSOR_PIPELINE_ENABLED
    sensor_timing_t timing;
#endif
} sensor_data_t;
typedef struct {
    sensor_status_t status;
    uint32_t tx_ok, tx_error, busy, bus_off, dropped;
} can_stats_t;
static inline void sample_expire(sample_info_t *s, uint32_t now, uint32_t timeout)
{
    if (s->valid && (uint32_t)(now - s->updated_ms) >= timeout) {
        s->valid = false;
        s->status = SENSOR_STALE;
    }
}
static inline void sample_accept(sample_info_t *s, uint32_t now)
{
    s->updated_ms = now;
    s->sequence++;
    s->status = SENSOR_OK;
    s->valid = true;
}
#endif
