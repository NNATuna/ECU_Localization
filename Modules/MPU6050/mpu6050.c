#include "mpu6050.h"
#if APP_I2C_ENABLED
static HAL_StatusTypeDef read_reg(mpu6050_t *m, uint8_t reg, uint8_t *p, uint16_t n)
{
    /* HAL waits for BUSY to clear while the previous STOP completes. */
    const uint32_t timeout = (reg == 0x3AU || reg == 0x3BU)
                           ? APP_I2C_SAMPLE_TIMEOUT_MS : APP_I2C_TIMEOUT_MS;
    const HAL_StatusTypeDef status = HAL_I2C_Mem_Read(m->bus, (uint16_t)(m->addr << 1),
                                                     reg, I2C_MEMADD_SIZE_8BIT, p, n, timeout);
#if APP_DEBUG_ENABLED && APP_UART_MODE == UART_PC
    m->last_transfer = (i2c_transfer_t){m->bus->ErrorCode, m->addr, reg, n, status,
                                       status == HAL_OK ? p[0] : 0, 'R'};
#endif
    return status;
}
static HAL_StatusTypeDef write_reg(mpu6050_t *m, uint8_t reg, uint8_t value)
{
    const HAL_StatusTypeDef status = HAL_I2C_Mem_Write(m->bus, (uint16_t)(m->addr << 1),
                                                      reg, I2C_MEMADD_SIZE_8BIT, &value, 1, APP_I2C_TIMEOUT_MS);
#if APP_DEBUG_ENABLED && APP_UART_MODE == UART_PC
    m->last_transfer = (i2c_transfer_t){m->bus->ErrorCode, m->addr, reg, 1, status, value, 'W'};
#endif
    return status;
}
static int16_t be16(const uint8_t *p) { return (int16_t)((uint16_t)p[0] << 8 | p[1]); }

sensor_status_t mpu6050_init(mpu6050_t *m, I2C_HandleTypeDef *bus)
{
    uint8_t id = 0;
    m->bus = bus;
    m->ready = false;
    m->addr = APP_MPU_ADDRESS;

    if (APP_MPU_ACCEL_FS > 3U || APP_MPU_GYRO_FS > 3U || APP_MPU_DLPF > 6U) return SENSOR_BAD_DATA;

    /* Try configured address (default 0x68) */
    const HAL_StatusTypeDef probe = read_reg(m, 0x75, &id, 1);
#if APP_DEBUG_ENABLED && APP_UART_MODE == UART_PC
    m->primary_probe = m->last_transfer;
#endif
    if (probe != HAL_OK) {
        /* Try alternate address (0x69 when AD0 pin is high or floating with internal pullup) */
        m->addr = (APP_MPU_ADDRESS == 0x68U) ? 0x69U : 0x68U;
        if (read_reg(m, 0x75, &id, 1) != HAL_OK) {
            return SENSOR_IO_ERROR;
        }
    }

    /* MPU6050 returns 0x68; MPU6500 returns 0x70; MPU9250 returns 0x71 */
    if ((id & 0x7EU) != 0x68U && id != 0x70U && id != 0x71U && id != 0x73U) {
        return SENSOR_BAD_DATA;
    }
#if APP_UART_RAW_ENABLED
    m->mpu6050_detected = (id & 0x7eU) == 0x68U;
#endif

    /* Wake up device from sleep */
    if (write_reg(m, 0x6B, 0x01) != HAL_OK ||
        write_reg(m, 0x1A, APP_MPU_DLPF) != HAL_OK ||
        write_reg(m, 0x19, APP_MPU_SAMPLE_DIV) != HAL_OK ||
        write_reg(m, 0x1B, APP_MPU_GYRO_FS << 3) != HAL_OK ||
        write_reg(m, 0x1C, APP_MPU_ACCEL_FS << 3) != HAL_OK ||
        write_reg(m, 0x38, 0x01) != HAL_OK) {
        return SENSOR_IO_ERROR;
    }

#if APP_SENSOR_PIPELINE_ENABLED
    uint8_t config[4];
    if (read_reg(m, 0x19, config, sizeof(config)) != HAL_OK) return SENSOR_IO_ERROR;
    if (config[0] != APP_MPU_SAMPLE_DIV || (config[1] & 7U) != APP_MPU_DLPF ||
        (config[2] & 0x18U) != APP_MPU_GYRO_FS << 3 ||
        (config[3] & 0x18U) != APP_MPU_ACCEL_FS << 3) return SENSOR_BAD_DATA;
#endif
    m->ready = true;
    return SENSOR_STARTING;
}

sensor_status_t mpu6050_read(mpu6050_t *m, imu_data_t *out, uint32_t now)
{
    static const float accel_scale[] = {16384.0f, 8192.0f, 4096.0f, 2048.0f};
    static const float gyro_scale[] = {131.0f, 65.5f, 32.8f, 16.4f};
    uint8_t ready, b[14];
#if APP_UART_RAW_ENABLED
    out->raw_available = false;
#endif
    if (!m->ready) return SENSOR_STARTING;
    if (read_reg(m, 0x3A, &ready, 1) != HAL_OK) return SENSOR_IO_ERROR;
    if (!(ready & 1U)) return SENSOR_STARTING; /* Do not relabel old registers as new data. */
    if (read_reg(m, 0x3B, b, sizeof(b)) != HAL_OK) return SENSOR_IO_ERROR;
#if APP_UART_RAW_ENABLED
    for (unsigned axis = 0; axis < 3U; ++axis) {
        out->accel_raw[axis] = be16(b + 2U * axis);
        out->gyro_raw[axis] = be16(b + 8U + 2U * axis);
    }
    out->temp_raw = be16(b + 6);
    out->raw_available = true;
#endif
#if APP_SENSOR_PIPELINE_ENABLED
    for (unsigned axis = 0; axis < 3U; ++axis) {
        const int16_t raw_accel = be16(b + 2U * axis);
        const int16_t raw_gyro = be16(b + 8U + 2U * axis);
        if (raw_accel == INT16_MIN || raw_accel == INT16_MAX ||
            raw_gyro == INT16_MIN || raw_gyro == INT16_MAX) return SENSOR_BAD_DATA;
    }
#endif
    out->accel_g.x = be16(b) / accel_scale[APP_MPU_ACCEL_FS];
    out->accel_g.y = be16(b + 2) / accel_scale[APP_MPU_ACCEL_FS];
    out->accel_g.z = be16(b + 4) / accel_scale[APP_MPU_ACCEL_FS];
    out->gyro_dps.x = be16(b + 8) / gyro_scale[APP_MPU_GYRO_FS];
    out->gyro_dps.y = be16(b + 10) / gyro_scale[APP_MPU_GYRO_FS];
    out->gyro_dps.z = be16(b + 12) / gyro_scale[APP_MPU_GYRO_FS];
    sample_accept(&out->info, now);
    return SENSOR_OK;
}
#endif
