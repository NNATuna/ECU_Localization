#ifndef MPU6050_H
#define MPU6050_H
#include "app_config.h"
#include "sensor_data.h"
#if APP_I2C_ENABLED
#include "stm32f1xx_hal.h"
typedef struct {
    I2C_HandleTypeDef *bus;
    uint8_t addr;
    bool ready;
#if APP_DEBUG_ENABLED && APP_UART_MODE == UART_PC
    i2c_transfer_t last_transfer, primary_probe;
#endif
#if APP_UART_RAW_ENABLED
    bool mpu6050_detected;
#endif
} mpu6050_t;
sensor_status_t mpu6050_init(mpu6050_t *m, I2C_HandleTypeDef *bus);
sensor_status_t mpu6050_read(mpu6050_t *m, imu_data_t *out, uint32_t now);
#endif
#endif
