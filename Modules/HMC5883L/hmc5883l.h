#ifndef HMC5883L_H
#define HMC5883L_H
#include "app_config.h"
#include "sensor_data.h"
#if APP_I2C_ENABLED
#include "stm32f1xx_hal.h"

typedef enum {
    MAG_TYPE_NONE = 0,
    MAG_TYPE_HMC5883L,
    MAG_TYPE_QMC5883L,
    MAG_TYPE_QMC5883P
} mag_type_t;

typedef struct {
    I2C_HandleTypeDef *bus;
    vector3_t offset_ut, scale; /* Identity defaults are not a calibration. */
    uint8_t addr;
    mag_type_t type;
    bool ready;
#if APP_DEBUG_ENABLED && APP_UART_MODE == UART_PC
    i2c_transfer_t last_transfer;
#endif
} hmc5883l_t;

sensor_status_t hmc5883l_init(hmc5883l_t *m, I2C_HandleTypeDef *bus);
sensor_status_t hmc5883l_read(hmc5883l_t *m, mag_data_t *out, uint32_t now);
#endif
#endif
