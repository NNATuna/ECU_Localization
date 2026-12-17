#include "hmc5883l.h"
#if APP_I2C_ENABLED
#include <string.h>

static HAL_StatusTypeDef read_reg(hmc5883l_t *m, uint8_t reg, uint8_t *p, uint16_t n)
{
    /* HAL waits for BUSY to clear while the previous STOP completes. */
    const uint32_t timeout = m->ready ? APP_I2C_SAMPLE_TIMEOUT_MS : APP_I2C_TIMEOUT_MS;
    const HAL_StatusTypeDef status = HAL_I2C_Mem_Read(m->bus, (uint16_t)(m->addr << 1),
                                                     reg, I2C_MEMADD_SIZE_8BIT, p, n, timeout);
#if APP_DEBUG_ENABLED && APP_UART_MODE == UART_PC
    m->last_transfer = (i2c_transfer_t){m->bus->ErrorCode, m->addr, reg, n, status,
                                       status == HAL_OK ? p[0] : 0, 'R'};
#endif
    return status;
}

static HAL_StatusTypeDef write_regs(hmc5883l_t *m, uint8_t reg, uint8_t *p, uint16_t n)
{
    const HAL_StatusTypeDef status = HAL_I2C_Mem_Write(m->bus, (uint16_t)(m->addr << 1),
                                                      reg, I2C_MEMADD_SIZE_8BIT, p, n, APP_I2C_TIMEOUT_MS);
#if APP_DEBUG_ENABLED && APP_UART_MODE == UART_PC
    m->last_transfer = (i2c_transfer_t){m->bus->ErrorCode, m->addr, reg, n, status, p[0], 'W'};
#endif
    return status;
}

static HAL_StatusTypeDef write_reg(hmc5883l_t *m, uint8_t reg, uint8_t val)
{
    return write_regs(m, reg, &val, 1);
}

static int16_t be16(const uint8_t *p) { return (int16_t)((uint16_t)p[0] << 8 | p[1]); }
static int16_t le16(const uint8_t *p) { return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8)); }

sensor_status_t hmc5883l_init(hmc5883l_t *m, I2C_HandleTypeDef *bus)
{
    uint8_t id[3];
    uint8_t config[3] = {APP_HMC_CONFIG_A, APP_HMC_GAIN << 5, 0x00};
    m->bus = bus;
    m->ready = false;
    m->type = MAG_TYPE_NONE;
    m->offset_ut = (vector3_t){0, 0, 0};
    m->scale = (vector3_t){1, 1, 1};

    if (APP_HMC_GAIN > 7U) return SENSOR_BAD_DATA;

    /* 1. Try Honeywell HMC5883L at 0x1E */
    m->addr = 0x1EU;
    if (read_reg(m, 0x0A, id, 3) == HAL_OK && memcmp(id, "H43", 3) == 0) {
        if (write_regs(m, 0x00, config, sizeof(config)) == HAL_OK) {
            m->type = MAG_TYPE_HMC5883L;
            m->ready = true;
            return SENSOR_STARTING;
        }
    }

    /* 2. Try QMC5883L (DA5883) at 0x0D (very common on GY-271 modules) */
    m->addr = 0x0DU;
    uint8_t qmc_id = 0;
    if (read_reg(m, 0x0D, &qmc_id, 1) == HAL_OK && qmc_id == 0xFFU) {
        /* Set/Reset period register = 0x01 */
        write_reg(m, 0x0B, 0x01);
        /* Continuous mode, 200 Hz ODR, 8 Gauss range, 512 oversampling: 0x1D */
        if (write_reg(m, 0x09, 0x1D) == HAL_OK) {
            m->type = MAG_TYPE_QMC5883L;
            m->ready = true;
            return SENSOR_STARTING;
        }
    }

    /* 3. QMC5883P uses a different register map at 7-bit address 0x2C.
       QST QMC5883P datasheet Rev. E: CHIPID=0x80, normal mode at 50 Hz,
       +/-8 G (3750 LSB/G), set/reset enabled. Confirm ID before writing. */
    m->addr = 0x2CU;
    uint8_t qmc_p_id = 0;
    if (read_reg(m, 0x00, &qmc_p_id, 1) == HAL_OK) {
        if (qmc_p_id != 0x80U) return SENSOR_BAD_DATA;
        if (write_reg(m, 0x0A, 0x00) != HAL_OK || /* Suspend before mode change */
            write_reg(m, 0x29, 0x06) != HAL_OK || /* Axis sign setup */
            write_reg(m, 0x0B, 0x08) != HAL_OK || /* +/-8 G, set/reset on */
            write_reg(m, 0x0A, 0x05) != HAL_OK) { /* Normal, 50 Hz, OSR1=8 */
            return SENSOR_IO_ERROR;
        }
        m->type = MAG_TYPE_QMC5883P;
        m->ready = true;
        return SENSOR_STARTING;
    }

    return SENSOR_IO_ERROR;
}

sensor_status_t hmc5883l_read(hmc5883l_t *m, mag_data_t *out, uint32_t now)
{
#if APP_UART_RAW_ENABLED
    out->raw_available = false;
    out->overflow = false;
#endif
    if (!m->ready) return SENSOR_STARTING;

    if (m->type == MAG_TYPE_HMC5883L) {
        /* Honeywell gain table: counts per gauss; 1 gauss = 100 microtesla. */
        static const float counts[] = {1370, 1090, 820, 660, 440, 390, 330, 230};
        uint8_t status, b[6];
        int16_t x, y, z;
        float k = 100.0f / counts[APP_HMC_GAIN];

        if (read_reg(m, 0x09, &status, 1) != HAL_OK) return SENSOR_IO_ERROR;
        if (!(status & 3U)) return SENSOR_STARTING;
        if (read_reg(m, 0x03, b, 6) != HAL_OK) return SENSOR_IO_ERROR;
        if (!(status & 1U)) return SENSOR_STARTING;

        x = be16(b); z = be16(b + 2); y = be16(b + 4); /* Register order X,Z,Y */
#if APP_UART_RAW_ENABLED
        out->axes_raw[0] = x; out->axes_raw[1] = y; out->axes_raw[2] = z;
        out->raw_available = true;
        out->overflow = x == -4096 || y == -4096 || z == -4096;
#endif
        if (x == -4096 || y == -4096 || z == -4096) return SENSOR_BAD_DATA;

        out->field_ut.x = (x * k - m->offset_ut.x) * m->scale.x;
        out->field_ut.y = (y * k - m->offset_ut.y) * m->scale.y;
        out->field_ut.z = (z * k - m->offset_ut.z) * m->scale.z;
        sample_accept(&out->info, now);
        return SENSOR_OK;
    } else if (m->type == MAG_TYPE_QMC5883L) {
        /* QMC5883L at +/-8 Gauss: sensitivity is 3000 LSB/Gauss -> 100 / 3000 uT/LSB */
        uint8_t status, b[6];
        int16_t x, y, z;
        const float k = 100.0f / 3000.0f;

        if (read_reg(m, 0x06, &status, 1) != HAL_OK) return SENSOR_IO_ERROR;
        if (!(status & 1U)) return SENSOR_STARTING; /* Data ready */
        if (read_reg(m, 0x00, b, 6) != HAL_OK) return SENSOR_IO_ERROR;

        x = le16(b); y = le16(b + 2); z = le16(b + 4); /* Little endian X,Y,Z */
#if APP_UART_RAW_ENABLED
        out->axes_raw[0] = x; out->axes_raw[1] = y; out->axes_raw[2] = z;
        out->raw_available = true;
        out->overflow = (status & 2U) != 0U;
#endif
        if (status & 2U) return SENSOR_BAD_DATA;
        out->field_ut.x = (x * k - m->offset_ut.x) * m->scale.x;
        out->field_ut.y = (y * k - m->offset_ut.y) * m->scale.y;
        out->field_ut.z = (z * k - m->offset_ut.z) * m->scale.z;
        sample_accept(&out->info, now);
        return SENSOR_OK;
    }

    if (m->type == MAG_TYPE_QMC5883P) {
        uint8_t status, b[6];
        const float k = 100.0f / 3750.0f; /* +/-8 G: LSB -> microtesla */

        if (read_reg(m, 0x09, &status, 1) != HAL_OK) return SENSOR_IO_ERROR;
#if APP_UART_RAW_ENABLED
        out->overflow = (status & 2U) != 0U;
        if (out->overflow) {
            if ((status & 1U) && read_reg(m, 0x01, b, sizeof(b)) == HAL_OK) {
                for (unsigned axis = 0; axis < 3U; ++axis)
                    out->axes_raw[axis] = le16(b + 2U * axis);
                out->raw_available = true;
            }
            return SENSOR_BAD_DATA;
        }
#else
        if (status & 2U) return SENSOR_BAD_DATA; /* Overflow: reject sample */
#endif
        if (!(status & 1U)) return SENSOR_STARTING;
        if (read_reg(m, 0x01, b, sizeof(b)) != HAL_OK) return SENSOR_IO_ERROR;
#if APP_UART_RAW_ENABLED
        for (unsigned axis = 0; axis < 3U; ++axis)
            out->axes_raw[axis] = le16(b + 2U * axis);
        out->raw_available = true;
#endif

        out->field_ut.x = (le16(b) * k - m->offset_ut.x) * m->scale.x;
        out->field_ut.y = (le16(b + 2) * k - m->offset_ut.y) * m->scale.y;
        out->field_ut.z = (le16(b + 4) * k - m->offset_ut.z) * m->scale.z;
        sample_accept(&out->info, now);
        return SENSOR_OK;
    }

    return SENSOR_BAD_DATA;
}
#endif
