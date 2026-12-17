#ifndef CALIBRATION_CONFIG_H
#define CALIBRATION_CONFIG_H

/* Set the matching validity bit only after verifying the corresponding fit. */
#define APP_CALIBRATION_MASK          0U
#define APP_CALIBRATION_REVISION      0U
#define APP_ACCEL_BIAS_G              {0.0f, 0.0f, 0.0f}
#define APP_ACCEL_SCALE               {1.0f, 1.0f, 1.0f}
#define APP_GYRO_BIAS_DPS             {0.0f, 0.0f, 0.0f}
#define APP_MAG_BIAS_UT               {0.0f, 0.0f, 0.0f}
#define APP_MAG_MATRIX                {{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}}
/* 0 disables anomaly gating until a local reference is measured. */
#define APP_MAG_REFERENCE_UT          0.0f

#endif
