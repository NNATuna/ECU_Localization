#ifndef FILTER_CONFIG_H
#define FILTER_CONFIG_H

/* Design profiles. app_config.h selects whether to activate the pipeline. */
#define APP_FILTER_PROFILE_NORMAL      1U
#define APP_FILTER_PROFILE_RESEARCH    2U
#define APP_FILTER_PROFILE_FALLBACK    3U

#ifndef APP_FILTER_PROFILE
#define APP_FILTER_PROFILE APP_FILTER_PROFILE_NORMAL
#endif

#if APP_FILTER_PROFILE == APP_FILTER_PROFILE_NORMAL
#define APP_IMU_DLPF_CFG 3U
#define APP_IMU_SMPLRT_DIV 1U
#elif APP_FILTER_PROFILE == APP_FILTER_PROFILE_RESEARCH
#define APP_IMU_DLPF_CFG 2U
#define APP_IMU_SMPLRT_DIV 1U
#elif APP_FILTER_PROFILE == APP_FILTER_PROFILE_FALLBACK
#define APP_IMU_DLPF_CFG 3U
#define APP_IMU_SMPLRT_DIV 4U
#else
#error "Unknown sensor filter profile"
#endif

#define APP_IMU_RAW_HZ             (1000U / (APP_IMU_SMPLRT_DIV + 1U))
#define APP_IMU_OUTPUT_HZ          100U
#define APP_ACCEL_LPF_HZ           5.0f
#ifndef APP_GYRO_LPF_HZ
#define APP_GYRO_LPF_HZ            5.0f /* Override with 10.0f for A/B testing. */
#endif
#define APP_MAG_RAW_HZ             50U
#define APP_MAG_LPF_HZ             2.0f
#define APP_VSS_OUTPUT_HZ          20U
#define APP_VSS_LPF_HZ             2.0f
#define APP_ADAPTIVE_NOTCH_ENABLE  0
#ifndef APP_FILTER_MASK
#define APP_FILTER_MASK            0x0fU /* Accel, gyro, MAG, VSS LPF bits. */
#endif
#define APP_SENSOR_CONFIG_REVISION 1U

#if APP_IMU_RAW_HZ * (APP_IMU_SMPLRT_DIV + 1U) != 1000U
#error "IMU rate and divider disagree for the 1 kHz DLPF base rate"
#endif
#if APP_IMU_OUTPUT_HZ == 0U || APP_IMU_RAW_HZ % APP_IMU_OUTPUT_HZ != 0U
#error "IMU output rate must divide the acquisition rate"
#endif
#if 1000U % APP_IMU_RAW_HZ != 0U || 1000U % APP_MAG_RAW_HZ != 0U || 1000U % APP_VSS_OUTPUT_HZ != 0U
#error "Task rates must fit a whole number of milliseconds"
#endif
#if (APP_FILTER_MASK & ~0x0fU) != 0U
#error "Invalid LPF mask"
#endif

#endif
