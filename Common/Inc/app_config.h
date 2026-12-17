#ifndef APP_CONFIG_H
#define APP_CONFIG_H
/* All periods/ranges below are engineering proposals, to validate on the board. */
#ifndef APP_I2C_ENABLED
#define APP_I2C_ENABLED 1 /* Set to 1 only after CubeMX generated I2C1. */
#endif
#ifndef APP_GNSS_ENABLED
#define APP_GNSS_ENABLED 1 /* Generate USART1 RX IRQ; confirm module baud first. */
#endif
#ifndef APP_CAN_ENABLED
#define APP_CAN_ENABLED 1 /* Generate CAN; agree bitrate with ESP32 first. */
#endif
#ifndef APP_DEBUG_ENABLED
#define APP_DEBUG_ENABLED 1 /* USART2 debug UART is configured on PA2/PA3. */
#endif
#define UART_PC 1
#define UART_RAW_TO_ESP 3
#define UART_RESEARCH 4
#ifndef APP_UART_MODE
#define APP_UART_MODE UART_RAW_TO_ESP
#endif
#if APP_UART_MODE != UART_PC && APP_UART_MODE != UART_RAW_TO_ESP && APP_UART_MODE != UART_RESEARCH
#error "Unknown APP_UART_MODE"
#endif
#define APP_UART_RAW_ENABLED (APP_DEBUG_ENABLED && (APP_UART_MODE == UART_RAW_TO_ESP || APP_UART_MODE == UART_RESEARCH))
#if APP_UART_RAW_ENABLED
#define APP_UART_RAW_BAUD 460800U
#endif
#ifndef APP_LED_ENABLED
#define APP_LED_ENABLED 1 /* Confirm LED polarity before enabling. */
#endif
#ifndef APP_FREERTOS_ENABLED
#define APP_FREERTOS_ENABLED 1 /* Set to 1 only after FreeRTOS is enabled in CubeMX. */
#endif
#ifndef APP_GNSS_DMA_ENABLED
#define APP_GNSS_DMA_ENABLED 1 /* Set to 1 after DMA1 Channel 5 (USART1 RX) circular DMA is configured. */
#endif
#ifndef APP_DEBUG_DMA_ENABLED
#define APP_DEBUG_DMA_ENABLED 1 /* Set to 1 if Debug UART TX DMA is configured. */
#endif
#ifndef APP_I2C_BOOT_SCAN_ENABLED
#define APP_I2C_BOOT_SCAN_ENABLED 1 /* Scan once before the application tasks start. */
#endif
#ifndef APP_SENSOR_PIPELINE_ENABLED
#define APP_SENSOR_PIPELINE_ENABLED 1
#endif
#ifndef APP_UART_EXTENDED_LOG
#define APP_UART_EXTENDED_LOG 0 /* With pipeline + UART_RAW_TO_ESP, add pre-pipeline F/J/W. */
#endif
#if (APP_UART_MODE == UART_RESEARCH || APP_UART_EXTENDED_LOG) && !APP_SENSOR_PIPELINE_ENABLED
#error "Research and extended UART logs require the sensor pipeline"
#endif
#ifndef APP_CAN_V2_ENABLED
#define APP_CAN_V2_ENABLED 0
#endif
#ifndef APP_I2C_FAST_MODE
#define APP_I2C_FAST_MODE 1
#endif
#ifndef APP_RUNTIME_DIAGNOSTICS
#define APP_RUNTIME_DIAGNOSTICS 0
#endif
#if APP_RUNTIME_DIAGNOSTICS && (!APP_FREERTOS_ENABLED || !APP_DEBUG_ENABLED)
#error "Runtime diagnostics need the RTOS debug task"
#endif
#if APP_CAN_V2_ENABLED && (!APP_CAN_ENABLED || !APP_SENSOR_PIPELINE_ENABLED)
#error "CAN v2 requires CAN and the sensor pipeline"
#endif
#if APP_SENSOR_PIPELINE_ENABLED
#include "filter_config.h"
#if APP_IMU_RAW_HZ == 500U && !APP_I2C_FAST_MODE && APP_I2C_ENABLED
#error "500 Hz bring-up requires verified I2C Fast Mode, or select the 200 Hz profile"
#endif
#endif
#define APP_TASK_SENSOR_STACK_WORDS 256U /* 1024 bytes */
#define APP_TASK_COMM_STACK_WORDS 192U   /* 768 bytes */
#define APP_TASK_DEBUG_STACK_WORDS 256U  /* 1024 bytes */
#define APP_TASK_SENSOR_PRIO 3U
#define APP_TASK_COMM_PRIO 2U
#define APP_TASK_DEBUG_PRIO 1U
#define APP_GNSS_DMA_BUF_SIZE 512U
#if APP_SENSOR_PIPELINE_ENABLED
#define APP_IMU_PERIOD_MS (1000U / APP_IMU_RAW_HZ)
#define APP_MAG_PERIOD_MS (1000U / APP_MAG_RAW_HZ)
#define APP_MPU_DLPF APP_IMU_DLPF_CFG
#define APP_MPU_SAMPLE_DIV APP_IMU_SMPLRT_DIV
#if APP_I2C_FAST_MODE
#define APP_I2C_SAMPLE_TIMEOUT_MS 1U
#else
#define APP_I2C_SAMPLE_TIMEOUT_MS 3U /* A 14-byte IMU burst takes over 1 ms at 100 kHz. */
#endif
#else
#define APP_IMU_PERIOD_MS 10U
#define APP_MAG_PERIOD_MS 50U
#define APP_MPU_DLPF 4U
#define APP_MPU_SAMPLE_DIV 9U
#define APP_I2C_SAMPLE_TIMEOUT_MS APP_I2C_TIMEOUT_MS
#endif
#define APP_CAN_PERIOD_MS 100U
#if APP_UART_RAW_ENABLED
#define APP_DEBUG_PERIOD_MS 2U /* Drain queued records into USART2 TX DMA. */
#else
#define APP_DEBUG_PERIOD_MS 1000U
#endif
#define APP_IMU_TIMEOUT_MS 200U
#define APP_MAG_TIMEOUT_MS 500U
#define APP_GNSS_TIMEOUT_MS 2500U
#define APP_RETRY_MS 2000U
#define APP_I2C_TIMEOUT_MS 25U
#define APP_CAN_TX_TIMEOUT_MS 100U
#define APP_CAN_RECOVERY_MS 1000U
#define APP_GNSS_RING_SIZE 512U
#define APP_GNSS_POLL_BUDGET 128U
#define APP_NMEA_LINE_SIZE 128U
#define APP_MPU_ADDRESS 0x68U /* AD0 low proposal; confirm wiring (0x68/0x69). */
#define APP_MPU_ACCEL_FS 0U /* +/-2g; 0..3 => 2/4/8/16 g. */
#define APP_MPU_GYRO_FS 0U /* +/-250 dps; 0..3 => 250/500/1000/2000. */
#define APP_HMC_CONFIG_A 0x70U /* 8 averages, 15 Hz, normal measurement. */
#define APP_HMC_GAIN 1U /* +/-1.3 gauss. */
#define APP_LED_ACTIVE_HIGH 1 /* Proposal only; APP_LED_ENABLED defaults off. */
/* PB0 / TIM3_CH3: 65 mm wheel, 20 rising edges/rev, 1:1 drive. */
#define APP_VSS_METRES_PER_PULSE 0.010210176f /* pi * 0.065 / 20 metres */
#define APP_VSS_MINIMUM_PERIOD_US 1000U
#define APP_VSS_STALE_US 2000000U
#define APP_VSS_INPUT_FILTER 15U /* TIM3 IC3F: 8 samples at fDTS/32. */
#if APP_VSS_INPUT_FILTER > 15U
#error "Invalid TIM3 VSS input filter"
#endif
/* Debug binding: USART2 on PA2 (TX) / PA3 (RX). */
#ifndef APP_DEBUG_UART
#define APP_DEBUG_UART huart2
#endif
#if APP_MPU_ACCEL_FS > 3U || APP_MPU_GYRO_FS > 3U || APP_MPU_DLPF > 6U || APP_HMC_GAIN > 7U
#error "Invalid sensor range/filter configuration"
#endif
#if APP_GNSS_RING_SIZE < 2U || APP_GNSS_RING_SIZE > 65535U || APP_NMEA_LINE_SIZE < 16U || APP_GNSS_DMA_BUF_SIZE < 64U
#error "Invalid GNSS buffer dimensions"
#endif
#if APP_IMU_PERIOD_MS == 0U || APP_MAG_PERIOD_MS == 0U || APP_CAN_PERIOD_MS == 0U || APP_DEBUG_PERIOD_MS == 0U
#error "Task periods must be nonzero"
#endif
#endif
