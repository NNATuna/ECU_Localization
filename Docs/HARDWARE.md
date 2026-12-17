# Phần cứng và cấu hình

STM32F103C8T6, LQFP48, Cortex-M3 72 MHz, Flash 64 KiB và SRAM 20 KiB. Bảng dưới lấy từ cấu hình firmware và [file CubeMX](../ECU_STM32_Localization.ioc). Xác nhận dây, cực tính và thiết bị trên board trước khi thử.

| Ngoại vi | Chân STM32 | Cấu hình |
|---|---|---|
| SWD | PA13 SWDIO, PA14 SWCLK | Debug/nạp firmware |
| I²C1 | PB6 SCL, PB7 SDA | MPU/MAG, 400 kHz mặc định |
| GNSS USART1 | PA9 TX, PA10 RX | 9600 8N1, DMA1 Ch5 RX circular |
| USART2 | PA2 TX, PA3 RX | 115200 cho `UART_PC`, 460800 cho `UART_RAW_TO_ESP` và `UART_RESEARCH`, DMA1 Ch7 TX |
| CAN | PA11 RX, PA12 TX | 500 kbit/s, sample point 88,9%, qua transceiver |
| VSS | PB0 | TIM3_CH3, capture cạnh lên, counter 1 MHz |
| LED | PB12 xanh, PB13 đỏ | GPIO output, firmware cấu hình active-high |

PB1 (MPU INT) và PA0 (GNSS PPS) chưa dùng. TIM2 dành cho HAL tick, SysTick cho FreeRTOS. I²C1 hiện đọc polling; I²C1_RX DMA và USART2_TX cùng dùng Ch7 trên chip này.

## Build và chọn profile

1. Import project có sẵn vào STM32CubeIDE bằng **Existing Projects into Workspace**. Build Debug (`-Og`) hoặc Release (`-Os`). Khi regenerate, giữ **Keep User Code** và kiểm tra lại TIM/DMA cùng bảng chân.
2. Chọn các cờ dưới đây trong **MCU GCC Compiler → Preprocessor** hoặc đối chiếu giá trị mặc định trong [app_config.h](../Common/Inc/app_config.h). Clean build sau khi đổi profile.

| Mục đích | Define |
|---|---|
| Mặc định | FreeRTOS, I²C Fast Mode 400 kHz, profile NORMAL IMU 500 Hz → 100 Hz, CAN v1, `UART_RAW_TO_ESP` |
| FALLBACK IMU 200 Hz | `APP_FILTER_PROFILE=APP_FILTER_PROFILE_FALLBACK`, `APP_I2C_FAST_MODE=0` để chạy Standard Mode 100 kHz |
| RESEARCH IMU 500 Hz | `APP_FILTER_PROFILE=APP_FILTER_PROFILE_RESEARCH`, `APP_UART_MODE=UART_RESEARCH`, `APP_I2C_FAST_MODE=1` |
| CAN v2 / ASCII mở rộng | Trên build có pipeline, thêm `APP_CAN_V2_ENABLED=1` / `APP_UART_EXTENDED_LOG=1` theo đích nhận |

Trước khi thử 400 kHz, đo rise time và xác nhận pull-up cùng các IC trên bus. CubeMX đặt I²C1 ở Fast Mode. Khi `APP_I2C_FAST_MODE=0`, mã khởi tạo đặt lại tốc độ về 100 kHz. [Checklist trên board](../Tests/Hardware/CHECKLIST.md)
