# Kiến trúc firmware

STM32F103C8T6 là node thu nhận và xử lý tín hiệu cho hệ thống định vị. Firmware đọc IMU, từ kế, GNSS và xung tốc độ, sau đó phát dữ liệu và trạng thái qua CAN. UART phục vụ chẩn đoán và ghi log. ESP32-S3 là đích tích hợp hợp nhất cảm biến và Dead Reckoning.

Build mặc định chạy **FreeRTOS, I²C 100 kHz, CAN v1, UART_RAW_TO_ESP**. Pipeline hiệu chuẩn và lọc, CAN v2 và UART nhị phân là các lựa chọn khi build. Tần số ghi trong tài liệu là cấu hình hoặc mục tiêu theo profile.

## Luồng toàn dự án

Khi cấp nguồn, `main.c` khởi tạo HAL, clock, GPIO, DMA, I²C, CAN, UART và TIM3. Sau đó `app_init()` chuẩn bị các luồng cảm biến, CAN và UART. FreeRTOS bắt đầu chạy các task ứng dụng.

```text
IMU/MAG qua I²C1 ─────────┐
GNSS qua USART1 + DMA ────┼──> STM32: SensorTask
VSS qua TIM3 capture ────┘       │
                                 ├─> Snapshot ──> CommunicationTask ──> CAN ──> ESP32-S3
                                 │       └─> UartDebugTask ──> UART_PC
                                 └─> Hàng đợi log ──> UartDebugTask
                                                       └─> UART_RAW_TO_ESP / UART_RESEARCH
                                                                             └─> File log ──> PC
```

1. **Thu nhận và xử lý.** SensorTask đọc IMU/MAG, giải mã GNSS và tính tốc độ từ xung VSS. Pipeline tùy chọn thêm hiệu chuẩn và lọc theo profile. [Lưu đồ từng cảm biến](SENSOR_PROCESSING.md)
2. **Gửi dữ liệu vận hành.** Snapshot giữ mẫu mới nhất của mỗi luồng cùng trạng thái và thời điểm lấy mẫu. CommunicationTask đọc snapshot và đóng gói CAN. Hợp nhất cảm biến và Dead Reckoning thuộc phía ESP32-S3; repo này triển khai và kiểm thử phía phát STM32.
3. **Ghi log và phân tích.** `UART_PC` dùng để quan sát trạng thái. `UART_RAW_TO_ESP` gửi log ASCII tới gateway ESP32. `UART_RESEARCH` ghi log nhị phân để phân tích trên PC. Hệ số hiệu chuẩn đề xuất từ Python được xem xét trước khi đưa vào cấu hình và build lại. [Công cụ PC](../Tools/SignalAnalysis/README.md)

## Trách nhiệm trong mã nguồn

| Khu vực | Trách nhiệm |
|---|---|
| `Core/`, `Drivers/`, `Middlewares/` | Entry point, clock, GPIO, timer, DMA, HAL và FreeRTOS |
| `Application/` | Khởi tạo, lập lịch, pipeline cảm biến, công bố snapshot và điều phối truyền |
| `Modules/` | Driver MPU/MAG, NMEA, VSS, Biquad/Butterworth, hiệu chuẩn, mã hóa CAN/UART và LED trạng thái |
| `Common/Inc/` | Cờ build, các profile, hệ số hiệu chuẩn và kiểu dữ liệu dùng chung |
| `Tests/`, `Tools/SignalAnalysis/` | Kiểm thử host/board, đọc log, phân tích phổ và fit hiệu chuẩn |

## Lịch chạy và tính hợp lệ

| Task ứng dụng | Priority | Nhịp |
|---|---:|---|
| SensorTask | 3 | 10 ms mặc định, 5 ms FALLBACK, 2 ms NORMAL/RESEARCH |
| CommunicationTask | 2 | Chu kỳ CAN v1 100 ms, poll CAN v2 mỗi 1 ms |
| UartDebugTask | 1 | `UART_RAW_TO_ESP` và `UART_RESEARCH` poll 2 ms, `UART_PC` 1 s |

SensorTask sở hữu I²C và dữ liệu đang xử lý. Task công bố bản sao dưới mutex; reader dùng cùng mutex để lấy snapshot. I/O và tính toán nằm ngoài vùng khóa. ISR giữ công việc ngắn như ghi capture hoặc báo sự kiện DMA. Khi `APP_FREERTOS_ENABLED=0`, firmware gọi các bước này tuần tự trong `app_poll()`.

Mỗi luồng có trạng thái, thời điểm và sequence để bên nhận nhận biết dữ liệu mới, cũ hoặc lỗi. TIM2 cấp tick HAL 1 ms. TIM3 cấp thời gian µs cho VSS và log. Mốc IMU/MAG là lúc hoàn tất đọc, mốc GNSS là lúc parser xử lý fix mới, VSS có mốc capture và estimate riêng. Clock STM32 và ESP32-S3 chạy độc lập.

## Đọc tiếp

| Cần tìm | Tài liệu |
|---|---|
| Cắm dây, chọn profile, build | [Phần cứng và cấu hình](HARDWARE.md) |
| Hiểu lọc và hiệu chuẩn | [Xử lý cảm biến](SENSOR_PROCESSING.md) |
| Đọc hoặc tích hợp CAN/UART | [Giao tiếp](INTERFACES.md) |
| Chạy test và xem phần chưa xác minh | [Kiểm thử](TESTING.md) |
