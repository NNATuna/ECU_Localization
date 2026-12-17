# ECU STM32 Localization

Firmware cho STM32F103C8T6 thu nhận IMU, từ kế, GNSS và xung VSS. Node gửi dữ liệu và trạng thái qua CAN cho ESP32-S3, đồng thời ghi log qua UART.

## Bắt đầu

1. Import project có sẵn trong STM32CubeIDE và build Debug hoặc Release. Build mặc định dùng FreeRTOS, I²C Fast Mode 400 kHz, pipeline IMU 500 Hz → 100 Hz, CAN v1 và `UART_RAW_TO_ESP`.
2. Tra bảng chân, baud và các cờ build thử nghiệm trong [Phần cứng và cấu hình](Docs/HARDWARE.md).
3. Chạy bộ test host từ thư mục gốc.

```powershell
.\Tests\Host\run.ps1
```

## Tài liệu

| Nội dung | Đọc ở đâu |
|---|---|
| Luồng dữ liệu, các task và các phần của repo | [Kiến trúc](Docs/ARCHITECTURE.md) |
| Pinout, CubeMX và profile build | [Phần cứng và cấu hình](Docs/HARDWARE.md) |
| Pipeline lọc và hiệu chuẩn | [Xử lý cảm biến](Docs/SENSOR_PROCESSING.md) |
| Định dạng CAN và UART | [Giao tiếp](Docs/INTERFACES.md) |
| Kết quả host/build và kiểm thử trên board | [Kiểm thử](Docs/TESTING.md) |
"# ECU_Localization" 
