# Giao tiếp CAN và UART

## CAN

STM32 phát CAN classic ID chuẩn 11 bit, DLC 8, little-endian, 500 kbit/s. **CAN v1** là mặc định, phát một snapshot mỗi 100 ms. **CAN v2** là chế độ thử nghiệm bật riêng trên build có pipeline; giữ đơn vị các frame dữ liệu và thêm metadata để ghép nhóm. Receiver ESP32-S3 chưa được xác minh.

### Frame dữ liệu dùng chung

Các trường rời là u8 nếu bảng không ghi kiểu khác. Trạng thái cảm biến `0=NOT_CONFIGURED`, `1=STARTING`, `2=OK`, `3=NO_FIX`, `4=STALE`, `5=IO_ERROR`, `6=BAD_DATA`.

| ID | Payload theo thứ tự |
|---|---|
| `0x200`–`0x202` | XYZ int16, status, seq low8. Lần lượt 1 mg, 0,1 deg/s và 0,1 µT mỗi LSB. Sentinel mỗi trục `0x8000`. |
| `0x203` / `0x204` | Lat/lon int32 (độ ×10⁷), status, seq, cycle, tuổi theo 100 ms (254 bão hòa, 255 invalid). Sentinel tọa độ `INT32_MIN`. |
| `0x205` | Status, fix (bit 0), GGA quality, số vệ tinh, HDOP ×100 u16, seq, cycle. Giá trị thiếu của quality/vệ tinh/HDOP lần lượt là 255/255/65535. |
| `0x206` | Tốc độ u16 (0,01 m/s), status, seq, tổng xung u32. Tốc độ 65535 là invalid, 65534 là bão hòa. |
| `0x207` | Version, ECU state (0 khởi động, 1 hoạt động, 2 suy giảm), CAN status, cycle, uptime ms u32. |

CAN v1 ghép ba frame GNSS theo cùng seq và cycle trong cửa sổ 100 ms. Chỉ dùng dữ liệu khi status OK, không có sentinel và GNSS có fix. Seq lặp là cùng mẫu.

### Nhóm CAN v2

| Nhóm | Frame theo thứ tự phát | Metadata và nhịp mục tiêu |
|---|---|---|
| IMU | `0x208 → 0x200 → 0x201` | Timestamp µs low32 + output seq u32, 100 Hz / deadline <10 ms |
| MAG | `0x209 → 0x202` | Timestamp µs low32 + output seq u32, tối đa 50 Hz / <20 ms |
| VSS | `0x20A → 0x206 → 0x20B` | 20A chứa estimate timestamp low32 + estimate seq u32. 20B chứa capture timestamp low32 + capture seq low24 + estimate seq low8. Byte 3 của 206 dùng estimate seq low8. 20 Hz / <50 ms |
| GNSS | `0x20C → 0x203 → 0x204 → 0x205` | Timestamp fix low32, seq, cycle, hai byte zero. Mẫu mới + heartbeat 10 Hz / <100 ms |
| Trạng thái | `0x207`, `0x20D` | 207 báo version 2. 20D chứa version, profile (1 NORMAL/2 RESEARCH/3 FALLBACK), mask hiệu chuẩn, frame ID 0 (trục cảm biến), mask LPF, quality flags, revision u16. 10 Hz, 20D cũng phát khi quality đổi. |

Receiver bắt đầu từ metadata, kiểm tra thứ tự, seq/tag low8 và cycle của GNSS. Bỏ nhóm khi thiếu frame, sai tag hoặc quá hạn. Timestamp là đồng hồ STM32, wrap low32 khoảng 71,6 phút. Xóa trạng thái ghép/unwrap khi nhận ra MCU reset. VSS có thể xuất estimate mới từ capture cũ. [Encoder v1](../Modules/CAN/can_protocol.c) · [Encoder v2 và kiểm tra nhóm](../Modules/CAN/can_protocol_v2.c)

## UART

USART2 dùng 8N1, PA2 TX. Nối chung GND với adapter/gateway. Chọn cờ `APP_UART_MODE` trước khi build.

| Mode | Baud | Nội dung |
|---|---:|---|
| `UART_PC` | 115200 | Log chẩn đoán dễ đọc, khoảng 1 lần/giây |
| `UART_RAW_TO_ESP` (mặc định) | 460800 | ASCII theo type cho gateway ESP32 và phân tích offline |
| `UART_RESEARCH` | 460800 | Binary cho IMU đủ rate và diagnostics, cần pipeline |

### `UART_RAW_TO_ESP` và `UART_RESEARCH`

`UART_RAW_TO_ESP` có dạng `$TYPE,seq,t_us,<payload>*HHHH\n`. CRC-16/CCITT-FALSE tính sau `$` đến trước `*`. `seq` là u32 riêng từng type, có thể nhảy khi queue đầy. `t_us` là timestamp TIM3 u64, trường thiếu ghi `NA`.

| Type | Payload chính |
|---|---|
| I, M, V | IMU (mg/mdps), từ kế (nT) và VSS (mm/s). Khi bật pipeline, các trường giá trị chứa đầu ra đã lọc và các trường counts/chu kỳ thô ghi `NA`. |
| G, P, T | GNSS fix/quality, cạnh và chu kỳ xung, nhiệt độ m°C |
| E, C, D, B | Trạng thái ECU, CAN counters, queue/TX diagnostics, cấu hình boot định kỳ |
| F, J, W | Khi bật `APP_UART_EXTENDED_LOG=1`: đầu vào IMU/MAG/VSS trước pipeline. Số trường và thứ tự giống `I/M/V` tương ứng (15/9/9). |
| X, Y | Khi bật ASCII mở rộng: cấu hình profile và counters timing. |

Khi bật pipeline, `I` công bố IMU đã lọc ở khoảng 100 Hz và `F` ghi tập con IMU trước pipeline ở khoảng 100 Hz. Trường tốc độ đã lọc của `V` nằm ở vị trí thứ hai trong payload. `W` chứa tốc độ từ chu kỳ xung tức thời và tốc độ từ bộ trung vị của module VSS, trước LPF của pipeline. Khi pipeline tắt, `I/M/V` dùng dữ liệu trực tiếp từ driver/module.

Dùng RESEARCH để ghi đủ rate IMU. Frame binary dùng thứ tự `A5 5A`, version u8 (1), type u8, length u8 (payload tối đa 62 B), seq u32, TIM3 µs u64, payload, CRC16 u16. Trường nhiều byte little-endian, CRC từ version đến hết payload. Type 1 chứa 16 B gồm accel XYZ, gyro XYZ và nhiệt độ (bảy int16 counts), valid u8 và status u8. Types 2–5 tương ứng X/D/Y/B, với presence mask u16 rồi các trường u32. [Mã phát và thứ tự các trường](../Application/Src/uart_debug_task.c) · [Payload cảm biến](../Application/Src/sensor_task.c) · [Parser PC](../Tools/SignalAnalysis/analyze_logs.py)
