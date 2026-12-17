# Xử lý cảm biến

Cấu hình mặc định bật pipeline với profile NORMAL và I²C Fast Mode. IMU đọc ở 500 Hz, đi qua bước hiệu chuẩn theo cấu hình và LPF Butterworth bậc hai, rồi công bố ở 100 Hz. [Cách chọn profile](HARDWARE.md)

## Lưu đồ khi bật pipeline

```text
IMU   Đọc mẫu mới → đổi đơn vị → hiệu chuẩn → LPF 5 Hz → giảm nhịp ──┐
MAG   Đọc mẫu mới → đổi đơn vị → hiệu chuẩn → LPF 2 Hz ───────────────┤
VSS   Capture cạnh → median chu kỳ → tốc độ → estimate + LPF 2 Hz ───┼─> Snapshot
GNSS  Nhận NMEA → kiểm tra checksum, fix và tuổi mẫu ────────────────┘
```

Ở profile NORMAL mặc định, firmware thử đọc IMU mỗi 2 ms. Mỗi mẫu hợp lệ cập nhật bộ lọc. Sau mỗi 5 mẫu hợp lệ liên tiếp, firmware công bố giá trị lọc vào snapshot, tương ứng nhịp danh định 100 Hz. Nếu xảy ra lỗi hoặc gap lớn hơn 1,5 chu kỳ, firmware reset bộ lọc và bộ đếm rồi chờ đủ một chuỗi mẫu mới. Khi cảm biến chưa có data-ready, lượt đọc này được bỏ qua.

Khi bật pipeline, `UART_RAW_TO_ESP` phát đầu ra đã lọc qua `I/M/V`. Log mở rộng thêm `F/J/W` cho đầu vào trước pipeline, với `F` lấy một tập con IMU khoảng 100 Hz. `UART_RESEARCH` ghi đầu vào IMU ở nhịp thu nhận. [Định dạng UART](INTERFACES.md)

## Nhịp xử lý từng luồng

| Luồng | Khi tắt pipeline | Khi bật pipeline (mặc định) |
|---|---|---|
| IMU | Đọc 100 Hz, DLPF_CFG=4 | NORMAL/RESEARCH 500 Hz → 100 Hz, FALLBACK 200 Hz → 100 Hz. LPF accel/gyro 5 Hz |
| MAG | Thử đọc mỗi 50 ms | Thử đọc mỗi 20 ms, LPF 2 Hz theo Fs thiết kế của chip đã nhận diện |
| VSS | Median chu kỳ xung, stale sau 2 s | Giữ median, thêm estimate 20 Hz và LPF 2 Hz |
| GNSS | NMEA GGA/RMC, fix và tuổi mẫu theo epoch | Giữ cùng luồng GNSS |

MPU đọc data-ready và burst 14 byte. Driver từ kế dò HMC5883L, QMC5883L hoặc QMC5883P; lọc thiết kế ở 15 Hz cho HMC5883L và 50 Hz cho nhánh QMC. Rate mẫu thực tế phụ thuộc chip và thời gian đọc. `APP_FILTER_MASK` chọn LPF cho từng kênh. Bộ lọc dùng state riêng từng trục, seed từ mẫu hợp lệ đầu và reset khi mất chuỗi mẫu hoặc đổi hệ số. IMU chỉ phát khi đủ mẫu liên tiếp cho tỷ lệ 5:1 hoặc 2:1. VSS phân biệt cạnh mới và estimate dùng lại capture trước đó.

## Hiệu chuẩn

| Kênh | Dữ liệu cần thu |
|---|---|
| Accelerometer | Sáu mặt ±X, ±Y, ±Z khi đặt yên để tìm bias và scale |
| Gyroscope | Đứng yên, động cơ tắt để tìm bias từng trục |
| Magnetometer | Xoay đủ hướng trong cấu hình lắp cuối để fit hard/soft iron và xác định norm tham chiếu |
| VSS | Quãng đường tham chiếu và số xung hợp lệ để tính mét/xung |

Cấu hình hiện tại dùng hệ số identity/bias zero, mask hiệu chuẩn bằng 0. Sau khi xác minh kết quả đo, cập nhật hệ số và mask trong [calibration_config.h](../Common/Inc/calibration_config.h). VSS dùng `APP_VSS_METRES_PER_PULSE` trong [app_config.h](../Common/Inc/app_config.h); đối chiếu cả ngưỡng chu kỳ tối thiểu với dải tốc độ thực. [Định dạng dữ liệu đo và lệnh fit](../Tools/SignalAnalysis/README.md)

MAG chỉ dùng gate theo norm khi có hiệu chuẩn và reference phù hợp. Adaptive notch hiện tắt; log cũ khoảng 100 Hz có đỉnh 24–25 Hz nhưng thiếu RPM và capture 500 Hz để xác nhận.
