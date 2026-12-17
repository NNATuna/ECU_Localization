# Phiếu kiểm tra phần cứng

Trạng thái phần cứng **chưa chạy**. STM32CubeProgrammer 2.22.0 không phát hiện ST-Link trong lần xác minh này. Kết quả host và build được ghi trong [TESTING](../../Docs/TESTING.md).

- Ngày/người thực hiện:
- Phiên bản source hoặc hash:
- MCU/thạch anh, nguồn:
- APP flags/ranges/periods:
- GNSS/baud/update rate:
- IC la bàn/địa chỉ MPU:
- CAN bitrate/sample point/termination/node ACK:
- UART debug/chân/baud:
- VSS route/conditioning/clock/hệ số:
- Dụng cụ, log/capture đính kèm:

| Hạng mục | Chưa chạy / PASS / FAIL | Quan sát, thời gian, tệp bằng chứng |
|---|---|---|
| Đo heap free/min, stack high-water, hook overflow/malloc và CPU load | Chưa chạy | Dùng build có APP_RUNTIME_DIAGNOSTICS. Kiểm tra margin runtime ≥25%. |
| LED theo state, đúng cực tính | Chưa chạy | |
| IMU ID/range/data-ready/đơn vị | Chưa chạy | |
| IMU rút/cắm, retry | Chưa chạy | |
| HMC ID/thứ tự trục/gain/overflow | Chưa chạy | |
| HMC rút/cắm, retry | Chưa chạy | |
| I²C SDA/SCL kẹt: thời gian vòng lặp | Chưa chạy | |
| GNSS fix/no-fix/timeout | Chưa chạy | |
| GNSS checksum/rác/overflow/resync | Chưa chạy | |
| GGA quality timeout khi RMC còn chạy | Chưa chạy | |
| VSS PB0/TIM3: quy đổi/glitch/stale/wrap/overcapture | Chưa chạy | Đo cả đoạn mất cạnh, hold, capture/estimate sequence và phục hồi. |
| CAN matrix/chu kỳ/ACK/cặp GNSS | Chưa chạy | |
| CAN thiếu ACK/mailbox/bus-off/recovery | Chưa chạy | |
| UART log/busy/tắt IRQ/timeout/bandwidth | Chưa chạy | |
| Mất cảm biến/GNSS/CAN đồng thời | Chưa chạy | |
| CubeMX regenerate giữ USER CODE/build paths | Chưa chạy | |
| I²C 400 kHz với logic analyzer | Chưa chạy | Xác nhận rise time, pull-up, clock stretching, WHO_AM_I/AD0/readback và bus lỗi. |
| IMU NORMAL/RESEARCH/FALLBACK và MAG dưới tải | Chưa chạy | ≥60 s/profile, đếm mẫu mới và missed, deadline, jitter p50/p95/max, clipping và alias. |
| CAN v2 end-to-end với ESP32-S3 | Chưa chạy | Xác nhận ID/bitrate/termination, loss/cross-group, wrap và reset, ACK/deadline và bus-off. |
| UART ASCII mở rộng và binary stress | Chưa chạy | ≥60 s/profile, theo dõi CRC, queue high-water, drop, bytes/s và mất acquisition. |
| Calibration, A/B và notch | Chưa chạy | Gá cố định, đo sáu mặt, gyro đứng yên và MAG 3D. Thu RPM, 500 Hz, nhiều lượt off/ignition/idle, quay/phanh và bài thử đường phù hợp. |
