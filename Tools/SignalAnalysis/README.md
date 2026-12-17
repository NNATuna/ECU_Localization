# Phân tích log và fit calibration trên máy tính

Tạo môi trường Python và cài thư viện từ `requirements.txt` trong thư mục này. Các lệnh dưới đây chạy từ thư mục gốc project.

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r Tools/SignalAnalysis/requirements.txt
.\.venv\Scripts\python.exe -B Tools/SignalAnalysis/analyze_logs.py capture.log --output analysis.json
.\.venv\Scripts\python.exe -B Tools/SignalAnalysis/analyze_logs.py capture.bin --binary
```

`analyze_logs.py` đọc ECU_LOG_V1 từ gateway hoặc luồng nhị phân UART_RESEARCH. Báo CRC/schema lỗi, sequence thiếu, reset/reorder, saturation, Fs từ timestamp TIM3, jitter, Welch PSD, mean/std/RMS và đáp ứng Butterworth nhân quả. PSD dùng đoạn IMU liên tục dài nhất, nội suy về lưới theo median Fs trong đoạn. Khoảng trống sequence và jitter lớn cắt đoạn. Header `META` cung cấp trạng thái động cơ/RPM khi có. Thời gian arrival ở `BATCH` chỉ là metadata gateway.

`--cutoff 10` chạy đối chiếu gyro/accel ở cutoff khác. `--notch-hz 24.5 --notch-q 8` báo thêm std khi đặt fixed notch trước LPF để A/B offline. Giá trị notch từ log 100 Hz cần được đánh giá lại với capture đủ băng thông và dữ liệu chuyển động.

| Lệnh con của `fit_calibration.py` | Đầu vào |
|---|---|
| `accel faces` | Sáu CSV `faces/px.csv`, `nx.csv`, `py.csv`, `ny.csv`, `pz.csv`, `nz.csv`, mỗi file có header `ax,ay,az` theo g. |
| `gyro rest.csv` | CSV `ax,ay,az,gx,gy,gz` theo g và deg/s ở trạng thái đứng yên. |
| `mag rotation.csv --reference-ut 48.0` | CSV `mx,my,mz` theo µT và một reference norm đo được. 48,0 trong ví dụ là giá trị minh họa. |
| `vss --distance-m 100 --pulses 9800` | Quãng đường đối chiếu và số xung hợp lệ trong cùng lượt đo. |

Ví dụ `python -B Tools/SignalAnalysis/fit_calibration.py --header candidate.h accel faces` xuất bản đề xuất để review. Công cụ in report JSON và không cập nhật firmware trực tiếp. [Xử lý cảm biến và hiệu chuẩn](../../Docs/SENSOR_PROCESSING.md)
