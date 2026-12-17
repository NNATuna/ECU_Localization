# Kiểm thử

Chạy từ thư mục gốc project bằng PowerShell.

```powershell
.\Tests\Host\run.ps1
.\Tests\Host\run.ps1 -Python python
```

Lệnh đầu cần GCC. Lệnh thứ hai chạy thêm đối chiếu SciPy và test công cụ phân tích khi Python đã có [NumPy và SciPy](../Tools/SignalAnalysis/requirements.txt).

## Kết quả gần nhất

| Phạm vi | Kết quả |
|---|---|
| Host C | 88 checks legacy đạt, các suite bổ sung đạt cho filter, calibration, pipeline, CAN v2 và CRC |
| Python | 8 cặp Fs/Fc khớp tham chiếu SciPy. Replay 9 log ở khoảng 100 Hz, sai số tuyệt đối lớn nhất 1,75 × 10⁻⁶ |
| STM32CubeIDE | Build đã thử đạt 0 lỗi, 0 cảnh báo, gồm mặc định và NORMAL ở Debug/Release, các biến thể FALLBACK, RESEARCH, polling, diagnostics và `UART_PC` ở Release |
| Board | Chưa xác minh trong lần kiểm thử gần nhất vì không phát hiện ST-Link |

NORMAL Release với CAN v2 và UART ASCII mở rộng dùng khoảng **45,8 kB Flash**, còn **3.016 byte SRAM** sau phần dự trữ linker. Đây là số từ ELF/map. Heap, stack high-water và tải CPU lúc chạy vẫn cần đo.

## Kiểm tra trên board

Dùng [phiếu kiểm tra phần cứng](../Tests/Hardware/CHECKLIST.md) để ghi ID cảm biến, timing I²C, jitter/mất mẫu, DMA GNSS, VSS, tải UART, deadline CAN và tương thích ESP32-S3. Profile 500 Hz và CAN v2 cần kiểm chứng bên nhận và bus thực trước khi sử dụng.
