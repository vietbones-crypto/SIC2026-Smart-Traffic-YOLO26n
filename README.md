# SIC 2026 - Smart Traffic Light Control System (YOLO26n + Raspberry Pi 4 + STM32)

Hệ thống điều khiển đèn giao thông thông minh ứng dụng Thị giác máy tính (**YOLO26n**) kết hợp cầu nối **Raspberry Pi 4** và vi điều khiển **STM32F103C8T6**. Hệ thống tự động nhận diện mật độ phương tiện (`car`) để điều chỉnh thời gian đèn xanh linh hoạt (10s–30s) và ưu tiên mở làn tức thời cho xe cứu thương (`ambulance`).

## 1. Cấu trúc thư mục

```text
SIC2026-Smart-Traffic-YOLO26n/
├── ai_training/          # Script huấn luyện YOLO26n và toàn bộ biểu đồ đánh giá (mAP, F1, Confusion Matrix)
├── dataset/              # File data.yaml, link Roboflow và bộ dữ liệu traffic-yolo v4 (759 ảnh)
├── edge_ai/              # Code chạy thực tế: pi_bridge.py (Pi 4), script suy luận PC và requirements.txt
├── models/               # Trọng số đã huấn luyện (best.pt) và mô hình tối ưu biên (best_ncnn_model/)
├── stm32_firmware/       # Mã nguồn Keil uVision5 / STM32CubeMX (Core/, MDK-ARM/, *.ioc)
└── README.md             # Tài liệu hướng dẫn dự án
```

## 2. Sơ đồ kết nối UART (Raspberry Pi 4 <-> STM32F103C8T6, 9600 baud)

| Raspberry Pi 4 (40-Pin Header) | STM32F103C8T6 (USART1) | Chức năng |
| :--- | :--- | :--- |
| **GND** (Pin 6) | **GND** | Chung mass (không nối chung nguồn 5V) |
| **UART0 TX** — GPIO 14 (Pin 8) | **PA10** (RX) | Truyền lệnh từ Pi 4 xuống STM32 |
| **UART0 RX** — GPIO 15 (Pin 10) | **PA9** (TX) | Gửi phản hồi trạng thái từ STM32 về Pi 4 |

## 3. Kết quả huấn luyện mô hình YOLO26n

![Training Results](ai_training/results.png)

![Normalized Confusion Matrix](ai_training/confusion_matrix_normalized.png)

## 4. Hướng dẫn chạy hệ thống

1. **Nạp Firmware STM32:** Mở project trong `stm32_firmware/MDK-ARM/` bằng **Keil µVision5**, biên dịch và nạp xuống STM32F103C8T6 qua ST-Link V2.
2. **Chạy cầu nối trên Raspberry Pi 4:**
   ```bash
   python3 edge_ai/pi_bridge.py
   ```
   Kiểm tra IP hiện tại bằng `hostname -I` và xác nhận luồng camera tại `http://<IP_PI>:8000/video`.
3. **Chạy suy luận AI trên PC:**
   ```bash
   pip install -r edge_ai/requirements.txt
   ```
   Cập nhật `PI_IP` trong script suy luận ở thư mục `edge_ai/` khớp với IP của Pi 4 rồi chạy để bắt đầu điều khiển đèn giao thông thời gian thực.
