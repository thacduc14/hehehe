# Robot AI-IoT Hỗ Trợ Chăm Sóc Sức Khỏe Tại Nhà

**Đồ án tốt nghiệp đại học** – Trường Đại học Thủy Lợi (2026)  
* **Đề tài:** Nghiên cứu hệ thống chăm sóc sức khỏe AI-IoT ứng dụng trí tuệ nhân tạo
* **Sinh viên thực hiện:** Nguyễn Thạc Đức – Ngành Kỹ thuật Robot và Điều khiển thông minh
* **Giảng viên hướng dẫn:** TS. Ngô Quang Vĩ

> **Lưu ý y tế:** Sản phẩm là nguyên mẫu (prototype) hỗ trợ theo dõi và sàng lọc sớm tại gia đình, mang tính tham khảo ban đầu, không thay thế thiết bị chẩn đoán và điều trị y khoa chuyên sâu.

---

## 1. Tính năng chính

* **Đo sinh hiệu & môi trường:** Thu thập thân nhiệt không tiếp xúc (`MLX90614 DCI`), nhịp tim và SpO₂ (`MAX30102`), nhiệt độ – độ ẩm – áp suất phòng (`AHT20 + BMP280`) và chất lượng không khí (`MP135`).
* **Nhận diện cảm xúc tại biên:** Bo phụ `ESP32-S3 CAM` (`OV5640`) chạy mô hình nhẹ **TFLite Micro** phân loại 7 biểu cảm khuôn mặt (~2 Hz) và gửi kết quả qua `UART`.
* **Trợ lý giọng nói AI tiếng Việt:** Kế thừa nền tảng mã nguồn mở `xiaozhi-esp32` kết hợp giao thức **MCP**, sử dụng mô hình ngôn ngữ **Qwen 3.6 (Nhanh)** trên `xiaozhi.me` để trò chuyện tự nhiên và truy xuất trực tiếp chỉ số cảm biến.
* **Sàng lọc NEWS2/FAST & cảnh báo khẩn cấp độc lập Wi-Fi:** Chấm điểm nguy cơ cục bộ ngay trên `ESP32-S3` chính; tự động gửi tin nhắn SMS đính kèm chỉ số đo và gọi thoại **VoLTE 4G** tới người thân qua module `MKE-M21 (SIM7680C)` ngay cả khi mất Internet.
* **Web Dashboard theo dõi từ xa:** Đồng bộ dữ liệu thời gian thực lên **Firebase Realtime Database** qua HTTPS REST API, hiển thị chỉ số tức thời và lưu lịch sử 5 lần đo gần nhất.

---

## 2. Kiến trúc phần cứng & Sơ đồ kết nối GPIO

Hệ thống sử dụng hai vi điều khiển `ESP32-S3 N16R8` tách biệt tác vụ điều khiển – AI thoại và tác vụ thị giác, cấp nguồn từ khối pin `18650` (2S2P) qua các nhánh hạ áp độc lập `XL4005` (5V), `LM2596` (3,3V) và nhánh nguồn riêng kèm tụ bù dòng cho module SIM 4G.

| Linh kiện / Phân hệ | Chuẩn giao tiếp | Chân GPIO (ESP32-S3 chính) | Chức năng |
| :--- | :--- | :--- | :--- |
| **MAX30102** | I2C Bus 0 | `GPIO 1` (SDA), `GPIO 2` (SCL) | Đo nhịp tim & nồng độ oxy máu (SpO₂) |
| **MLX90614 DCI, AHT20 + BMP280** | I2C Bus 1 | `GPIO 10` (SDA), `GPIO 11` (SCL) | Đo thân nhiệt hồng ngoại & thông số phòng |
| **ESP32-S3 CAM (OV5640)** | UART_NUM_1 (115200 bps) | `GPIO 17` (TX1), `GPIO 18` (RX1) | Nhận chuỗi trạng thái biểu cảm khuôn mặt |
| **MKE-M21 (SIM7680C 4G)** | UART_NUM_2 (9600 bps) | `GPIO 9` (TX2), `GPIO 13` (RX2) | Điều khiển tập lệnh AT gửi SMS & gọi VoLTE |
| **Micro MEMS I2S (ICS43434)** | I2S Input | `GPIO 4` (WS), `GPIO 5` (SCK), `GPIO 6` (SD) | Thu âm giọng nói người dùng |
| **MAX98357A + Loa 3W 8Ω** | I2S Output | `GPIO 15` (BCLK), `GPIO 16` (LRC), `GPIO 7` (DIN) | Phát giọng nói phản hồi AI |
| **Màn hình TFT 1.54" ST7789** | SPI | `47` (MOSI), `21` (SCLK), `41` (CS), `40` (DC), `45` (RST), `42` (BL) | Hiển thị biểu cảm và trạng thái hệ thống |
| **Cầu phân áp pin (100kΩ/10kΩ)** | ADC | `GPIO 8` | Giám sát điện áp khối pin |
| **Cảm biến khí MP135** | ADC | `GPIO 12` | Đo chất lượng không khí phòng |

---

## 3. Cấu trúc thư mục

```text
.
├── xiaozhi-esp32-main/          # Firmware ESP32-S3 chính (ESP-IDF, MCP, cảm biến, NEWS2, SIM 4G), Mã nguồn bổ trợ / kiểm thử vi điều khiển ESP32-S3
├── face_classification-master/  # Mã nguồn và mô hình nhận diện biểu cảm khuôn mặt
├── health/                      # Mã nguồn Web Dashboard theo dõi sức khỏe (HTML/CSS/JS + Firebase)          
└── README.md                    # Tài liệu mô tả dự án
