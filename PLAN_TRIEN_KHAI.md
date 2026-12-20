# Đánh Giá Hiện Trạng & Kế Hoạch Triển Khai Toàn Hệ Thống Robot Chó Dẫn Đường

> **Cập nhật bổ sung:** Tích hợp đầy đủ thiết kế **Tay cầm thông minh 3 nhóm điều khiển** (Trigger SOS 3s, Thumbstick Joystick + Click, Cụm 4 nút Kim cương A/B/C/D), hệ thống đo pin 2 đầu, chế độ **Đứng yên bảo vệ (PIR Guard)** và luồng xử lý **Xiaozhi AI + OCR/Đọc tiền**.

---

## 1. Đánh giá hiện trạng code (`robot_dog_lu9685`)

### Đã hoàn thành (~30% toàn dự án)
| Hạng mục | File hiện có | Mức độ hoàn thiện |
|---|---|---|
| Driver servo 12 kênh (I2C/UART) | `include/LU9685Driver.h`, `src/LU9685Driver.cpp` | Xong — I2C (`GPIO 25/26`) + UART fallback (`16/17`), điều khiển 12 servo `CH0..CH11`. |
| Động học & Dáng đi (IK + Gait) | `include/Quadruped.h`, `src/Quadruped.cpp` | Xong — đi thẳng, lùi, quay trái/phải, đi ngang (`strafe`), bò 3 chân (`crawl`), tư thế `stand/sit/lie/wave`, lưu Flash (NVS). |
| Tự cân bằng IMU MPU6050 | `include/MPU6050IMU.h`, `src/MPU6050IMU.cpp`, `Quadruped.cpp` | Xong — `Wire1` (`GPIO 21/22`), bù Roll/Pitch tự động + chống dao động + ngắt an toàn khi mất IMU. |
| Né vật cản phía trước | `include/DualUltrasonic.h`, `src/DualUltrasonic.cpp`, `include/AutoAvoid.h`, `src/AutoAvoid.cpp` | Mới có **2/4 siêu âm** (Trái `32/35`, Phải `33/34`), tự lùi + xoay ~90° theo Gyro-Z. |
| Web UI điều khiển cục bộ | `include/WebController.h`, `src/WebController.cpp` | Xong cơ bản — WiFi AP `RobotDog-ESP32` (`192.168.4.1`). |
| Sơ đồ nối chân & Thị giác (mới tạo) | `So_Do_Noi_Chan_Full.html`, `esp32_cam_vision/`, `vision_server/` | Đã tạo HTML nối chân + firmware `esp32_cam_vision` (build `pio run` OK) + Python server `vision_server.py`. |

---

## 2. Kiến trúc phần cứng 3 nút xử lý (Chốt vị trí Mic & Ngoại vi)

Với thiết kế **Tay cầm thông minh** mới (có Nút A ấn giữ nói + loa dẹt phát câu trả lời + Nút D đọc % pin), **Mic INMP441 và Loa dẹt (MAX98357A)** được đặt trên **ESP32 Tay cầm** để người khiếm thị thao tác tự nhiên nhất:

1. **ESP32 #1 — Robot Chó (trên thân chó):**
   - **Vận động & Cân bằng:** LU9685 (`25/26`), MPU6050 (`21/22`).
   - **4 Siêu âm + Chống rơi + PIR:** 4× HC-SR04 (trước trái/phải + hông/sau), 1× PIR góc khuất sau, 2× IR chân + 1× chữ U chống rơi *(nên ghép qua IC mở rộng `PCF8574` I2C `0x20` để không thiếu chân)*.
   - **Định vị & Loa cảnh báo trên chó:** GPS NEO-6M V2 + DFPlayer Mini (loa 3W) + cầu chia áp **đo % pin Robot** (ADC1) + giao tiếp UART2 (`16/17`) với ESP32-CAM.
2. **ESP32-CAM (OV3660) — Mắt thần AI (trên đầu chó):**
   - Chạy `esp32_cam_vision/`: stream MJPEG (`:81/stream`), chụp ảnh theo yêu cầu (`/capture` cho Nút A / Nút C), đẩy frame lên `vision_server.py` (Xiaozhi AI / YOLO), gửi `$VIS,...` về ESP32 #1 qua UART (`IO14→16`, `IO13←17`).
3. **ESP32 #2 — Tay cầm thông minh (Smart Handle):**
   - **Nhóm 1 (Ngón trỏ):** Nút **Trigger SOS** (đỏ lớn, giữ **3 giây**).
   - **Nhóm 2 (Ngón cái trái):** **Thumbstick Joystick** (`VRX`, `VRY` qua ADC1 + nút nhấn trục `SW`).
   - **Nhóm 3 (Ngón cái — Cụm 4 nút Kim cương):**
     - **Nút A (Xanh dương - Lên):** Đàm thoại Xiaozhi AI (ấn giữ nói qua **INMP441** $\rightarrow$ phát đáp án qua **Loa dẹt**).
     - **Nút B (Đỏ - Phải):** Chuyển chế độ `Dắt đường tự động` $\leftrightarrow$ `Đứng yên bảo vệ (PIR Guard)`.
     - **Nút C (Xanh lá - Xuống):** Kích hoạt chụp ảnh OCR / Đọc mệnh giá tiền Việt Nam (qua Camera Robot hoặc App).
     - **Nút D (Vàng - Trái):** Đọc ngay % pin Robot + % pin Tay cầm + trạng thái ESP-NOW ra loa tay cầm (lưu sẵn file audio offline trong LittleFS/SPIFFS để phản hồi tức thì không cần mạng).
   - **Phản hồi & Giám sát:** 2× Relay mô-tơ rung dẹt (Trái/Phải), 2× Active Buzzer, LCD 1602 I2C (`21/22`), mạch chia áp **đo % pin Tay cầm** (ADC1 `GPIO 36`), **Mic INMP441** (`18/19/23`), **Amp MAX98357A + Loa dẹt** (`25/26/27`).

---

## 3. Bảng những phần còn THIẾU cần triển khai thêm

| Nhóm | Phần còn thiếu | Chi tiết kỹ thuật cần làm |
|---|---|---|
| **Robot Chó (ESP32 #1)** | 2 Siêu âm + PIR + Chống rơi (2 IR + chữ U) | Nâng cấp `DualUltrasonic` $\rightarrow$ `QuadUltrasonic`, thêm `DropSafety` khóa chân `< 20ms`, thêm chế độ `GUARD_STAY` dùng PIR canh phía sau. |
| **Robot Chó (ESP32 #1)** | GPS NEO-6M + DFPlayer 3W + Đo Pin + VisionBridge | Parse NMEA GPS, phát âm thanh chỉ dẫn cố định theo trạng thái, đọc ADC % pin, đọc `$VIS` từ `Serial2` (`16/17`), logic **đi xa người thì dừng + cảnh báo**. |
| **Tay cầm (ESP32 #2)** | Toàn bộ firmware `smart_handle/` | Đọc Joystick (`VRX/VRY/SW`), logic nhấn giữ **Trigger SOS 3s**, cụm 4 nút **A/B/C/D**, điều khiển 2 Relay rung + 2 Buzzer, LCD 1602, đo % pin tay cầm, audio offline (Nút D) + Mic INMP441/Loa Xiaozhi (Nút A). |
| **Đồng bộ & Failsafe** | Giao thức ESP-NOW + Watchdog 1 giây | Struct gói tin `Robot <-> Handle` chu kỳ 50ms (`< 0.2s`), mất kết nối `> 1000ms` $\rightarrow$ Robot khóa khớp + loa báo, Tay cầm rung dồn dập + hú còi, App đẩy cảnh báo SOS. |
| **Server AI (`vision_server`)** | Endpoint Voice + OCR + Xiaozhi Bridge | Bổ sung endpoint nhận audio WAV/PCM từ Nút A + lấy ảnh mới nhất từ ESP32-CAM gửi Xiaozhi AI trả về file âm thanh cho loa tay cầm; thêm endpoint `/api/vision/ocr` cho Nút C (OCR đơn thuốc + tiền VND). |
| **Mobile App (Flutter)** | Toàn bộ App 2 đối tượng + Tab Debug | Giao diện Người thân (Google Maps GPS + MJPEG + chuông SOS), Người khiếm thị (TalkBack/VoiceOver, cử chỉ, giọng nói, TFLite tiền/OCR), Tab Debug Ban giám khảo (đồ thị siêu âm, IMU, sóng). |

---

## 4. Kế hoạch triển khai chi tiết (6 Giai đoạn)

### Giai đoạn 1: Kết nối Thị giác ESP32-CAM $\leftrightarrow$ Robot chính & Nâng cấp Server AI
1. Trên `robot_dog_lu9685` (`ESP32 #1`): Thêm lớp `VisionBridge` đọc `Serial2` (`GPIO 16/17`) nhận `$VIS,<hazard>,<dir>,<action>,<label>` và kết hợp với `AutoAvoid` (ưu tiên dừng/né khi camera báo xe máy/dải phân cách/bậc thềm).
2. Trên `vision_server/vision_server.py`: Bổ sung API:
   - `POST /api/ai/ask`: Nhận câu hỏi audio (từ Mic INMP441 Nút A) + tự kéo frame `/capture` từ ESP32-CAM $\rightarrow$ Xiaozhi AI / VLM $\rightarrow$ trả về TTS WAV/MP3 phát ra loa tay cầm.
   - `POST /api/ai/ocr`: Nhận lệnh từ Nút C $\rightarrow$ chụp ảnh rõ nét đọc nhãn thuốc (OCR tiếng Việt) hoặc mệnh giá tiền Polymer VND $\rightarrow$ trả câu đọc TTS.

### Giai đoạn 2: Hoàn thiện Cảm biến An toàn & Ngoại vi trên Robot Chó
1. Bổ sung **IC mở rộng I2C PCF8574 (`0x20` trên Wire `25/26`)** hoặc phân chân GPIO cho: 2 siêu âm hông/sau, 1 cảm biến PIR sau, 2 IR chống rơi chân trước, 1 cảm biến chữ U.
2. Viết module `DropSafety` (nếu IR/chữ U mất sàn $\rightarrow$ lập tức gọi `dog.setMode(RobotMode::POSE)` + khóa đứng + phát DFPlayer cảnh báo hố/bậc thềm).
3. Tích hợp **GPS NEO-6M V2** + **DFPlayer Mini 3W** + **cầu chia áp đo % Pin Robot** + chế độ **GUARD_STAY** (khi người dùng bấm **Nút B** trên tay cầm: robot đứng/ngồi yên canh góc khuất bằng PIR, phát hiện chuyển động sau lưng lập tức gửi cảnh báo rung/loa sang tay cầm).
4. Viết logic **Follow-Distance Guard**: Nếu cảm biến sau / RSSI / khoảng cách người dùng vượt ngưỡng $\rightarrow$ Robot dừng lại và phát loa nhắc người dùng.

### Giai đoạn 3: Firmware Tay cầm Thông minh (`smart_handle/`) + ESP-NOW + Failsafe
1. Tạo subproject PlatformIO `smart_handle/` (`esp32dev`), cập nhật lại [So_Do_Noi_Chan_Full.html](file:///c:/Users/Public/Documents/Altium/08052026/robot_dog_lu9685/So_Do_Noi_Chan_Full.html) theo sơ đồ chân Tay cầm mới.
2. **Giao thức ESP-NOW hai chiều (`50ms/lần`):**
   - *Handle $\rightarrow$ Robot:* `joyX`, `joyY`, `joyClick`, `speedScale`, `modeCmd` (Auto/Guard), `sosActive`, `camSnapCmd`, `seq`.
   - *Robot $\rightarrow$ Handle:* `uss[4]`, `pirAlert`, `dropAlert`, `imuRoll`, `imuPitch`, `gpsLat`, `gpsLon`, `robotBatPct`, `robotMode`, `visHazard`, `seq`.
3. **Xử lý 3 nhóm nút bấm chuẩn công thái học:**
   - **Trigger SOS (Nhóm 1):** Đếm thời gian giữ liên tục $\ge 3000\text{ms}$ $\rightarrow$ kích hoạt còi hú + gửi gói `SOS` qua ESP-NOW & WiFi/BLE tới App người thân.
   - **Thumbstick (Nhóm 2):** Deadzone $\pm 8\%$, map trục Y thành tốc độ `cycleMs` / tiến lùi, trục X rẽ nhẹ; `SW` click để xác nhận lệnh.
   - **Cụm 4 nút Kim cương (Nhóm 3):**
     - **Nút A (Nhấn giữ):** Ghi âm INMP441 $\rightarrow$ gửi `POST /api/ai/ask` $\rightarrow$ phát audio trả lời qua MAX98357A.
     - **Nút B (Nhấn nhả):** Đảo `GUIDE_AUTO` $\leftrightarrow$ `GUARD_STAY` + xác nhận bằng giọng nói/beep.
     - **Nút C (Nhấn nhả):** Gửi yêu cầu OCR/Đọc tiền $\rightarrow$ phát kết quả đọc tiếng Việt ra loa tay cầm & App.
     - **Nút D (Nhấn nhả):** Đọc file âm thanh ghép sẵn trong LittleFS (ví dụ: *"Pin robot tám mươi phần trăm, pin tay cầm bảy mươi lăm phần trăm, sóng ổn định"*).
4. **Failsafe > 1 giây:** Cả 2 đầu chạy bộ đếm `millis() - lastPacketMs > 1000` $\rightarrow$ Robot khóa chân dừng + phát loa; Tay cầm rung dồn dập 2 relay + hú 2 buzzer liên tục + LCD chớp `LOST LINK!`.

### Giai đoạn 4: Huấn luyện Model AI Thị giác Việt Nam & Tiền mặt
1. Thu thập dataset góc thấp (tầm cao 35–45cm của Nova SM3): xe máy vỉa hè, dải phân cách, biển xe buýt, bậc thềm, tờ tiền 10k–500k VND.
2. Fine-tune YOLOv8n/YOLO11n xuất:
   - `vietnam_guide.pt` cho `vision_server.py`.
   - `.tflite` cho Mobile App (nhận diện tiền mặt offline trên điện thoại khi bấm từ App hoặc Nút C).

### Giai đoạn 5: Ứng dụng Điện thoại (Flutter) & Tích hợp Chấm thi
1. Xây dựng App Flutter gồm 3 khu vực:
   - **Người khiếm thị (Accessibility):** Nút bấm lớn toàn màn hình, tương phản vàng/đen, hỗ trợ TalkBack/VoiceOver, điều khiển vuốt + Speech-to-Text tiếng Việt đặt lộ trình, TFLite tiền mặt + Google ML Kit OCR.
   - **Người thân:** Google Maps theo dõi GPS real-time, nhúng MJPEG stream `http://<cam-ip>:81/stream`, chuông hú + thông báo đẩy SOS kèm tọa độ.
   - **Tab Debug Ban giám khảo:** Đồ thị real-time 4 siêu âm, Roll/Pitch MPU6050, trạng thái PIR/IR/Chữ U, độ trễ ESP-NOW (ms), pin 2 thiết bị.
2. **Diễn tập End-to-End:** Thử nghiệm đầy đủ 7 kịch bản (Leo vỉa hè IMU $\rightarrow$ Né vật cản $\rightarrow$ Khóa mép thềm $\rightarrow$ Đứng bảo vệ PIR Nút B $\rightarrow$ Hỏi Xiaozhi Nút A $\rightarrow$ Quét tiền Nút C $\rightarrow$ Check pin Nút D $\rightarrow$ Giữ SOS 3s & Rút nguồn thử Failsafe 1s).
