# Robot Chó 4 Chân Dẫn Đường — ESP32 + LU9685 + ESP32-CAM + Tay Điều Khiển

Dự án robot chó 4 chân 12 bậc tự do (mô hình SpotMicro / Nova SM3) điều khiển qua bộ điều khiển PWM 12 kênh **LU9685**, kết hợp **ESP32-CAM (OV3660)** xử lý ảnh & nhận diện mệnh giá tiền VNĐ trực tiếp trên chip, **tay điều khiển không dây ESP-NOW** (Joystick + 5 nút gồm nút SOS + Micro INMP441), cảm biến **MPU6050**, **2 cảm biến siêu âm HC-SR04**, **GPS NEO-6M**, **loa DFPlayer Mini 3W** và **Radar hiện diện 24 GHz**.

---

## 1. Cấu trúc thư mục dự án

```text
robot_dog_lu9685/
├── include/                          # Header cấu hình & driver cho ESP32 Chính
│   ├── RobotConfig.h                 # Định nghĩa toàn bộ GPIO, kênh servo & Wi-Fi STA
│   ├── Quadruped.h                   # Động học ngược 3D (IK) & nội suy dáng đi
│   ├── LU9685Driver.h                # Giao tiếp I2C/UART mạch lái 12 servo LU9685
│   ├── MPU6050IMU.h                  # Đọc góc Roll/Pitch ổn định thân robot
│   ├── DualUltrasonic.h              # Đọc 2 cảm biến siêu âm HC-SR04 bằng ngắt
│   ├── AutoAvoid.h                   # Tự động tránh vật cản
│   ├── SafetySystem.h                # DFPlayer, chống rơi PCF8574, Radar 24GHz, VBAT
│   ├── GpsModule.h                   # Giải mã NMEA từ GPS NEO-6M
│   ├── VisionBridge.h                # Nhận chuỗi $VIS từ ESP32-CAM qua UART1
│   ├── EspNowLink.h / EspNowProtocol.h
│   └── WebController.h               # Web Dashboard điều khiển & hiệu chuẩn
├── src/                              # Mã nguồn ESP32 Chính
├── esp32_cam_vision/                 # Project PlatformIO riêng cho ESP32-CAM (OV3660)
│   ├── include/VisionConfig.h
│   ├── lib/gay_nguoi_mu_vnd_inferencing/  # Mô hình nhận diện tiền chạy on-chip
│   └── src/main.cpp
├── smart_handle/                     # Project PlatformIO riêng cho ESP32 Tay điều khiển
│   ├── include/HandleConfig.h
│   ├── include/EspNowProtocol.h
│   └── src/main.cpp
├── sd_audio_mp3/                     # Bộ file MP3 cảnh báo (0001.mp3 .. 0010.mp3)
├── Cau_Hinh_Chan_Tay_Cam_ESP32.docx  # Bảng chân chi tiết mạch tay cầm
├── So_Do_Noi_Chan_Full.html          # Sơ đồ nối dây trực quan toàn hệ thống
└── Thuat_Toan_Can_Bang_Robot_Cho.docx
```

---

## 2. Kiến trúc hệ thống & Phần cứng sử dụng

Hệ thống chia làm **3 node ESP32** phối hợp song song:

1. **ESP32 Chính (trên thân robot)**
   - Điều khiển 12 servo MG996R/DS3218 qua mạch **LU9685-20CU** (I2C tốc độ cao).
   - Tự giữ thăng bằng thân theo **MPU6050**, tính động học ngược 3D (chống ngã, gập/duỗi 4 chân).
   - Đọc **2 siêu âm HC-SR04**, **GPS NEO-6M**, **Radar 24 GHz**, cảm biến rơi **PCF8574** (tùy chọn), đo áp pin **VBAT** và phát giọng nói qua **DFPlayer Mini + loa 3W**.
   - Phát Wi-Fi nội bộ `RobotDog-ESP32` đồng thời kết nối router (mặc định cấu hình trong `RobotConfig.h`) để chạy **Web Dashboard** và liên kết **ESP-NOW** với tay điều khiển.

2. **ESP32-CAM (OV3660 — 8225NV2.0)**
   - Stream video MJPEG cổng `:81/stream` và giao diện web tại `http://dogrobot.local/`.
   - Chạy nhận diện mệnh giá tiền VNĐ kết hợp mô hình FOMO + bộ lọc màu HSV trực tiếp trên PSRAM, gửi cảnh báo vật cản `$VIS` về ESP32 Chính qua **UART1**.

3. **ESP32 Tay điều khiển (Smart Handle)**
   - Đọc **1 Joystick Analog** (`VRx/VRy/SW`), **5 nút bấm** (4 nút chức năng `A/B/C/D` + 1 nút **SOS** riêng) và **Micro INMP441**.
   - Truyền gói điều khiển ESP-NOW chu kỳ `50 ms` sang Robot và tự kích hoạt **Failsafe khóa chân** nếu mất sóng quá `1 giây`.

---

## 3. Sơ đồ nối dây chi tiết

### 3.1. ESP32 Chính (`include/RobotConfig.h`)

| Thiết bị / Module | Chân trên Module | Nối vào ESP32 Chính | Ghi chú quan trọng |
|---|---|---|---|
| **LU9685-20CU (12 Servo)** | `SDA` / `SCL` | `GPIO 25` / `GPIO 26` | Cấp nguồn `5–6V` dòng cao từ Buck riêng cho khối servo, nối chung `GND` |
| **MPU6050 (IMU)** | `SDA` / `SCL` | `GPIO 21` / `GPIO 22` | Nguồn `3V3` (`Wire1`, địa chỉ `0x68`) |
| **Siêu âm Trái (HC-SR04)** | `TRIG` / `ECHO` | `GPIO 32` / `GPIO 35` | `VCC = 5V`, chân `ECHO` đi qua cầu chia áp `1kΩ + 2kΩ` về `3.3V` |
| **Siêu âm Phải (HC-SR04)** | `TRIG` / `ECHO` | `GPIO 33` / `GPIO 34` | `VCC = 5V`, chân `ECHO` đi qua cầu chia áp `1kΩ + 2kΩ` về `3.3V` |
| **GPS NEO-6M V2 (UART2)** | `TX` / `RX` | `GPIO 16` (`RX2`) / `GPIO 17` (`TX2`) | Nối chéo: `GPS TX -> 16`, `GPS RX -> 17`, nguồn `3V3` hoặc `5V` theo mạch |
| **ESP32-CAM (UART1)** | `IO14 (TX)` / `IO13 (RX)` | `GPIO 27` (`RX1`) / `GPIO 14` (`TX1`) | Nối chéo giữa 2 ESP32 và nối chung `GND` |
| **DFPlayer Mini + Loa 3W** | `RX` / `TX` / `SPK+-` | `GPIO 15` (`-> 1kΩ -> RX`) / `GPIO 4` (`<- TX`) | Nguồn `5V` ổn định, `SPK+ / SPK-` đấu thẳng ra loa 3W |
| **Radar 24 GHz (tùy chọn)** | `VIN` / `GND` / `OUT` | `5V` / `GND` / `GPIO 23` | Quay mặt ăng-ten vàng ra phía trước, hơi ngước lên `10–15°` |
| **Đo pin Robot (VBAT)** | Cầu chia `100kΩ / 33kΩ` | `GPIO 36` (`VP`) | Chỉ đưa vào chân ADC tối đa `<= 3.3V` |

**Thứ tự 12 kênh servo trên LU9685:**
- Chân Trước Trái (`FL`): `CH0` (Vai), `CH1` (Ngang vai), `CH2` (Đầu gối)
- Chân Trước Phải (`FR`): `CH3` (Vai), `CH4` (Ngang vai), `CH5` (Đầu gối)
- Chân Sau Trái (`RL`): `CH6` (Vai), `CH7` (Ngang vai), `CH8` (Đầu gối)
- Chân Sau Phải (`RR`): `CH9` (Vai), `CH10` (Ngang vai), `CH11` (Đầu gối)

---

### 3.2. ESP32-CAM OV3660 (`esp32_cam_vision/include/VisionConfig.h`)

Sử dụng chuẩn chân mặc định của bo AI-Thinker ESP32-CAM. Chỉ cần đấu thêm 3 dây giao tiếp sang ESP32 Chính và nguồn `5V`:
- `5V` / `GND` ➔ Nguồn `5V` ổn định (tối thiểu `1.5–2A` để không sụt áp khi bật Wi-Fi)
- `GPIO 14` (TX1 của CAM) ➔ `GPIO 27` (RX1 của ESP32 Chính)
- `GPIO 13` (RX1 của CAM) ➔ `GPIO 14` (TX1 của ESP32 Chính)

> **Lưu ý:** Không cắm thẻ nhớ MicroSD vào khe SD của ESP32-CAM vì khe SD dùng chung chân `GPIO 13 / 14`.

---

### 3.3. ESP32 Tay điều khiển (`smart_handle/include/HandleConfig.h`)

Toàn bộ nút bấm sử dụng `INPUT_PULLUP` nội bộ: đấu 1 chân nút vào `GPIO`, chân còn lại đấu về `GND`.

| Thành phần | Chân trên linh kiện | Nối vào ESP32 Tay cầm | Chức năng |
|---|---|---|---|
| **Joystick Analog** | `VCC` / `GND` | `3V3` / `GND` | Bắt buộc dùng `3V3` (không dùng `5V` để không lệch ADC) |
| **Joystick Analog** | `VRx` / `VRy` / `SW` | `GPIO 34` / `GPIO 35` / `GPIO 32` | Tiến, lùi, quay trái/phải & nhấn trục bật/tắt tự tránh vật cản |
| **Nút A (Lên)** | 2 chân nút | `GPIO 13` ↔ `GND` | Ấn giữ kích hoạt cờ thu âm / trợ lý giọng nói |
| **Nút B (Phải)** | 2 chân nút | `GPIO 14` ↔ `GND` | Đổi chế độ `GUIDE_AUTO` ↔ `GUARD_STAY` (kiêm tắt báo động SOS) |
| **Nút C (Xuống)** | 2 chân nút | `GPIO 16` ↔ `GND` | Gửi lệnh chụp & nhận diện tiền (`MONEY:SCAN`) xuống ESP32-CAM |
| **Nút D (Trái)** | 2 chân nút | `GPIO 17` ↔ `GND` | Kiểm tra dung lượng pin & trạng thái kết nối ESP-NOW |
| **Nút SOS (Riêng)** | 2 chân nút | `GPIO 33` ↔ `GND` | Nhấn để bật/tắt khẩn cấp `HFLAG_SOS` (khóa khớp Robot đứng yên & phát loa cảnh báo) |
| **Micro INMP441** | `SCK` / `WS` / `SD` | `GPIO 18` / `GPIO 19` / `GPIO 23` | `VDD = 3V3`, `L/R = GND`, `GND = GND` |

*(Tránh sử dụng chân `GPIO 12` làm nút bấm vì kéo mức cao khi cấp nguồn sẽ làm ESP32 không boot được).*

---

## 4. Chuẩn bị môi trường & Thẻ nhớ âm thanh

### 4.1. Cài đặt công cụ nạp code
1. Cài đặt **VS Code** cùng extension **PlatformIO IDE** (hoặc cài **PlatformIO Core CLI**).
2. Cài driver USB-Serial **CH340** cho Windows:
   - Nếu gặp lỗi cổng COM không mở được (Error 31 trên một số mạch nạp ESP32-CAM đời cũ), gỡ bản driver mới và cài lại bản `CH341SER` `v3.5.2019.1`.

### 4.2. Chuẩn bị thẻ nhớ cho loa DFPlayer Mini
1. Format thẻ nhớ MicroSD (khuyên dùng dung lượng `<= 32GB`) theo chuẩn **`FAT32`**.
2. Tạo thư mục **`mp3`** ở thư mục gốc của thẻ nhớ (`D:\mp3\`).
3. Chép lần lượt 10 file từ `sd_audio_mp3/` vào `D:\mp3\` theo đúng thứ tự tên `0001.mp3` đến `0010.mp3`:
   - `0001.mp3`: Cảnh báo vật cản khẩn cấp phía trước
   - `0002.mp3`: Cảnh báo phát hiện hụt chân / mép bậc
   - `0003.mp3`: Cảnh báo phát hiện người ở chế độ đứng gác
   - `0004.mp3`: Âm báo khẩn cấp SOS
   - `0005.mp3`: Cảnh báo mất kết nối tay cầm (Failsafe)

### 4.3. Cấu hình Wi-Fi (tùy chọn)
Mặc định cả 3 mạch đều hỗ trợ **2 chế độ mạng tự động**:
- Nếu bắt được router Wi-Fi khai báo trong `STA_WIFI_SSID` (`include/RobotConfig.h`), `HANDLE_WIFI_SSID` (`smart_handle/include/HandleConfig.h`) và `WIFI_STA_SSID` (`esp32_cam_vision/include/VisionConfig.h`), cả 3 mạch tự động vào chung mạng LAN để xem trên trình duyệt bằng `http://robotdog.local` và `http://dogrobot.local`.
- Nếu mang ra ngoài trời không có Wi-Fi router, ESP32 Chính tự phát điểm truy cập **`RobotDog-ESP32`** (mật khẩu `12345678`, IP `192.168.4.1`), ESP32-CAM tự kết nối vào đó (`192.168.4.2`), và Tay điều khiển tự lùi về kênh ESP-NOW số `1`.

---

## 5. Biên dịch & Nạp firmware cho cả 3 ESP32

Thay `COMx` bằng đúng cổng COM của từng mạch kiểm tra bằng lệnh `pio device list`:

```powershell
# 1. Nạp ESP32 Chính (thư mục gốc)
pio run -t upload --upload-port COM5

# 2. Nạp ESP32 Tay điều khiển
pio run -d smart_handle -t upload --upload-port COM8

# 3. Nạp ESP32-CAM (nhớ giữ nút BOOT / IO0-GND nếu dùng mạch nạp không tự reset)
pio run -d esp32_cam_vision -t upload --upload-port COM3
```

Mẹo: khi ESP32 Chính và ESP32-CAM đã nối UART1 với nhau, có thể đổi Wi-Fi của ESP32-CAM mà không cần tháo cáp USB bằng cách gửi qua Serial Monitor của ESP32 Chính (`115200 baud`):
```text
viscmd WIFI:TEN_WIFI,MAT_KHAU
```

---

## 6. Hiệu chuẩn 12 Servo trước khi cho Robot đi

Không nên cho robot bước ngay ở lần lắp cơ khí đầu tiên nếu chưa cân tâm 12 servo:

1. Cấp nguồn pin/Buck cho khối servo `LU9685`, kết nối vào Web Dashboard qua **`http://robotdog.local`** (hoặc `http://192.168.4.1`).
2. Vào tab **Hiệu chuẩn Servo**:
   - Bấm **`HOME`** để đưa cả 12 trục về `90°`, sau đó lắp sừng servo sao cho đùi và cẳng chân tạo dáng vuông vắn nhất có thể.
   - Chỉnh nút **`±`** (`stand` / `trim` / `Đảo chiều`) cho từng kênh `0..11` đến khi robot đứng cân bằng trên 4 bàn chân.
   - Nhấn **`STAND`**, chỉnh tinh lần cuối rồi bấm **`SAVE CAL`** để lưu vào bộ nhớ Flash (NVS). Các lần bật máy sau, robot sẽ tự đứng dậy ở dáng chuẩn và bật cân bằng IMU ngay khi khởi động.

---

## 7. Hướng dẫn vận hành đầy đủ

### 7.1. Khởi động
1. Bật công tắc nguồn chính trên thân robot (Buck `5–6V` cấp cho servo & cảm biến).
2. Khi khởi động xong, ESP32 Chính tự động kết nối `LU9685`, vào tư thế **`STAND`**, bật **`Balance: ON`** và chờ tay cầm.
3. Bật nguồn Tay điều khiển: cả hai tự bắt cặp ESP-NOW trong ~`50 ms` (mất sóng quá `1 giây` robot tự khóa chân đứng yên).

### 7.2. Điều khiển qua Tay cầm vật lý
- **Gạt Joystick lên / xuống (`VRy`)**: Cho robot tiến / lùi và tự điều chỉnh tốc độ theo độ nghiêng cần gạt.
- **Gạt Joystick trái / phải (`VRx`)**: Xoay tại chỗ sang trái / phải.
- **Nhấn trục Joystick (`SW`)**: Bật / Tắt chế độ **tự động đi & tránh vật cản (`AUTO`)** dựa vào 2 cảm biến siêu âm + Camera.
- **Nút B**: Chuyển đổi giữa **Dẫn đường (`GUIDE_AUTO`)** và **Đứng gác (`GUARD_STAY`)** — cũng dùng để thoát chế độ SOS.
- **Nút C**: Chụp ảnh & đọc mệnh giá tiền VNĐ trực tiếp trên ESP32-CAM.
- **Nút D**: In/kiểm tra trạng thái Pin và sóng ESP-NOW.
- **Nút A**: Ấn giữ khi sử dụng tính năng thu âm từ Micro `INMP441`.
- **Nút SOS**: Nhấn nút SOS để bật/tắt trạng thái khẩn cấp (robot lập tức dừng đi, giữ tư thế khóa chân và phát cảnh báo Track `0004.mp3`).

### 7.3. Điều khiển & giám sát qua Web Dashboard
Truy cập `http://robotdog.local` (khi chung Wi-Fi) hoặc `http://192.168.4.1` (khi nối trực tiếp Wi-Fi `RobotDog-ESP32`):
- **Tab Điều khiển**: Chuyển tư thế (`STAND`, `SIT`, `LIE`, `WAVE`), D-pad di chuyển, bật/tắt `Balance`, bật/tắt `AUTO`, bật tắt đèn Flash camera.
- **Tab Dáng đi & IK**: Tùy chỉnh độ cao thân (`h`), bước sải (`stride`), độ nhấc chân (`lift`), chu kỳ bước (`ms`), bù lệch hướng đi thẳng (`steer`) và kiểm tra tọa độ chân đơn lẻ.
- **Tab Hiệu chuẩn Servo**: Chỉnh góc gốc & lưu Flash cho 12 servo, đặt chuẩn `MPU6050` (`IMU CAL`).
- **Tab Cảm biến & Tiền**: Theo dõi khoảng cách siêu âm Trái/Phải, góc nghiêng IMU, % pin, Radar 24 GHz, GPS (hiển thị link Google Maps khi ra ngoài trời có fix), xem luồng video ESP32-CAM và bấm quét tiền trực tiếp.

### 7.4. Lệnh kiểm tra nhanh qua Serial Monitor (`115200 baud`)
- **Trên ESP32 Chính:**
  - `info` · `scan` (quét I2C `LU9685` & `MPU6050`) · `uss` · `imu` · `gps` · `vis` · `radar` · `espnow`
  - `dfpprobe` (kiểm tra trạng thái thẻ nhớ & số lượng file MP3) · `dfp 1` (phát thử bài 1)
  - `stand` · `sit` · `lie` · `walk` · `back` · `left` · `right` · `stop` · `auto on` · `off`
- **Trên Tay điều khiển:**
  - `info` (xem Joystick ADC, trạng thái 5 nút `A/B/C/D/SOS`, sóng ESP-NOW) · `mic` (kiểm tra mẫu I2S từ INMP441) · `sos`

---

## 8. Xử lý sự cố thường gặp

- **`LU9685: NOT DETECTED on I2C`**: Kiểm tra công tắc nguồn khối 5V/pin cho board LU9685 (cấp nguồn USB chỉ nuôi ESP32 không nuôi LU9685) và kiểm tra đúng 2 dây `SDA=25`, `SCL=26`.
- **ESP32 khởi động lại liên tục báo `Brownout detector was triggered` khi cắm nhiều tải qua USB**: Do cổng USB máy tính không đủ dòng đỉnh cho Wi-Fi + Loa/Radar; cần bật nguồn pin/Buck ngoài cho thân robot hoặc dùng dây USB ngắn, lõi đồng tốt.
- **Siêu âm luôn báo `999.0 cm`**: Cảm biến chưa có nguồn `5V` hoặc lỏng dây `TRIG/ECHO`.
- **ESP32-CAM báo lỗi nạp `COM3` trên Windows**: Do driver CH340 bản mới (`3.9.x`) xung đột chip nạp trên đế MB; hạ về driver `3.5.2019.1` hoặc giữ nút `IO0` nối `GND` qua mạch USB-TTL ngoài.
- **GPS nhận gói NMEA (`rx=YES`) nhưng `fix=NO`**: Cần mang robot ra ngoài trời thoáng (gần cửa sổ hoặc sân) `1–3 phút` để bắt đủ vệ tinh.

