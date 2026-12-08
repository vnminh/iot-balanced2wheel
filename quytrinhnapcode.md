# Quy trình nạp firmware trên phần cứng thật

Hệ thống có 2 vi điều khiển:

| Vi điều khiển | Mã nguồn | Nối với Pi | Cách nạp |
|---|---|---|---|
| **ESP32 #1 · xe** (cân bằng, IMU, siêu âm) | `firmware/` | UART `/dev/serial0` (Pi GPIO14/15 ↔ ESP32 RX0/TX0) | Qua dây UART có sẵn (bấm BOOT + EN), hoặc USB |
| **ESP32 #2 · mic** (INMP441 → WiFi) | `firmware-mic/` | WiFi (WebSocket) | **Qua WiFi (OTA)**, không cần cắm dây. Lần đầu tiên qua USB |

Nạp bằng tab **Firmware** trên web của xe: **http://raspberrypi4.local:8080/#firmware**
(xem / sửa mã nguồn → build bằng PlatformIO → nạp bằng esptool, nhật ký hiện trực tiếp trên web).

> Tab Firmware chưa được thử trên phần cứng thật. Lần đầu nên vừa nạp vừa theo dõi nhật ký, và để sẵn cách
> dự phòng ở [mục 3](#3-dự-phòng-script-trên-laptop).

---

## 0. Cài đặt (làm 1 lần)

Trên laptop (Git Bash), ở thư mục repo:

```bash
./scripts/deploy_pi.sh                                                     # copy code lên Pi (~/iot-ck) + restart robotd
ssh iot09@raspberrypi4.local '~/iot-ck/.venv/bin/pip install esptool'      # bắt buộc: công cụ nạp
ssh iot09@raspberrypi4.local '~/iot-ck/.venv/bin/pip install platformio'   # tuỳ chọn: build ngay trên Pi
ssh iot09@raspberrypi4.local 'groups'                                      # phải có "dialout" mới mở được cổng USB
```

- **Không cài PlatformIO trên Pi?** Build trên laptop: `pio run -d firmware -e main`, rồi trên web bấm
  **Tải file .bin lên** và chọn `firmware/.pio/build/main/firmware.bin`.
- Lần build đầu trên Pi, PlatformIO tải bộ công cụ ESP32 (vài trăm MB), mất khoảng **5–15 phút**. Các lần sau nhanh hơn nhiều.

---

## 1. ESP32 #1 (xe): nạp qua dây UART, không cần cắm USB

1. Đặt xe **nằm yên**.
2. Trên web chọn **ESP32 #1 · xe**, env **main**.
   Muốn chỉnh thông số: mở `include/config.h` → **Sửa** → **Lưu** (Ctrl+S).
3. Ở mục **Cổng** chọn **`/dev/serial0 · UART Pi ↔ ESP32 RX0/TX0`**. Ô *Vào chế độ nạp bằng tay* sẽ tự được tích.
4. Trên board ESP32: **giữ BOOT → nhấn rồi thả EN → thả BOOT**.
5. Bấm **Build & nạp** (hoặc **Nạp** nếu đã có file .bin).
   - Web tự dừng xe và tạm đóng UART của robotd.
   - Nhật ký hiện `Writing at 0x... (xx %)`.
6. Khi thấy dòng **"NHẤN EN"**: nhấn **EN** một lần.
7. Web tự mở lại UART và chờ ESP32. Thành công khi thấy:

   ```
   ✓ ESP32 đang gửi IMU 200 Hz · ... fw=iot-ck-2.x
   ```

**Không muốn bấm nút?** Cắm USB của ESP32 #1 vào **cổng USB của Pi** và chọn `/dev/ttyUSB0`.
Web tự thả GPIO14 rồi trả lại, ESP32 tự reset.

**Nạp lỗi (không kết nối được):**
- Làm lại bước 4 cho đúng thứ tự, hoặc chọn baud thấp hơn (**115200**).
- Bấm **Đọc chip** để thử kết nối trước khi nạp.

> Env `test_driver` và `test_mpu` là firmware test. Khi đang chạy chúng, robotd **không nhận được IMU**.
> Test xong phải nạp lại env **main**.

---

## 2. ESP32 #2 (mic): qua WiFi (OTA)

Firmware mic từ bản `iot-ck-mic-1.1` có sẵn chức năng nhận firmware qua WiFi (`firmware-mic/src/ota.cpp`).
Chip đang chạy bản cũ hơn (chưa có OTA) thì **lần đầu** phải nạp qua USB, xem mục 2b bên dưới.

1. Chọn **ESP32 #2 · mic**. Ô **Cổng** tự chọn `ota://iotck-mic.local · WiFi OTA`
   (ô baud và *nạp bằng tay* bị ẩn vì không dùng tới).
2. Bấm **Hỏi qua WiFi** để kiểm tra: nhật ký hiện phiên bản firmware đang chạy, RSSI, dung lượng còn trống.
3. Bấm **Build & nạp** (hoặc **Nạp** với file `.bin` đã có).
   - Nhật ký: `Gửi qua WiFi... (xx %)` → `ESP32 đã ghi xong, đang khởi động lại` → `firmware 1.1 → 1.x`.
   - Mic ngắt vài giây rồi tự nối lại Speech-control. Xe **không** bị dừng.
   - Lỗi giữa chừng (mất WiFi, huỷ) thì ESP32 vẫn chạy firmware cũ, nạp lại là được.

**Lỗi thường gặp:**
- `Không tìm thấy iotck-mic.local`: ESP32 chưa nối WiFi, hoặc Pi không phân giải được mDNS. Chọn
  **Nhập cổng khác…** và gõ `ota://<IP của ESP32>` (IP có trong `journalctl --user -u voice`: "ESP32 mic đã nối từ ...").
- `từ chối (401)`: `OTA_PASS` trong `firmware-mic/include/secrets.h` **trên Pi** khác với lúc build firmware đang chạy.
- Chỉ nạp được ảnh app (`firmware.bin`). Ảnh gộp, bootloader, *nạp đầy đủ* thì phải qua USB.

### 2b. Lần đầu: qua USB

1. Cắm USB của ESP32 #2 vào **Pi** (hoặc vào laptop rồi mở web chạy trên laptop).
2. Chọn **ESP32 #2 · mic** và bấm **Build**.
   - Lần đầu web báo thiếu file và tự tạo `include/secrets.h` rồi mở sẵn.
   - Điền `WIFI_SSID` và `WIFI_PASS` của mạng mà **Pi đang dùng**, `OTA_PASS` (mật khẩu nạp qua WiFi), bấm **Lưu**.
3. Chọn cổng `/dev/ttyUSB0`, không phải `ota://…` (hoặc `ttyUSB1` nếu ESP32 #1 cũng đang cắm USB) → **Build & nạp**.
   Không cần bấm nút trên board, ESP32 tự reset.
4. Kiểm tra: trên tab Bản đồ hoặc trong nhật ký Speech-control phải thấy mic đã kết nối.
   Cần xem log của mic thì chạy `pio device monitor` trên máy đang cắm USB
   (mong đợi: `Da noi Pi, dang gui am thanh`).

---

## 3. Dự phòng: script trên laptop

Khi web không dùng được, cắm USB vào laptop rồi chạy (Git Bash):

```bash
./scripts/flash_esp32.sh          # ESP32 #1: tự SSH vào Pi để dừng robotd và thả TX, nạp qua USB laptop, kiểm tra IMU
NO_PI=1 ./scripts/flash_esp32.sh  # ESP32 #1 khi không SSH được Pi (phải rút dây Pi chân 8 → ESP32 RX0 trước)
./scripts/flash_esp32_mic.sh      # ESP32 #2
```

---

## Lưu ý

- Sau khi bật nguồn, để xe **nằm yên khoảng 2 s** để ESP32 hiệu chỉnh gyro. Bước kiểm tra IMU sau khi nạp cũng cần điều này.
- Trên Pi không có git. Mỗi lần lưu file trên web, bản cũ được sao vào `firmware/.pio/backup/`.
  Lần chạy `deploy_pi.sh` sau sẽ **ghi đè** các file nguồn đã sửa trên Pi, nên thông số chỉnh được trên web
  **phải chép lại vào repo trên laptop**.
- `firmware-mic/include/secrets.h` (mật khẩu WiFi) không được đưa lên git và không được `deploy_pi.sh` copy lên Pi.
- Nếu nạp bị huỷ giữa chừng, ESP32 có thể chưa có firmware chạy được. Chỉ cần nạp lại, chip không hỏng.
