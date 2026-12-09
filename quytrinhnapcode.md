# Quy trình nạp firmware trên phần cứng thật

Hệ thống có 3 vi điều khiển: 1 ESP32 trên xe (nối Pi) và 2 ESP8266 ở khối điều khiển:

| Vi điều khiển | Mã nguồn | Nối với Pi | Cách nạp |
|---|---|---|---|
| **ESP32 #1 · xe** (cân bằng, IMU, siêu âm) | `firmware/` | UART `/dev/serial0` (Pi GPIO14/15 ↔ ESP32 RX0/TX0) | Qua dây UART có sẵn (bấm BOOT + EN), hoặc USB |
| **ESP8266 A · mic** (INMP441 → WiFi) | `controller/board_a/` | WiFi (WebSocket :8765) | Qua USB của NodeMCU (tự vào chế độ nạp) |
| **ESP8266 B · joystick** (joystick + TFT → WiFi) | `controller/board_b/` | WiFi (WebSocket :8080) | Qua USB của NodeMCU (tự vào chế độ nạp) |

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

## 2. Khối điều khiển: ESP8266 A (mic) và ESP8266 B (joystick), qua USB hoặc WiFi (OTA)

Khối điều khiển là 2 board **ESP8266 NodeMCU**, mã nguồn trong `controller/`:

| Board | Mã nguồn | Làm gì | Gửi tới |
|---|---|---|---|
| **ESP8266 A · mic** | `controller/board_a/` | INMP441 → PCM16 16 kHz | Speech-control `ws://<Pi>:8765/audio` |
| **ESP8266 B · joystick** | `controller/board_b/` | Joystick (ADS1115) + nút + TFT 1.8" | robotd `ws://<Pi>:8080/ws` |

Sơ đồ chân: [controller/MACH_DIEU_KHIEN.md](controller/MACH_DIEU_KHIEN.md). Hai thư mục vẫn mở được bằng Arduino IDE;
tab Firmware build bằng PlatformIO (`platformio.ini` cùng cấu hình: NodeMCU, CPU 160 MHz, core ESP8266 3.1.2).

**Không cần Pi:** chạy robotd trên laptop rồi mở web trên laptop (thư mục `pi`, trong venv):
```bat
python -m robot.main --no-serial --no-camera --no-slam --no-voice
```
Mở **http://localhost:8080/#firmware**. Có Pi thì cắm USB của board vào Pi và dùng web của xe, các bước giống nhau.

1. Cắm USB của board vào máy đang chạy robotd. Cáp phải có dây dữ liệu. Không thấy cổng thì cài driver CH340 / CP2102.
2. Cột trái: chọn **ESP8266 A · mic** hoặc **ESP8266 B · joystick** → bấm **Build**.
   - Lần đầu web báo thiếu file, tự tạo `secrets.h` từ file mẫu và mở sẵn.
   - Điền `WIFI_SSID`, `WIFI_PASS` (mạng mà **Pi đang dùng**) và `PI_HOST` (IP của Pi: `hostname -I`), bấm **Lưu**, rồi Build lại.
3. **Cổng**: chọn cổng USB của board (`COMx` trên Windows, `/dev/ttyUSBx` trên Pi; bấm ↻ sau khi cắm) → **Build & nạp**.
   - Không cần bấm nút trên board: NodeMCU tự reset vào chế độ nạp. Ô *nạp bằng tay* để trống.
   - Nhật ký: `--chip esp8266 ... write_flash -z 0x0 firmware.bin` → `Writing at ... (100 %)` → `Hash of data verified` → `Hard resetting`.
4. Kiểm tra: board A chớp LED nhanh (chưa có WiFi) → chậm (có WiFi, chưa nối Pi) → sáng liên tục (đang gửi âm thanh).
   Board B hiện trạng thái trên màn TFT.
5. Xem `Serial.print` của board ngay trên web, ở tab **Serial** của khung dưới (tab **Nhật ký** giữ nguyên log build / nạp,
   bấm qua lại được). Tích sẵn **Mở Serial sau khi nạp** (mặc định): nạp xong web tự mở cổng, reset board, chuyển sang tab
   Serial và hiện log khởi động (vd `BOARD_B start`). Hoặc bấm **Mở cổng** (baud chọn bên cạnh, mặc định 115200).
   **Reset board** = bấm nút RST, **Xoá** = xoá màn hình Serial, **Dừng** = đóng cổng.
   Bấm Build / Nạp khi Serial đang mở thì web tự đóng cổng trước. Ô mã nguồn có số dòng, Ctrl+G để tới dòng.

**Lỗi thường gặp:**
- `Failed to connect to ESP8266`: sai cổng (đang chọn cổng Bluetooth COM3 / COM4?), cáp chỉ có dây nguồn, hoặc
  Arduino IDE / `pio device monitor` đang giữ cổng. Thử giảm baud xuống 115200.
- `Chưa điền secrets.h`: mở `secrets.h` trong cây mã nguồn, điền WiFi rồi Lưu.

### 2b. Nạp qua WiFi (OTA), từ firmware 1.1

Firmware `iotck-mic-esp8266-1.1` (board A) và `iotck-ctrl-esp8266-1.1` (board B) có sẵn nạp qua WiFi
(`controller/*/ota_8266.cpp`). Board đang chạy bản cũ hơn thì **lần đầu nạp bản 1.1 qua USB** như trên.

**Điều kiện:** máy đang chạy web (Pi hoặc laptop) và board **cùng mạng LAN** (cùng router / hotspot). Không cần cùng
tên WiFi, nhưng phải tới được IP của nhau. ESP8266 không chạy Tailscale: không nạp OTA xuyên mạng.

**Mật khẩu:** `#define OTA_PASS "..."` trong `secrets.h` của board. Máy chạy web đọc OTA_PASS từ `secrets.h` **của chính nó**
(`controller/board_x/secrets.h` trên laptop hoặc trên Pi), hai nơi phải giống nhau. Không có OTA_PASS = không cần mật khẩu.
`secrets.h` không được `deploy_pi.sh` copy: nạp OTA từ web trên Pi thì tự chép `secrets.h` lên Pi.

1. Board bật, đã vào WiFi. Lúc khởi động board in ra tab Serial: `WiFi OK, IP 192.168.x.y. Nap qua WiFi: ota://iotck-ctrl-b.local ...`
2. Chọn **ESP8266 A · mic** / **ESP8266 B · joystick**. Ô **Cổng** chọn `ota://iotck-mic-a.local` / `ota://iotck-ctrl-b.local`
   (tự chọn khi không có cổng USB nào đang cắm). Không phân giải được `.local` thì **Nhập cổng khác…** → `ota://<IP>`.
3. **Hỏi qua WiFi**: thấy phiên bản đang chạy, RSSI, dung lượng trống.
4. **Build & nạp**: `Gửi qua WiFi... (100 %)` → `Board đã ghi xong` → `firmware 1.1 → 1.x`.
   Board B tự về AN TOAN, gửi lệnh dừng và hiện `NAP FIRMWARE QUA WIFI...` trên màn trước khi nhận file.
   Lỗi giữa chừng (mất WiFi, sai mật khẩu, huỷ): board vẫn chạy firmware cũ, nạp lại là được.


---

## 3. Dự phòng: script trên laptop

Khi web không dùng được, cắm USB vào laptop rồi chạy (Git Bash):

```bash
./scripts/flash_esp32.sh          # ESP32 #1: tự SSH vào Pi để dừng robotd và thả TX, nạp qua USB laptop, kiểm tra IMU
NO_PI=1 ./scripts/flash_esp32.sh  # ESP32 #1 khi không SSH được Pi (phải rút dây Pi chân 8 → ESP32 RX0 trước)
pio run -d controller/board_a -t upload   # ESP8266 A (mic); board_b tương tự
```

---

## Lưu ý

- Sau khi bật nguồn, để xe **nằm yên khoảng 2 s** để ESP32 hiệu chỉnh gyro. Bước kiểm tra IMU sau khi nạp cũng cần điều này.
- Trên Pi không có git. Mỗi lần lưu file trên web, bản cũ được sao vào `firmware/.pio/backup/`.
  Lần chạy `deploy_pi.sh` sau sẽ **ghi đè** các file nguồn đã sửa trên Pi, nên thông số chỉnh được trên web
  **phải chép lại vào repo trên laptop**.
- `controller/board_a/secrets.h`, `controller/board_b/secrets.h` (mật khẩu WiFi) không được đưa lên git và không được
  `deploy_pi.sh` copy lên Pi: nạp khối điều khiển từ web trên Pi thì phải tạo lại `secrets.h` trên Pi.
- Nếu nạp bị huỷ giữa chừng, ESP32 có thể chưa có firmware chạy được. Chỉ cần nạp lại, chip không hỏng.
