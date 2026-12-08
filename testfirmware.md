# Thử chức năng nạp firmware khi chưa có phần cứng (nạp ảo)

Tài liệu này mô phỏng **toàn bộ** quy trình của tab Firmware trên laptop: build → tạm đóng UART → nạp →
nhấn EN → mở lại UART → kiểm tra IMU và phiên bản firmware mới. Không cần ESP32, Raspberry Pi hay dây nối.
Quy trình trên xe thật: xem [quytrinhnapcode.md](quytrinhnapcode.md).

## Cái gì thật, cái gì giả

| Thành phần | Khi nạp ảo | Khi chạy trên xe |
|---|---|---|
| Web (tab Firmware), robotd, PlatformIO | **thật** | thật |
| ESP32 #1 | `pi/tools/fake_esp32.py`: chương trình đóng vai cổng UART của ESP32 | ESP32 qua `/dev/serial0` |
| esptool | `pi/tools/mock_esptool.py`: in log giống esptool, nạp vào ESP32 giả | esptool thật |
| Cổng UART | `socket://127.0.0.1:7000` (TCP trên máy) | `/dev/serial0` |
| Nút BOOT + EN | gõ `b` + Enter trong cửa sổ ESP32 giả | bấm nút trên board |
| Nút EN | gõ `r` + Enter | bấm nút EN |

ESP32 giả hoạt động giống chip thật:
- Khi chạy firmware: gửi khung IMU 200 Hz đúng định dạng của `firmware/src/link.cpp`. 2 s đầu ở trạng thái
  `CALIBRATING`, sau đó `BALANCING`. Nhận lệnh `VEL`, trả lời `INFO` và `PING`.
- Khi ở chế độ nạp: không gửi IMU, chỉ nhận dữ liệu nạp.
- Mỗi lúc chỉ **một** chương trình mở được cổng, như cổng serial thật. Nếu robotd chưa nhả cổng thì công cụ nạp
  bị từ chối, nhờ vậy kiểm tra được việc robotd tạm đóng UART.
- Sau khi nạp, phiên bản firmware mới lấy từ chuỗi `iot-ck-x.y` trong file `.bin`, tức `FW_VERSION` trong
  `firmware/include/config.h`. Sửa `FW_VERSION`, build, nạp ảo, rồi web phải báo đúng phiên bản mới.

Các lệnh dưới đây dùng **cmd** của Windows, chạy trong venv của repo (`.venv`).
Dùng PowerShell thì thay `set X=Y` bằng `$env:X="Y"`.

---

## 0. Chuẩn bị (1 lần)

```bat
cd C:\Users\phant\Documents\Study\iot\iot-balanced2wheel
python -m venv .venv
.venv\Scripts\activate
pip install -r pi\requirements.txt platformio
```

**Mỗi lúc chỉ chạy MỘT robotd.** Chuyển từ mục 1 sang mục 3 thì tắt robotd cũ trước (Ctrl+C ở cửa sổ đó),
vì nó chiếm cổng web 8080. Nếu vẫn bị báo `Cổng web 8080 đang bị chương trình khác giữ`:

```bat
netstat -ano | findstr :8080          &rem cột cuối là PID
taskkill /PID <số PID> /F
```

Muốn chạy song song 2 robotd thì cho cái thứ hai một cổng khác: thêm `--web-port 8081`, rồi mở `http://localhost:8081`.

---

## 1. Mức 1: chỉ web, không cần gì thêm

```bat
cd pi
python -m robot.main --no-serial --no-camera --no-slam
```

Mở **http://localhost:8080/#firmware** và kiểm tra:

| Thao tác | Kết quả đúng |
|---|---|
| Cột trái | 2 vi điều khiển: **ESP32 #1 · xe** và **ESP32 #2 · mic**; PlatformIO "có", esptool có phiên bản |
| Bấm `include/config.h` → **Sửa** → đổi 1 dòng → **Lưu** (Ctrl+S) | Báo "Đã lưu", bản cũ nằm trong `firmware\.pio\backup\` |
| Chuyển sang tab Bản đồ khi đang sửa dở | Quay lại vẫn còn nội dung đang sửa; tải lại trang thì trình duyệt hỏi trước khi bỏ |
| Ở tab Firmware, bấm W/A/S/D | Không lái xe (phím chỉ dùng cho ô soạn thảo) |
| Chọn **ESP32 #2 · mic** → **Build** | Báo đã tạo `include/secrets.h` từ file mẫu và mở sẵn file. Build lại khi chưa điền thì báo "Chưa điền" |
| Cổng → **Nhập cổng khác…** → `COM99` (cổng không tồn tại) → chọn file nạp → **Nạp** | Nhật ký hiện dòng đỏ `Could not open COM99...`, tác vụ kết thúc ở trạng thái **lỗi**. Không dùng COM3/COM4: trên máy này đó là cổng Bluetooth, esptool có thể treo lâu |

Nhớ hoàn tác thay đổi thử trong `config.h` (`git checkout firmware/include/config.h`).
Không cần xoá file `secrets.h` vừa được tạo, vì git đã bỏ qua file này.

---

## 2. Mức 2: build thật

Vẫn chạy server như mục 1. Chọn **ESP32 #1 · xe**, env **main** → **Build**.

- Lần đầu PlatformIO tải bộ công cụ ESP32 (vài trăm MB), mất vài phút.
- Kết quả đúng: nhật ký kết thúc bằng `SUCCESS` rồi `✓ Xong`. Ô **File nạp** có thêm `build · main`.
  File nằm ở `firmware\.pio\build\main\firmware.bin`.
- Thử build lỗi: thêm một dòng sai cú pháp vào `src/main.cpp`, lưu, build. Nhật ký phải hiện dòng `error:` (màu đỏ)
  và tác vụ kết thúc ở trạng thái lỗi. Thử xong sửa lại.

---

## 3. Mức 3: nạp ảo toàn bộ quy trình

### Cách nhanh: bấm đúp `pi\tools\sim_start.bat`

File này tự làm hết phần chuẩn bị: tạo file .bin giả, mở 3 cửa sổ và mở trình duyệt ở tab Firmware.
Trước khi chạy, tắt mọi robotd đang chạy (file sẽ báo nếu cổng 8080 còn bận).

| Cửa sổ (xem tên trên thanh tiêu đề) | Là gì | Bạn làm gì ở đó |
|---|---|---|
| **1. ESP32 #1 GIA (xe)** | ESP32 giả của xe. Nút BOOT và EN của nó là **phím gõ** | Gõ `b` + Enter = bấm BOOT + EN. Gõ `r` + Enter = bấm EN |
| **2. ESP32 #2 GIA (mic)** | ESP32 giả của mic, tự reset như cổng USB | Không cần làm gì, chỉ xem log |
| **3. robotd (nap ao)** | Server web, dùng esptool giả | Không cần làm gì. Muốn tắt thì Ctrl+C |
| **Trình duyệt** | Web ở `http://localhost:8080/#firmware` | Bấm nút ở đây |

Tắt hết: đóng 3 cửa sổ đó.

### Bài thử chính: nạp ESP32 #1 từ đầu đến cuối (kịch bản B)

Xếp **cửa sổ 1** và **trình duyệt** cạnh nhau cho dễ nhìn.

1. **Trình duyệt**, ô **Kết nối robotd ↔ ESP32** (dưới cùng bên phải) phải hiện
   `IMU 200 Hz · Đang cân bằng · firmware iot-ck-2.2`. Nghĩa là robotd đang nói chuyện với ESP32 giả.
2. **Trình duyệt**, cột trái: chọn **ESP32 #1 · xe**.
3. **Trình duyệt**, khung **2 · Nạp**:
   - **File nạp**: bấm **Tải file .bin lên** và chọn `pi\tools\fake_bins\xe_iot-ck-9.9.bin`.
   - **Cổng**: chọn `socket://127.0.0.1:7000 · ESP32 giả, UART của robotd`.
   - Ô **Vào chế độ nạp bằng tay** phải đang được tích, và có khung vàng hướng dẫn BOOT + EN.
4. **Cửa sổ 1**: gõ `b` rồi Enter. Cửa sổ hiện `ESP32 vào CHẾ ĐỘ NẠP`, tương đương giữ BOOT rồi nhấn EN trên board thật.
5. **Trình duyệt**: bấm **Nạp** rồi OK. Xem khung **Nhật ký**:
   `Tạm đóng UART` → `Connecting...` → `Writing at ... (xx %)` chạy tới 100 % → `Hash of data verified`.
6. Khi nhật ký hiện dòng vàng **"Nạp xong: NHẤN EN"**: chuyển sang **cửa sổ 1**, gõ `r` rồi Enter (= nhấn EN).
7. **Trình duyệt**: nhật ký hiện `Đã mở lại UART`, rồi
   `✓ ESP32 đang gửi IMU 200 Hz · ... fw=iot-ck-9.9`, rồi `✓ Xong`.
   Ô Kết nối giờ hiện **firmware iot-ck-9.9**, tức firmware "mới" đã nạp thành công.

Thấy đủ 7 bước như vậy là quy trình nạp hoạt động đúng. Các kịch bản A, C–J ở bảng dưới là những tình huống lỗi
và trường hợp đặc biệt, làm thêm nếu muốn. Mỗi kịch bản bắt đầu lại từ bước 3 của bài thử chính.

### Cách tự mở từng cửa sổ (nếu không dùng file .bat)

Mở **3 cửa sổ cmd**, cửa sổ nào cũng `cd` vào thư mục `pi` và chạy `..\.venv\Scripts\activate` trước.

**Cửa sổ 1: ESP32 #1 giả** (giống dây UART `/dev/serial0`: phải tự bấm BOOT / EN)
```bat
python tools\fake_esp32.py --mode uart --port 7000
```

**Cửa sổ 2: ESP32 #2 giả** (giống cổng USB: tự reset)
```bat
python tools\fake_esp32.py --mode usb --port 7001 --fw iot-ck-mic-1.0
```

**Cửa sổ 3: robotd** nối vào ESP32 giả và dùng esptool giả
```bat
set IOTCK_ESPTOOL=tools\mock_esptool.py
python -m robot.main --port socket://127.0.0.1:7000 --no-camera --no-slam --no-voice
```

Mở **http://localhost:8080/#firmware**:
- Ô "Kết nối robotd ↔ ESP32" phải hiện **IMU 200 Hz · Đang cân bằng · firmware iot-ck-2.2**.
- Tab Bản đồ: chip IMU màu xanh. Bấm W thì `Số bước T / P` trong Telemetry tăng, vì ESP32 giả cộng số bước theo lệnh VEL.

Trong tab Firmware, chọn **ESP32 #1 · xe**, cổng **`socket://127.0.0.1:7000 · ESP32 giả, UART của robotd`**.
Ô *Vào chế độ nạp bằng tay* sẽ tự được tích. File nạp: `build · main` (từ mục 2), hoặc bấm
**Tải file .bin lên** và chọn file giả trong `pi\tools\fake_bins\` (tạo ở bước dưới).

**Tạo file .bin giả** (khi chưa build được). Trong thư mục `pi`:
```bat
python tools\make_fake_bin.py
```
Lệnh tạo 3 file trong `pi\tools\fake_bins\`:

| File | Dùng để |
|---|---|
| `xe_iot-ck-9.9.bin` (300 kB) | Nạp vào ESP32 #1 giả: sau khi nạp, web phải báo `fw=iot-ck-9.9` |
| `mic_iot-ck-mic-9.9.bin` (250 kB) | Nạp vào ESP32 #2 giả (kịch bản G) |
| `hong_khong_header.bin` (64 kB) | File hỏng: web phải cảnh báo "không có header ESP32 (0xE9)" và bắt nhập địa chỉ nạp |

Tạo file với phiên bản khác: `python tools\make_fake_bin.py --fw iot-ck-3.0 -o tools\fake_bins\xe-3.0.bin`.
File giả có đúng cấu trúc ảnh ESP32 (esptool `image-info` báo hợp lệ) nhưng **không có code**:
**không nạp vào ESP32 thật**. Nếu lỡ nạp, chip không chạy; nạp lại firmware thật là xong.
Web từ chối file trên 16 MB: firmware thật chỉ khoảng 0,3–1,5 MB (flash ESP32 có 4 MB).

### Các kịch bản thử

| # | Làm | Kết quả đúng |
|---|---|---|
| A | **Quên bấm BOOT**: bấm **Nạp** ngay | Cửa sổ 1 báo `robotd đã nhả cổng`, rồi `esptool không đồng bộ được`. Web báo `Wrong boot mode detected`, rồi `Đã mở lại UART`, tác vụ **lỗi**. IMU chạy lại |
| B | **Nạp đúng**: cửa sổ 1 gõ `b` + Enter → web bấm **Nạp** → khi web hiện dòng **"NHẤN EN"**, cửa sổ 1 gõ `r` + Enter | Nhật ký: `Tạm đóng UART` → `Writing at ... (xx %)` (thanh tiến trình chạy trên **một dòng**) → `Hash of data verified` → `NHẤN EN` → `Đã mở lại UART` → `✓ ESP32 đang gửi IMU 200 Hz ... fw=<phiên bản trong file .bin>` → `✓ Xong` |
| C | **Quên nhấn EN**: như B nhưng không gõ `r` | Web chờ 20 s rồi báo `! Chưa thấy IMU từ ESP32: nhấn EN...`. Gõ `r` thì IMU chạy lại |
| D | **Đổi phiên bản**: sửa `#define FW_VERSION "iot-ck-2.3"` trong `config.h` → **Lưu** → cửa sổ 1 gõ `b` → **Build & nạp** → gõ `r` khi được nhắc | Dòng cuối có `fw=iot-ck-2.3`; ô Kết nối hiện `firmware iot-ck-2.3`. Thử xong trả lại giá trị cũ |
| E | **Huỷ giữa chừng**: gõ `b` → **Nạp** → bấm **Huỷ** khi đang `Writing at` | Tác vụ **đã huỷ**, `Đã mở lại UART`. Chip giả vẫn ở chế độ nạp (không có IMU) cho tới khi gõ `r`. Trên chip thật cũng vậy: nạp lại là được |
| F | **Đứt giữa chừng**: tắt robotd (Ctrl+C), chạy lại kèm `set MOCK_FAIL=write`, gõ `b` → **Nạp** | Dừng ở khoảng 40 % với `Packet content transfer stopped`, tác vụ **lỗi**, UART được mở lại. Thử xong `set MOCK_FAIL=` rồi chạy lại robotd. `MOCK_FAIL=hash` giả lập lỗi checksum |
| G | **Nạp mic qua USB**: chọn **ESP32 #2 · mic** → Cổng → **Nhập cổng khác…** → `socket://127.0.0.1:7001` → bỏ tích *nạp bằng tay* → **Nạp** (build `mic` trước, hoặc tải file .bin lên) | Cửa sổ 2: `tự reset vào chế độ nạp` → `Ghi flash` → `tự reset, chạy firmware mới`. Web: **không** có dòng `Tạm đóng UART` (mic không dùng UART của xe), IMU của xe vẫn chạy suốt |
| H | **Nạp mic qua WiFi (OTA)**: chọn **ESP32 #2 · mic** → Cổng tự chọn `ota://127.0.0.1:7081 · WiFi OTA` (sim_start.bat đặt `IOTCK_OTA_HOST`) → chọn `mic_iot-ck-mic-9.9.bin` → **Nạp**. Thử thêm **Hỏi qua WiFi** | Web: `Gửi qua WiFi... (100 %)` → `ESP32 đã ghi xong` → `firmware iot-ck-mic-1.0 → iot-ck-mic-9.9`. Ô baud / *nạp bằng tay* bị ẩn. Cửa sổ 2: `OTA: nhận ... byte qua WiFi`. Mật khẩu: chạy ESP32 giả với `--ota-pass abc`, web báo `từ chối (401)` nếu `OTA_PASS` trong `firmware-mic/include/secrets.h` khác |
| H | **Env test**: ESP32 #1 chọn env `test_mpu` | Hiện cảnh báo "Env test dùng chung UART0 với Pi..." |
| I | **Hai trình duyệt**: mở thêm một tab web khi đang nạp | Tab mới thấy ngay tác vụ đang chạy, chấm vàng trên tab "Firmware" và log chạy song song |
| J | **Đọc chip**: gõ `b` → **Đọc chip** | `Chip is ESP32-D0WD-V3`, `Detected flash size: 4MB`, UART mở lại. Gõ `r` để chạy lại firmware |

Kịch bản B là quy trình nạp qua `/dev/serial0` trên xe, chỉ thay nút bấm bằng phím gõ.

---

## 4. Bản mô phỏng KHÔNG kiểm tra được gì

- Giao thức nạp thật của ROM bootloader (SLIP, stub): esptool giả không nói giao thức thật. Mức 2 chỉ chứng minh
  build ra được file `.bin`, chưa chứng minh file đó chạy được trên chip.
- Lệnh `pinctrl` thả và trả GPIO14 (chỉ có trên Pi; trên Windows bước này tự được bỏ qua).
- Tốc độ và nhiễu của UART thật ở 460800 baud, dây nối, nguồn, quyền `dialout` trên Pi.
- PlatformIO chạy trên Pi (ARM 64-bit).

Những phần này phải thử trên phần cứng theo [quytrinhnapcode.md](quytrinhnapcode.md).
Lần đầu nạp thật nên dùng cách dự phòng `scripts/flash_esp32.sh` để so sánh.

---

## Tham khảo: các file của bản mô phỏng

| File | Vai trò |
|---|---|
| `pi/tools/sim_start.bat` | Bấm đúp: tạo file .bin giả, mở 3 cửa sổ (ESP32 #1 giả, ESP32 #2 giả, robotd nạp ảo) và trình duyệt |
| `pi/tools/fake_esp32.py` | ESP32 giả: `--mode uart\|usb`, `--port`, `--fw`. Phím: `b` BOOT+EN, `r` EN, `s` xem trạng thái, `q` thoát |
| `pi/tools/make_fake_bin.py` | Tạo file .bin giả hợp lệ (`--fw`, `--size`, `-o`); mặc định tạo 3 file trong `pi/tools/fake_bins/` (đã gitignore) |
| `pi/tools/mock_esptool.py` | esptool giả: nhận `write_flash` và `flash_id` (cả tên kiểu esptool 4 lẫn 5). Biến `MOCK_FAIL=write\|hash` |
| Biến `IOTCK_ESPTOOL` | robotd dùng chương trình này thay esptool thật (web hiện esptool "MÔ PHỎNG") |
| `python -m robot.main --port <cổng>` | Thay cổng UART trong `robot.yaml`, nhận cả `socket://host:port` |
