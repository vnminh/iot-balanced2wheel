# Bộ điều khiển xe: joystick + TFT + micro INMP441 trên một ESP8266

Trạng thái: **thiết kế mạch, chưa có firmware.** Mọi con số "ước tính" chưa được đo trên phần cứng.

## 1. Linh kiện

| Linh kiện              | Ghi chú                                                                       |
| ----------------------- | ------------------------------------------------------------------------------ |
| ESP8266 NodeMCU         | Bắt buộc dùng ESP8266 (ràng buộc của người dùng)                      |
| ADS1115                 | ADC 16 bit, 4 kênh, I2C, địa chỉ `0x48` khi ADDR nối GND                |
| Joystick analog 5 chân | GND, "5V", VRx, VRy, SW (có nhấn)                                            |
| TFT 1.8" 128x160 RGB    | Chân: GND, VDD, SCL, SDA, DC, CS, BLK, **RST**. Giả định chip ST7735 |
| INMP441                 | Micro I2S                                                                      |
| Nguồn                  | Cáp USB từ máy tính vào NodeMCU, không có nguồn ngoài                 |

Giả định chưa xác nhận:

- TFT giao tiếp **SPI** (có chân DC và CS thì không phải I2C). "Chip I2C" trong yêu cầu được hiểu là ADS1115.
- Chip điều khiển TFT là ST7735.

## 2. Vì sao chọn cách nối này

- ESP8266 chỉ có 1 ADC 0–1 V, không đọc nổi 2 trục joystick, nên dùng ADS1115.
- SPI cứng của ESP8266 nằm ở GPIO12/13/14, **trùng đúng chân I2S của INMP441**. Vì vậy TFT dùng SPI mềm trên chân khác.
- TFT chỉ cần 3 GPIO: CS nối GND (bus chỉ có một thiết bị), BLK nối 3V3, RST nối vào chân RST của NodeMCU (cả hai reset ở mức thấp, nên màn tự reset mỗi lần ESP8266 reset).

## 3. Bảng nối chân

| Khối    | Chân thiết bị | NodeMCU                          | GPIO | Ghi chú                                            |
| -------- | ---------------- | -------------------------------- | ---- | --------------------------------------------------- |
| INMP441  | SCK              | D7                               | 13   | Chân I2S cố định, giữ như firmware đã chạy |
|          | WS               | D5                               | 14   |                                                     |
|          | SD               | D6                               | 12   |                                                     |
|          | VDD              | 3V3                              |      | Không dùng 5 V                                    |
|          | GND, L/R         | GND                              |      | L/R nối GND                                        |
| ADS1115  | SDA              | D2                               | 4    |                                                     |
|          | SCL              | D1                               | 5    |                                                     |
|          | VDD              | 3V3                              |      |                                                     |
|          | GND, ADDR        | GND                              |      |                                                     |
|          | A0               | joystick VRx                     |      |                                                     |
|          | A1               | joystick VRy                     |      |                                                     |
|          | A2, A3           | để trống                      |      | Dự phòng, vd. nút PTT (mục 6)                   |
| TFT      | SCL              | D8                               | 15   | SPI mềm, SCK                                       |
|          | SDA              | D4                               | 2    | SPI mềm, MOSI                                      |
|          | DC               | D0                               | 16   |                                                     |
|          | CS               | GND                              |      | Chọn chip cố định                               |
|          | RST              | chân **RST** của NodeMCU |      | Không tốn GPIO, firmware khai báo reset = -1     |
|          | BLK              | 3V3                              |      | Đèn nền luôn sáng                              |
|          | VDD              | 3V3                              |      |                                                     |
|          | GND              | GND                              |      |                                                     |
| Joystick | GND              | GND                              |      |                                                     |
|          | "5V"             | **3V3**                    |      | **Không nối 5 V** (xem mục 4)              |
|          | VRx, VRy         | ADS1115 A0, A1                   |      |                                                     |
|          | SW               | D3                               | 0    | Nhấn xuống GND                                    |

Chân còn lại: A0 của ESP8266 (ADC 0–1 V) để trống. GPIO1/GPIO3 (TX/RX) dành cho cổng USB, không dùng.

```
 USB (máy tính) ──► NodeMCU ──► 3V3 ─┬──────────┬──────────┬──────────┐
                                     │          │          │          │
                                ┌────┴───┐ ┌────┴────┐ ┌───┴────┐ ┌───┴─────┐
   D2 (GPIO4)  SDA ─────────────┤ADS1115 │ │ TFT 1.8"│ │INMP441 │ │Joystick │
   D1 (GPIO5)  SCL ─────────────┤        │ │ SCL◄─D8 │ │SCK◄─D7 │ │VRx──►A0 │
                                │A0◄─VRx │ │ SDA◄─D4 │ │WS ◄─D5 │ │VRy──►A1 │
                                │A1◄─VRy │ │ DC ◄─D0 │ │SD ──►D6│ │SW ──►D3 │
                                └────────┘ │ CS ─GND │ │L/R─GND │ └─────────┘
                                           │ RST─►RST (chân RST của NodeMCU)
                                           │ BLK─3V3 │ └────────┘
                                           └─────────┘
```

## 3b. Chia nguồn bằng breadboard (NodeMCU không đủ chân 3V3 và GND)

Số chỗ cần nối nguồn trong bảng mục 3:

| Mạng         | Số chỗ nối | Gồm                                                                               |
| ------------- | ------------- | ---------------------------------------------------------------------------------- |
| **3V3** | 5             | ADS1115 VDD, TFT VDD, TFT BLK, INMP441 VDD, joystick "5V"                          |
| **GND** | 7             | ADS1115 GND, ADS1115 ADDR, TFT GND, TFT CS, INMP441 GND, INMP441 L/R, joystick GND |

Breadboard đang có: **10 cột (a–j) × 17 dòng (1–17) = 170 lỗ**, loại mini, **không có thanh nguồn riêng**. Quy ước dùng trong tài liệu này: **dòng** là số 1–17, **cột** là chữ a–j. Trong mỗi dòng, 5 lỗ a–e nối với nhau và 5 lỗ f–j nối với nhau, hai nhóm ngăn cách bởi rãnh giữa. Vì vậy **tự làm "thanh nguồn" từ các dòng**:

- Mỗi nhóm 5 lỗ a–e của một dòng là một điểm nối chung. Nếu một lỗ dùng để bắc cầu thì còn 4 lỗ cho dây khác.
- **Mạng 3V3 cần 6 lỗ** (1 nguồn + 5 tải): dùng **2 dòng**, nối nhau bằng 1 dây bắc cầu, còn 8 lỗ trống.
- **Mạng GND cần 8 lỗ** (1 nguồn + 7 tải): dùng **3 dòng**, nối nhau bằng 2 dây bắc cầu, còn 11 lỗ trống.
- Tổng cộng chỉ dùng **5 dòng trên 17 dòng** (chỉ dùng nhóm a–e, nhóm f–j để nguyên).

Bố trí gợi ý (chỉ dùng cột a–e, dòng đánh số 1–17):

| Dòng   | Mạng         | Nối với nhau                           |
| ------- | ------------- | ---------------------------------------- |
| 1, 2    | **3V3** | Dây bắc cầu giữa dòng 1 và 2       |
| 4, 5, 6 | **GND** | Dây bắc cầu giữa dòng 4–5 và 5–6 |

Bảng lỗ (tọa độ = số dòng + chữ cột, ví dụ `2c`):

| Lỗ | Cắm vào | Lỗ | Cắm vào |
|---|---|---|---|
| **1a** | NodeMCU 3V3 (nguồn) | **4a** | NodeMCU GND (nguồn) |
| **1b** | ADS1115 VDD | **4b** | ADS1115 GND |
| **1c** | TFT VDD | **4c** | ADS1115 ADDR |
| **1d** | dây bắc cầu tới 2d | **4d** | dây bắc cầu tới 5d |
| **1e** | trống (tụ 100 µF, đầu +) | **4e** | trống (tụ 100 µF, đầu −) |
| **2a** | TFT BLK | **5a** | TFT GND |
| **2b** | INMP441 VDD | **5b** | TFT CS |
| **2c** | Joystick chân "5V" | **5c** | trống |
| **2d** | dây bắc cầu tới 1d | **5d** | dây bắc cầu tới 4d |
| **2e** | trống | **5e** | dây bắc cầu tới 6e |
| | | **6a** | INMP441 GND |
| | | **6b** | INMP441 L/R |
| | | **6c** | Joystick GND |
| | | **6d** | trống |
| | | **6e** | dây bắc cầu tới 5e |

Dòng 3 để trống. Cột f–j không dùng.

Chỉ cần dây nguồn từ NodeMCU (1 dây 3V3, 1 dây GND) và các dây tải cắm vào các lỗ của các dòng này.

**Không cắm module vào breadboard.** ADS1115 (10 chân), TFT (8 chân), INMP441 (6 chân) và joystick (5 chân) tổng cộng 29 chân, nhiều hơn số dòng còn lại. Cách làm:

- **NodeMCU và các module để ngoài breadboard.**
- Dây tín hiệu: dùng dây Dupont **cái-cái** nối thẳng từ chân module tới chân NodeMCU.
- Dây nguồn: dùng dây Dupont **cái-đực**. Đầu cái cắm vào chân module (hoặc chân NodeMCU), đầu đực cắm vào dòng nguồn trên breadboard.
- Cắm tụ 100 µF (chân dài là +) giữa dòng 3V3 và dòng GND, và một tụ 100 nF giữa nguồn và GND gần mỗi module nếu có chỗ.

Nếu không có đủ dây Dupont cái-cái thì cắm module lên breadboard cũng được, nhưng mỗi chân module chiếm một dòng và nhiều chỗ tín hiệu sẽ phải bắc cầu. Cách ở trên gọn hơn.

Danh sách dây nguồn (từ thanh nguồn):

| Từ       | Tới                                                                               |
| --------- | ---------------------------------------------------------------------------------- |
| Thanh 3V3 | ADS1115 VDD, TFT VDD, TFT BLK, INMP441 VDD, joystick "5V"                          |
| Thanh GND | ADS1115 GND, ADS1115 ADDR, TFT GND, TFT CS, INMP441 GND, INMP441 L/R, joystick GND |

Danh sách dây tín hiệu (không qua thanh nguồn):

| Từ          | Tới        |
| ------------ | ----------- |
| NodeMCU D1   | ADS1115 SCL |
| NodeMCU D2   | ADS1115 SDA |
| NodeMCU D8   | TFT SCL     |
| NodeMCU D4   | TFT SDA     |
| NodeMCU D0   | TFT DC      |
| NodeMCU RST  | TFT RST     |
| NodeMCU D7   | INMP441 SCK |
| NodeMCU D5   | INMP441 WS  |
| NodeMCU D6   | INMP441 SD  |
| NodeMCU D3   | joystick SW |
| Joystick VRx | ADS1115 A0  |
| Joystick VRy | ADS1115 A1  |

Tổng cộng: 2 dây lấy nguồn từ NodeMCU, 12 dây nguồn phân phối, 12 dây tín hiệu, 3 dây bắc cầu giữa các dòng nguồn.

Sau khi nối, **trước khi cắm USB**, dùng đồng hồ đo thông mạch kiểm tra dòng 3V3 và dòng GND **không chạm nhau**.

## 4. Điều bắt buộc làm đúng trước khi cấp nguồn

1. **Chân "5V" của joystick nối vào 3V3.** Joystick chỉ là hai biến trở. Cấp 5 V thì tín hiệu có thể vượt VDD + 0,3 V của ADS1115 và làm hỏng nó.
2. **Chân boot:** GPIO0 (D3) và GPIO2 (D4) phải ở mức cao lúc bật nguồn, GPIO15 (D8) phải ở mức thấp. Đừng giữ nút joystick khi cắm USB hoặc khi nạp code.
3. **Nếu ESP8266 không boot** sau khi nối TFT, rút dây SCL (D8) và SDA (D4) của TFT ra thử. Một số module có trở kéo lên làm sai mức chân boot.
4. Mọi GND (NodeMCU, ADS1115, TFT, INMP441, joystick) nối chung.
5. Đặt tụ 100 µF giữa 3V3 và GND gần NodeMCU, tụ 100 nF gần ADS1115 và INMP441.
6. Nếu module ADS1115 và module khác đã có sẵn trở kéo lên cho SDA/SCL thì không thêm trở.

## 5. Kiểm tra từng bước

| Bước | Việc                                | Kết quả đúng                                                                           |
| ------ | ------------------------------------ | ------------------------------------------------------------------------------------------ |
| 1      | Chưa nối gì, cắm USB, đo 3V3    | 3,2–3,4 V                                                                                 |
| 2      | Nối ADS1115, chạy sketch quét I2C | Thấy `0x48`                                                                             |
| 3      | Nối joystick, đọc A0/A1           | Giữa thang ≈ nửa VDD, đẩy hết cỡ thì chạm hai đầu, nhấn SW thì GPIO0 xuống 0 |
| 4      | Nối TFT, vẽ màu thử              | Màn hình lên màu đúng, không lật ngược                                           |
| 5      | Nối INMP441, ghi âm thử           | Giống bước ghi âm trong `speech/Speech-control`                                      |
| 6      | Chạy cả ba cùng lúc              | Âm thanh không đứt khi màn hình cập nhật                                           |

## 6. Mở rộng tuỳ chọn: nút bấm

D0–D8 đã dùng hết. Nếu cần thêm nút (PTT, chế độ), nối một đầu nút xuống GND, đầu kia lên ADS1115 A2 hoặc A3, thêm điện trở kéo lên 10 kΩ về 3V3. Đọc điện áp: dưới 1 V là đang nhấn.

## 7. Rủi ro đã biết

| Rủi ro                                                                                                               | Hệ quả                            | Cách giảm                                                                                 |
| --------------------------------------------------------------------------------------------------------------------- | ----------------------------------- | ------------------------------------------------------------------------------------------- |
| SPI mềm chặn CPU khi vẽ (một khung đầy 128x160 màu ≈ 40 KB, **chưa đo thời gian**)                   | DMA I2S tràn, âm thanh đứt      | Chỉ vẽ lại vùng thay đổi, bản đồ cập nhật 1–2 Hz, đo số mẫu mất ở bước 6 |
| I2C 400 kHz đọc ADS1115 chen vào vòng I2S                                                                         | Mất mẫu                           | ADS1115 đọc 128 SPS, đo như trên                                                       |
| Joystick lệch tâm                                                                                                   | Xe trôi khi không chạm           | Đo tâm lúc khởi động, vùng chết khoảng 8–10%                                      |
| Module TFT có trở kéo lên trên chân boot                                                                        | ESP8266 không khởi động         | Mục 4, điểm 3                                                                            |
| Thư viện TFT có chạy SPI mềm với `CS = -1` và `RST = -1` hay không                                        | Phải đổi thư viện              | **Chưa kiểm**, sẽ kiểm lúc viết firmware                                        |
| RST của màn nối chân RST của NodeMCU: màn sẽ không reset khi chỉ firmware khởi động lại bằng phần mềm | Màn có thể còn trạng thái cũ | Firmware gửi lệnh khởi tạo đầy đủ mỗi lần chạy                                   |

**Phương án dự phòng: hai ESP8266.** Board A chỉ lo micro (như `speech/Speech-control`, đã chạy tốt). Board B lo joystick, ADS1115 và TFT, được dùng SPI cứng. Chọn phương án này nếu bước 6 cho thấy âm thanh bị đứt. Khi đó chân ở bảng mục 3 của board B có thể dùng lại SPI cứng (GPIO14 SCK, GPIO13 MOSI), vì không còn I2S chiếm chân.

## 8. Nối vào hệ thống xe (dự kiến, chưa viết code)

- **Lái:** gửi `{"type":"drive","v":…,"t":…}` qua WebSocket `/ws` của `robotd` (cổng 8080), khoảng 10 lần/giây. Mất WiFi thì watchdog 0,4 s của `robotd` tự dừng xe.
- **Bản đồ:** Pi gửi ảnh 1 bit đã thu nhỏ (khoảng 2,5 KB mỗi khung), ESP8266 tự tô màu.
- **Giọng nói:** ESP8266 đóng vai trò mic như `speech/Speech-control`. Hai dự án hiện dùng hai giao thức khác nhau (TCP và WebSocket), cần chọn khi viết firmware.

## 9. Kết quả thử phần cứng (2026-11-28, sketch `hw_test/hw_test.ino`)

| Khối | Kết quả | Ghi chú |
|---|---|---|
| ADS1115 | Chạy, địa chỉ `0x48` | Dây SDA/SCL thực tế đảo so với sơ đồ: dùng `Wire.begin(5, 4)` (SDA = D1, SCL = D2) |
| Joystick | Đọc được cả hai trục, đạt gần 0 V và 3,33 V | Lúc nghỉ ≈ 2,05 V (không phải 1,65 V), firmware phải đo tâm lúc khởi động. Dải đầy đủ chưa quét hết |
| Nút nhấn (D3) | Ghi nhận 8 lần nhấn | Chạy |
| INMP441 | Có tiếng, rms từ ≈ 390 (yên) lên ≈ 8400 (nói) | Dữ liệu nằm ở từ **TRÁI**, từ phải là nhiễu đầy thang. Firmware cũ đọc từ phải khi L/R nối GND, nên cần kiểm tra lại dây L/R |
| TFT | **Chưa xác nhận hình** | D8 (GPIO15) bị kéo lên lúc boot nên ESP8266 không khởi động (`boot mode:(7,0)`). Rút dây D8 thì boot bình thường |

Hai phát hiện làm đổi thiết kế:

1. **Vẽ TFT bằng SPI mềm làm mất âm thanh.** Điền đầy màn 128x160 mất 834 ms. Chỉ cập nhật vài chữ và một thanh mức (khoảng 70 ms mỗi 200 ms) đã làm số mẫu micro rớt từ 32.000 xuống khoảng 10.800 mỗi giây.
2. **I2S làm lỗi I2C.** Với I2S bật, ADS1115 trả về giá trị sai lặp lại (A1 = −11360, A0 = −15456) khoảng 14 lần trong 60 giây. Tắt I2S thì 0 lần trong 60 giây. Nguyên nhân khả dĩ nhất là I2C của ESP8266 chạy bằng phần mềm và nhịp bị ngắt I2S làm lệch (chưa kiểm chứng trực tiếp).

**Kết luận: tách thành hai ESP8266.** Board A chỉ lo micro INMP441 (như `speech/Speech-control`). Board B lo joystick, ADS1115 và TFT. Board B không còn I2S nên dùng được SPI cứng cho TFT (SCK GPIO14, MOSI GPIO13), không còn vướng chân boot GPIO15.

## 10. Thiết kế hai ESP8266 (thay thế mục 2, 3 và 3b)

Hai board không nối dây với nhau, chỉ nói chuyện qua WiFi. Mỗi board cắm USB riêng.

### Board A: micro INMP441

| INMP441 | NodeMCU A | GPIO |
|---|---|---|
| SCK | D7 | 13 |
| WS | D5 | 14 |
| SD | D6 | 12 |
| VDD | 3V3 | |
| GND | GND | |
| L/R | GND (chân kề GND trên mạch mic) | |

3V3 và GND lấy thẳng từ chân của board A, không cần breadboard.

### Board B: joystick, ADS1115, màn TFT

| Khối | Chân thiết bị | NodeMCU B | GPIO | Ghi chú |
|---|---|---|---|---|
| ADS1115 | SDA | D1 | 5 | Đúng như đã đấu thực tế |
| | SCL | D2 | 4 | Code dùng `Wire.begin(5, 4)` |
| | A0, A1 | joystick VRx, VRy | | |
| | VDD / GND / ADDR | 3V3 / GND / GND | | Địa chỉ `0x48` |
| TFT | SCL | **D5** | 14 | SPI cứng (đổi từ D8) |
| | SDA | **D7** | 13 | SPI cứng (đổi từ D4) |
| | DC | D0 | 16 | |
| | RST | chân RST của NodeMCU | | |
| | CS / VDD / GND | GND / 3V3 / GND | | |
| | BLK | **để hở** | | Đèn nền kích hoạt mức thấp: nối 3V3 làm TẮT đèn (đã thử trên màn thật) |
| Joystick | SW | D3 | 0 | Nhấn xuống GND |
| | "5V" | **3V3** | | |
| | GND | GND | | |

D8 (GPIO15) không còn dùng nên lỗi không boot (`boot mode:(7,0)`) biến mất.

### Breadboard cho board B (giữ nguyên các lỗ đã cắm, chỉ gỡ dây micro)

Gỡ ba dây của micro cũ ở lỗ **2b** (VDD), **6a** (GND), **6b** (L/R). Các lỗ còn lại giữ nguyên như bảng ở mục 3b, trừ các lỗ INMP441 nay để trống.

## 11. Sửa lỗi sau khi thử trên màn thật (2026-11-29)

- **BLK của màn để hở, không nối 3V3.** Đèn nền của màn này kích hoạt mức thấp: nối BLK vào 3V3 thì màn tối đen dù đang vẽ đúng, rút dây ra thì sáng. Gỡ dây BLK ở lỗ **2a** trên breadboard.
- Dây màn xác nhận đúng: SCL = D5, SDA = D7 (SPI cứng), DC = D0. Màn hiện đúng màu.
- Board B chạy firmware thật `board_b/board_b.ino` (joystick, màn hình, WebSocket tới `robotd`). Phần WiFi và WebSocket chưa thử vì cần hotspot và Pi.

## 12. Kết nối board B với Pi (2026-11-29)

- Hotspot điện thoại phải ở băng **2,4 GHz**. ESP8266 không thấy mạng 5 GHz (lúc đầu `Redmi10` ở 5 GHz kênh 64 nên board không nối được).
- Board B nối WiFi và WebSocket `ws://10.90.45.128:8080/ws` tới `robotd` thành công. `robotd` nhận đúng lệnh: board gửi `v = jy × 0,15`, `t = jx × 0,08`, `robotd` ghi nhận `cmd=(v, t)` nguồn `manual`, khớp từng số. Về giữa cần thì `robotd` nhận lệnh dừng `(0, 0)`.
- Chiều joystick đã hoán đổi trong firmware: trục A0 là tiến/lùi (A0 tăng = lùi), trục A1 là trái/phải (A1 tăng = trái). Hành trình mỗi hướng khoảng 10.000 đơn vị ADS từ tâm, firmware dùng `JOY_HALF_RANGE 9500`, bốn hướng đạt ±1,00.
- `TFT_ROTATION 3` (nằm ngang 160×128). Mức 1 bị ngược 180° trên mạch này.
- Lúc thử, trạng thái xe trên `robotd` là `WAITING` (ESP32 xe chưa dựng thẳng), nên xe không chạy. **Chưa thử lái xe thật.**
- Địa chỉ Pi (`PI_HOST` trong `board_b/secrets.h`) phụ thuộc DHCP của hotspot, đổi thì sửa lại.

## 13. Firmware board A (micro) gửi âm thanh lên Pi (2026-11-29)

- `board_a/`: INMP441 → I2S 32 kHz → trung bình cặp mẫu xuống 16 kHz → khung 20 ms (640 byte) → WebSocket `ws://PI_HOST:8765/audio`, đúng giao thức `WsAudioSource` của `Speech-control` (tin `hello`, khung nhị phân PCM16, tin `stat` mỗi 5 giây).
- Tự chọn từ I2S có tín hiệu (từ có rms nhỏ hơn): trên các board này là từ TRÁI, không phụ thuộc dây L/R.
- LED trên board (board A có thể chạy không USB): chớp nhanh = chưa có WiFi, chớp chậm = có WiFi chưa nối Pi, sáng liên tục = đang gửi âm thanh.
- **Phải biên dịch với `ip=hb2f`** (lwIP băng thông cao): `esp8266:esp8266:nodemcuv2:xtal=160,ip=hb2f`. Với mặc định (`lm2f`) chỉ gửi được khoảng 25% số khung.
- Gửi không chặn: bộ đệm TCP đầy thì bỏ khung đó mà giữ kết nối, chỉ đóng nếu 3 giây liền không gửi được khung nào.
- Thử với server giả lập trên laptop (cùng giao thức): ngắt/nối 19 lần/50 s (bản đầu) → 3 → 2 sau khi sửa; khung/s nhiều giây đạt 46–52 (đích 50) nhưng còn đoạn tụt xuống 8–20; khoảng 50% khung bị bỏ trong phép thử cuối. **Chưa thử với Pi thật**: cổng 8765 trên Pi đang đóng.

## 14. Triển khai Speech-control bản WebSocket lên Pi và đo đường WiFi (2026-11-29)

- Pi đã được cài lại (khoá SSH host mới, người dùng xác nhận). Bản `Speech-control` trên Pi là bản cũ chỉ đọc micro gắn vào Pi (voiceHAT), không có `WsAudioSource`.
- Đã triển khai: sao lưu bản cũ ở `~/iot-ck/Speech-control.bak/` (không gồm `models/`), chép `realtime_asr_streaming.py`, `speech_control.py`, `robot_commands.py`, `vi_dictionary.py` từ laptop (checksum khớp), đặt `voice.env` thành `VOICE_ARGS=--source ws --listen 0.0.0.0:8765 --chunk-size 32`, khởi động lại `voice`. Cổng 8765 mở, board A nối được (`ESP32 mic: iotck-mic-a ..., 16000 Hz`). Quay lại bản cũ: chép lại từ `.bak` và `systemctl --user restart voice`.
- **Đường WiFi board A → Pi chưa ổn định**: kết nối bị ngắt/nối lại mỗi vài giây, chỉ một phần khung âm thanh tới nơi. Số đo: Pi dùng khoảng 17% CPU, 48,7 °C, không giảm xung (không phải do Pi quá tải); TCP trên Pi nhận khoảng 10 KB/s thay vì 32 KB/s và có gói đến sai thứ tự; ping Pi → board A dao động 4–65 ms; `wlan0` của Pi báo `Tx excessive retries: 313` và **Power Management: on**. Cả hotspot và Pi dùng kênh 1; lúc quét có một mạng hàng xóm rất mạnh (-31 dBm) ở kênh 2 (nhiễu kênh kề, chưa chứng minh).
- Đã thử (chưa đủ): lwIP `ip=hb2f` (cải thiện rõ khi thử với laptop), gửi không chặn, khung 40 ms (1280 byte). Chưa có tác dụng rõ với Pi.
- Chưa thử: tắt Power Management của `wlan0` trên Pi (cần `sudo`), đổi kênh hotspot sang 6 hoặc 11.

## 15. Giọng nói chạy từ đầu đến cuối (2026-11-29)

- Đã tắt Power Management WiFi của Pi (`sudo iwconfig wlan0 power off`, **chỉ có hiệu lực tới lần khởi động lại**; muốn vĩnh viễn phải cấu hình NetworkManager). Sau khi tắt, Pi nhận gần đúng 32 KB/s từ board A, chỉ vài gói sai thứ tự, không còn ngắt kết nối liên tục.
- Phép thử nói "tiến mười" / "dừng" ba lần: Pi nhận dạng đúng ("TIẾNG MƯỜI" → sửa thành "tiến mười" → lệnh `Tiến 10 cm`; "DỪNG" → `Dừng`, `Đã dừng`). `robotd` từ chối lệnh tiến vì xe `WAITING` (chưa cân bằng): `Bỏ qua lệnh giọng nói: xe chưa cân bằng`. **Chưa thử với xe cân bằng thật.**
- Board A khi đó: 25 khung/s đều (khung 40 ms), 0 khung bỏ thêm, RSSI khoảng -70 dBm (yếu nhưng ổn định). Nói rất gần làm đỉnh chạm 0 dBFS (vỡ tiếng nhẹ) nhưng vẫn nhận dạng đúng.

## 16. Cải thiện giọng nói và hiển thị kết quả trên màn hình (2026-11-29)

Sau phép thử giọng nói có xe `BALANCING` (xoay trái 90° đo được 87,4° nhưng một câu bị nghe sai thành 9°):

- **Board A:** `SOFTWARE_GAIN 0.5f` (giảm 6 dB) vì nói sát micro làm đỉnh chạm 0 dBFS (vỡ tiếng).
- **Từ điển** (`iot-balanced2wheel/Speech-control/vi_dictionary.py`): thêm các lỗi nghe nhầm đo thực: `so` → xoay, `tài`/`tải` → trái, `mây` → mươi. Câu thực tế "SO VỚI TÀI CHÍNH MÂY" giờ ra "xoay trái chín mươi" (90°).
- **Ngưỡng an toàn** (`MIN_MOVE_CM = 5`, `MIN_TURN_DEG = 15` trong `vi_dictionary.py`, kiểm trong `robot_commands.py`): lệnh nhỏ hơn bị **bỏ** và báo lỗi "quá nhỏ", vì thường là do nghe thiếu số ("xoay trái chín" = 9° trước đây đã chạy thật). Đã thêm ca kiểm thử; bộ kiểm thử đạt cả trên laptop và trên Pi.
- **Triển khai lên Pi:** bản trước của `vi_dictionary.py`, `robot_commands.py`, `test_robot_commands.py` lưu ở `~/iot-ck/Speech-control/*.prev`; `voice` đã khởi động lại.
- **Màn hình board B** có khu "GIONG NOI": câu Pi nghe được, lệnh hiểu ra, kết quả chạy (kèm số đo được), cảnh báo/từ chối. Dữ liệu lấy từ sự kiện `{"type":"event","msg":"🎤 ..."}` mà `robotd` phát cho mọi client web. Font màn chỉ có ASCII nên `board_b/vi_ascii.h` bỏ dấu tiếng Việt (đã kiểm thử trên chip: 12/13 ca đạt, ca còn lại là gõ sai giá trị mong đợi, đã sửa).
- **Điểm yếu đã biết (có sẵn từ trước, chưa sửa):** từ thường ngày "để" bị từ điển sửa thành "rẽ" (qua bước bỏ dấu), có thể gây nhận nhầm khi có tiếng nói nền.

## 17. Kiểm tra đầu vào âm thanh và bộ nhận dạng (2026-11-29)

Ghi lại đúng luồng board A gửi lên Pi trong 61 s (dịch vụ `voice` tạm dừng khi ghi, rồi bật lại): `recordings/rec_pi_20261129_1346.wav`.

- **Đường truyền:** 25,0 khung/s đều suốt 61 s, khoảng trống lớn nhất 56 ms, 0 khoảng trống > 200 ms, 0 mẫu chạm trần.
- **Chất lượng tín hiệu:** DC ≈ 0, nền yên lặng -57,3 dBFS, giọng nói to -14,6 dBFS (SNR ≈ 43 dB). Đỉnh -0,5 dBFS dù board A đã giảm một nửa khuếch đại: bạn nói rất gần hoặc rất to.
- **Pi theo kịp thời gian thực:** chạy offline bộ nhận dạng trên bản ghi mất 7,1 s cho 61,2 s âm thanh (RTF 0,12), nên CPU không phải nguyên nhân nhận kém.
- **Độ chính xác trên bản ghi sạch** (công cụ `asr_eval.py`, dùng đúng quy trình VAD + Zipformer + từ điển của dịch vụ): trong 12 lệnh nói, đúng 7 (xoay trái 90 ×2, xoay phải 90 ×2, tiến 50 ×2, một "dừng"), sai 5. Từ yếu nhất là "mười": nghe thành "mì", "mổ", "mù", "mô hình" ("tiến mười" ×2 và "lùi mười" ×2 đều hỏng); một "dừng lại" nghe thành "NHƯNG LÀ".
- **Đã thử thay thông số** (cùng bản ghi): đệm đuôi 0,3 → 0,8 s không đổi kết quả; beam 4 → 8 sửa được một câu ("lùi mười"); độ khuếch đại nhỏ hơn (×0,5) kém hơn, ×1 và ×2 tương đương.
- **Rủi ro đã thấy:** tiếng nói nền (TV, người nói chuyện) bị từ điển bóp thành "dừng", "lùi", "xoay" qua bước sửa lỗi gần đúng và bước bỏ dấu. Lệnh cần có số nên đa số bị bỏ, nhưng không hoàn toàn an toàn.

## 18. Chỉnh độ sáng màn: không làm (2026-11-29)

Đã cân nhắc nối BLK vào D8 qua 1 kΩ để chỉnh độ sáng bằng PWM, nhưng chốt **giữ cách cũ: BLK để hở, đèn sáng hết cỡ**. Sơ đồ về lại như mục 11, không có dây thêm.

**Vì sao nối BLK vào 3V3 thì màn tối:** đèn nền của module này kích hoạt mức THẤP (suy ra từ thử nghiệm: nối 3V3 tối, rút dây thì sáng). Nối BLK lên 3V3 là ngắt đèn nền, màn vẫn nhận lệnh vẽ nhưng không thấy. Rút dây ra thì mạch trong module tự kéo BLK xuống thấp nên đèn sáng.

Nếu sau này cần chỉnh độ sáng: BLK qua 1 kΩ tới D8 (GPIO15, phải ở mức thấp lúc boot nên hợp với BLK bị kéo thấp), `analogWrite(15, 1023 * (1 - độ_sáng))`. Firmware hiện không điều khiển D8.

## 19. Chuyển sang nguồn pin ngoài qua mạch hạ áp LM2596 (ZX-052) và breadboard (`so_do_noi_day.html`)

Thay vì cắm 2 cáp USB từ máy tính, nguồn pin điện áp lớn (7–35 V, ví dụ 2S/3S Li-ion 7,4–12,6 V hoặc ắc quy 12 V) được hạ xuống **5,0 V** qua module **LM2596 (ZX-052)** rồi cấp vào breadboard cho cả **NodeMCU A** và **NodeMCU B**:

- **Mạch hạ áp LM2596 (ZX-052):**
  - `IN+` ← cực dương `+` của pin (nên qua công tắc nguồn); `IN−` ← cực âm `−` của pin.
  - **Bắt buộc chỉnh trước khi nối tải:** dùng đồng hồ đo ở `OUT+` / `OUT−` và vặn biến trở trên LM2596 về đúng **5,0 V**.
- **Dòng 8 (`VIN`, 5,0 V):** `8a` = `LM2596 OUT+ (5 V)`, `8b` = `VIN` NodeMCU A, `8c` = `VIN` NodeMCU B (`8d`, `8e` trống).
- **Dòng 7:** để trống (ngăn cách `GND` và `VIN`).
- **Dòng 4–6 (`GND` chung):** giữ nguyên các lỗ cũ của board B (`4a`, `4b`, `4c`, `5a`, `5b`, `6c`, cầu `4d–5d`, `5e–6e`), dùng thêm `5c` = `GND` NodeMCU A và `6a` = `LM2596 OUT−`.
- **Dòng 1–2 (`3V3`):** giữ nguyên như trước (`1a` lấy `3V3` từ ổn áp của NodeMCU B cấp cho `1b` ADS1115 VDD, `1c` TFT VDD, `2c` Joystick "5V"). **Tuyệt đối không** nối chung chân `3V3` giữa hai NodeMCU; Board A vẫn cấp `3V3` và `GND` thẳng cho micro INMP441.
- **Lưu ý nạp code:** tắt công tắc pin hoặc rút dây `OUT+` ở lỗ `8a` trước khi cắm cáp USB vào máy tính.
