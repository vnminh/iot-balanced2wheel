#pragma once
// Nạp firmware qua WiFi (OTA) cho ESP8266 của khối điều khiển (board A mic, board B joystick).
// File này giống hệt nhau ở controller/board_a và controller/board_b (Arduino IDE cần file nằm trong thư mục sketch):
// sửa ở một nơi thì chép sang nơi kia.
//
// Web (tab Firmware, cổng ota://<DEVICE_NAME>.local hoặc ota://<IP>) gọi, cùng giao thức với firmware-mic/src/ota.cpp:
//   GET  http://<board>/         -> {"device","fw","chip","ip","uptime_s","rssi","heap","sketch","free_sketch","auth"}
//   POST http://<board>/update   multipart, file firmware.bin (.pio/build/<env>/firmware.bin)
//        header X-OTA-Token: OTA_PASS (secrets.h), X-OTA-MD5: md5 của file (kiểm tra sau khi ghi)
//        -> 200 "OK" rồi tự khởi động lại vào firmware mới | 401 sai mật khẩu | 500 lỗi ghi
// ESP8266 ghi firmware mới vào vùng trống phía sau firmware đang chạy; chỉ khi nhận đủ và đúng MD5 thì lúc khởi động
// lại bootloader mới chép đè. Hỏng giữa chừng (mất WiFi, huỷ) thì vẫn chạy firmware cũ.
// Máy nạp (Pi hoặc laptop chạy robotd) phải CÙNG MẠNG LAN với board. Mật khẩu: OTA_PASS trong secrets.h (trống = không cần).

// Gọi trong setup() sau WiFi.begin(). onStart: khi bắt đầu nhận firmware (vd dừng xe, báo lên màn hình);
// onFail: khi nạp hỏng (firmware cũ chạy tiếp, vd vẽ lại màn hình).
void otaBegin(const char *device, const char *fw, void (*onStart)() = nullptr, void (*onFail)() = nullptr);

// Gọi mỗi vòng loop(). Trong lúc nhận firmware (vài giây) loop() bị chặn.
void otaPoll();
