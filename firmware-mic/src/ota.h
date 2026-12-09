#pragma once
// Nạp firmware qua WiFi (OTA) cho ESP32 #2. Web của xe (tab Firmware, cổng ota://iotck-mic.local) gọi:
//   GET  http://iotck-mic.local:OTA_PORT/         -> {"device","fw","uptime_s","rssi","sketch","free_sketch","auth"}
//   POST http://iotck-mic.local:OTA_PORT/update   multipart, file firmware.bin (ảnh app, không phải ảnh gộp)
//        header X-OTA-Token: OTA_PASS (secrets.h), X-OTA-MD5: md5 của file (tuỳ chọn, kiểm tra sau khi ghi)
//        -> 200 "OK" rồi tự khởi động lại vào firmware mới | 401 sai mật khẩu | 500 lỗi ghi
// Firmware mới được ghi vào phân vùng OTA còn lại; ghi hỏng giữa chừng thì ESP32 vẫn chạy firmware cũ.

void otaBegin();
void otaPoll();   // gọi trong loop(): xử lý yêu cầu HTTP; trong lúc nhận firmware thì chặn vài giây (âm thanh bị bỏ)
