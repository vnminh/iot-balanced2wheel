#pragma once
#include <Arduino.h>

// Tham số cân bằng đổi được lúc chạy (không cần nạp lại firmware). Mặc định = config.h.
// Pi -> ESP32 (dòng text):
//   SET:kp=16,kd=2.8,...   đặt một hay nhiều tham số (kẹp vào giới hạn an toàn) -> PARAM:...
//   GET                    -> PARAM:kp=.. kd=.. ksp=.. ksi=.. tau=.. notch=.. nq=.. off=.. src=default|flash|set
//   SAVE                   lưu vào flash (NVS). Đang cân bằng thì HOÃN tới khi xe nằm (ghi flash làm khựng vòng
//                          400 Hz) -> ACK:SAVE_PENDING, xong -> ACK:SAVED
//   DEFAULTS               về mặc định config.h (chưa xoá flash; SAVE để lưu)
// Khoá: kp kd (vòng góc), ksp ksi (vòng tốc độ), tau (bộ lọc bù, s), notch (Hz, 0 = tắt), nq (Q notch), off (offset độ)
namespace Params {

struct Values {
  float kp, kd, ksp, ksi, tau, notch, nq, off;
};

extern Values P;               // đang dùng (đọc trong vòng điều khiển)
extern volatile bool notchDirty;   // notch / nq vừa đổi -> main thiết kế lại bộ lọc

void begin();                  // nạp từ flash nếu có
bool handle(const char *line); // true nếu là lệnh tham số (đã xử lý)
void report();                 // gửi PARAM:...
void serviceSave(bool balancing);   // gọi trong loop: ghi flash khi được phép

}  // namespace Params
