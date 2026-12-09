#pragma once
#include <Arduino.h>

// Liên kết UART với Raspberry Pi (LINK_UART trong config.h).
//
// Pi -> ESP32: dòng text kết thúc '\n'
//     VEL:<v>,<t>   v = tốc độ tiến (m/s, + = tới), t = chênh lệch mỗi bánh
//                   (m/s, + = quay phải). Web gửi lệnh này 10 lần/giây.
//     CMD:<TÊN>     FORWARD BACKWARD LEFT RIGHT ROTATE ROTATE_LEFT STOP
//                   (tương thích uart_link.py / điều khiển giọng nói cũ)
//     PING          ESP32 đáp "PONG"
//   Lệnh nào cũng là nhịp tim: quá CMD_TIMEOUT_MS không nghe gì -> dừng.
//
// ESP32 -> Pi: khung nhị phân  A5 5A <type> <len> <payload...> <crc8>
//   crc8 (đa thức 0x07, khởi tạo 0) tính trên type, len, payload.
//   type 0x01 IMU (32 byte, little-endian):
//       uint32 t_us        micros() lúc đọc xong MPU
//       int16  acc[3]      thô, 8192 LSB/g  (khung cảm biến)
//       int16  gyro[3]     thô đã trừ offset, 32.8 LSB/(deg/s)
//       int32  steps[2]    tổng số bước trái, phải (+ = bánh lăn tới)
//       uint8  state       0 hiệu chỉnh, 1 chờ dựng, 2 đang cân bằng
//       uint8  flags       bit0 có lệnh từ Pi, bit1 động cơ đang bật,
//                          bit2 bộ điều khiển chạm giới hạn (dễ trượt bước) từ mẫu trước
//       uint16 seq
//       float  pitch       rad, + = chúi tới: đúng góc vòng cân bằng đang dùng (SLAM bù nghiêng ảnh trần).
//                          Thêm ở firmware 2.1; Pi vẫn nhận gói 28 byte cũ (tự tính pitch từ acc + gyro).
//   type 0x02 TEXT: ACK:..., ST:READY|BALANCING|FALLEN|IMU_ERROR, INFO:..., SONAR:STOP|CLEAR, PONG
//   type 0x03 SONAR (7 byte, firmware 2.2): một số đo vừa xong
//       uint32 t_us        micros() lúc ECHO kết thúc
//       uint8  idx         chỉ số cảm biến (thứ tự trong SONAR_SENSORS)
//       uint16 mm          khoảng cách; 0 = không có vang trong tầm, 0xFFFF = cảm biến lỗi (ECHO không lên)
//   type 0x04 SONAR_GEOM (4 + 9·n byte): bảng vị trí cảm biến, gửi lúc khởi động, mỗi 2 s và khi nhận INFO
//       uint8 version (=1) · uint8 count · uint16 max_range_mm
//       count lần: int16 x_mm · int16 y_mm · int16 yaw_cdeg (0,01°, + = trái) · uint8 half_deg · uint16 stop_mm
namespace Link {

enum : uint8_t { T_IMU = 0x01, T_TEXT = 0x02, T_SONAR = 0x03, T_SONAR_GEOM = 0x04 };

struct __attribute__((packed)) SonarReading {
  uint32_t t_us;
  uint8_t idx;
  uint16_t mm;
};
static_assert(sizeof(SonarReading) == 7, "SonarReading phai 7 byte");

struct __attribute__((packed)) SonarGeomItem {
  int16_t x_mm, y_mm, yaw_cdeg;
  uint8_t half_deg;
  uint16_t stop_mm;
};
static_assert(sizeof(SonarGeomItem) == 9, "SonarGeomItem phai 9 byte");

struct __attribute__((packed)) ImuPacket {
  uint32_t t_us;
  int16_t acc[3];
  int16_t gyro[3];
  int32_t steps[2];
  uint8_t state;
  uint8_t flags;
  uint16_t seq;
  float pitch;
};
static_assert(sizeof(ImuPacket) == 32, "ImuPacket phai 32 byte");

void begin();
void poll();  // gọi mỗi vòng loop(); không bao giờ chặn

// Lệnh đã được giới hạn và làm mượt (gọi mỗi chu kỳ điều khiển với dt)
void update(float dt);
float speed();     // m/s, + = tới
float target();    // m/s, lệnh tiến/lùi đích (chưa làm mượt)
float turn();      // m/s chênh lệch mỗi bánh, + = quay phải
bool alive();      // còn nhận lệnh trong CMD_TIMEOUT_MS
bool consumeTargetChanged();  // true một lần mỗi khi đích tốc độ TIẾN/LÙI đổi (đổi lệnh quay thì không)
void clear();      // dừng ngay (khi ngã / lỗi cảm biến)

void sendImu(const ImuPacket &p);
void sendFrame(uint8_t type, const void *payload, uint8_t len);
bool consumeInfoRequest();   // Pi vừa gửi INFO (gửi lại bảng vị trí siêu âm)
void sendText(const char *fmt, ...);
// Log debug: gửi khung TEXT "LOG:..." (và in ra USB nếu USB không dùng cho Pi)
void log(const char *fmt, ...);

}  // namespace Link
