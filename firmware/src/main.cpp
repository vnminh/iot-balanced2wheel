// =============================================================================
//  XE CÂN BẰNG 2 BÁNH CHO SLAM 2D TRẦN NHÀ - ESP32 + MPU-6050 + 2x A4988 + 2x Step 42
//
//   lệnh Pi (VEL) ─► [làm mượt] ─► v_đặt ─► [PI tốc độ] ─► góc đặt ─► [PID góc] ─► gia tốc ─► ∫ ─► tốc độ bánh
//                       └─► t (quay) ─────────────────────────────────────────── cộng vi sai ─┘
//
//  Mỗi 2 chu kỳ (200 Hz) gửi sang Pi: mẫu IMU thô + tổng số bước 2 bánh + góc chúi.
//  Siêu âm (sonar.cpp): mỗi số đo một khung SONAR; vật sát phía trước chặn lệnh TIẾN, sát phía sau chặn lệnh LÙI
//  ngay tại đây (vẫn cho xoay), không phụ thuộc Pi.
//  Số bước là số bước RA LỆNH (không encoder): Pi dùng làm odometry bánh xe cho SLAM 2D,
//  còn trượt bước / kẹt bánh thì SLAM phát hiện bằng ảnh trần (pi/slam).
//
//  Vận hành:
//   - Bật nguồn: ĐỂ XE NẰM YÊN ~2 s để hiệu chỉnh gyro (LED sáng).
//   - Dựng xe thẳng (±5°) giữ 0.5 s -> tự cân bằng (LED sáng liên tục).
//   - Ngã > 45° -> tắt động cơ, chờ dựng lại (LED chớp).
// =============================================================================
#include <Arduino.h>
#include <Wire.h>
#include "config.h"
#include "imu.h"
#include "link.h"
#include "params.h"
#include "sonar.h"
#include "steppers.h"

enum State : uint8_t { CALIBRATING = 0, WAITING = 1, BALANCING = 2 };
State state = CALIBRATING;

MPU6050 imu;

float angle = 0;          // góc nghiêng đã lọc (độ), + = chúi tới
bool angleValid = false;
float gyroRate = 0;       // độ/s
float targetAngle = 0;
float wheelSpeed = 0;     // m/s đang ra lệnh (thành phần tiến)
float speedFilt = 0;
float angleInt = 0;
float speedInt = 0;
float wheelAccel = 0;
uint32_t uprightSince = 0;
uint16_t i2cErrors = 0;
uint16_t telemSeq = 0;
uint8_t telemDiv = 0;
// Bộ điều khiển chạm giới hạn (gia tốc / tốc độ / tốc độ bước) kể từ lần gửi trước.
// Lúc đó động cơ bước dễ TRƯỢT BƯỚC: số bước đã ra lệnh không còn đúng quãng đường bánh lăn,
// Pi (slam_node) tăng nhiễu odometry bánh khi thấy cờ này.
bool satLatch = false;
int sonarBlock = -1;      // cảm biến đang chặn lệnh tiến / lùi (-1 = không)
int sonarBlockDir = 0;    // chiều đang bị chặn (+1 tới, -1 lùi)
uint32_t sonarClearSince = 0;
// Góc cân bằng thật (độ, so với offset Params::P.off) tự học: phần tích phân tốc độ khi xe đã bám lệnh ổn định.
// Đổi lệnh / dừng khẩn thì tích phân đặt lại về đây (không về 0).
float trimDeg = 0;

constexpr float STEP_SPEED_LIMIT = MAX_STEP_RATE / STEPS_PER_METER;
constexpr float SPEED_LIMIT = MAX_SPEED_MPS < STEP_SPEED_LIMIT ? MAX_SPEED_MPS : STEP_SPEED_LIMIT;
constexpr float G = 9.81f;

static inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

inline float speedIntAtTrim() { return Params::P.ksi > 0 ? trimDeg / Params::P.ksi : 0; }

// Lọc chặn (notch) lệnh gia tốc quanh cộng hưởng động cơ bước + khung (xem NOTCH_HZ). Biquad RBJ, tính hệ số một lần.
struct Notch {
  float b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0;
  float x1 = 0, x2 = 0, y1 = 0, y2 = 0;
  void design(float f0, float q, float fs) {
    if (f0 <= 0 || q <= 0) return;   // tắt: y = x
    const float w0 = 2 * PI * f0 / fs, c = cosf(w0), al = sinf(w0) / (2 * q), a0 = 1 + al;
    b0 = 1 / a0, b1 = -2 * c / a0, b2 = 1 / a0, a1 = -2 * c / a0, a2 = (1 - al) / a0;
  }
  void reset() { x1 = x2 = y1 = y2 = 0; }
  float step(float x) {
    const float y = b0 * x + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2;
    x2 = x1, x1 = x, y2 = y1, y1 = y;
    return y;
  }
} accelNotch;

void resetController() {
  targetAngle = 0;
  wheelSpeed = 0;
  speedFilt = 0;
  angleInt = 0;
  speedInt = speedIntAtTrim();
  wheelAccel = 0;
  accelNotch.reset();
}

void stopMotors(const char *why) {
  Steppers::enable(false);
  resetController();
  // Xoá lệnh ở ESP32 VÀ báo Pi: Pi giữ lệnh hiện hành và gửi lại 10 lần/giây,
  // không báo thì xe vừa dựng lên sẽ chạy tiếp theo lệnh cũ.
  Link::clear();
  Link::sendText("ST:%s", why);
}

void sendTelemetry(uint32_t tUs) {
  if (++telemDiv < TELEM_DIV) return;
  telemDiv = 0;
  const int16_t *r = imu.lastRaw();
  Link::ImuPacket p;
  p.t_us = tUs;
  for (int i = 0; i < 3; i++) {
    p.acc[i] = r[i];
    p.gyro[i] = (int16_t)clampf(lroundf(r[i + 4] - imu.gyroBiasLsb(i)), -32768, 32767);
  }
  p.steps[0] = Steppers::position(Steppers::LEFT);
  p.steps[1] = Steppers::position(Steppers::RIGHT);
  p.state = state;
  p.flags = (Link::alive() ? 1 : 0) | (Steppers::isEnabled() ? 2 : 0) | (satLatch ? 4 : 0);
  satLatch = false;
  p.seq = telemSeq++;
  p.pitch = (angle - Params::P.off) * DEG_TO_RAD;
  Link::sendImu(p);
}

// ----------------------------- VÒNG ĐIỀU KHIỂN ------------------------------
void controlStep(float dt) {
  float acc[3], gyr[3];
  if (!imu.read(acc, gyr)) {
    ++i2cErrors;
    if (i2cErrors == LOOP_HZ / 50 && state == BALANCING) {  // mất 20 ms dữ liệu
      stopMotors("IMU_ERROR");
      state = WAITING;
    }
    if (i2cErrors % (LOOP_HZ / 2) == 0) {
      bool ok = imu.begin(Wire, MPU_ADDR);
      Link::log("Khoi tao lai MPU: %s", ok ? "OK" : "that bai");
      if (ok) angleValid = false, uprightSince = 0;
    }
    return;
  }
  i2cErrors = 0;
  const uint32_t tSample = micros();

  // --- Góc nghiêng: bộ lọc bù ---
  float accAngle = IMU_ACC_SIGN * atan2f(-acc[IMU_FWD_AXIS], acc[IMU_UP_AXIS]) * RAD_TO_DEG;
#if ACC_COMPENSATION
  accAngle += atanf(wheelAccel / G) * RAD_TO_DEG;
#endif
  gyroRate = IMU_GYRO_SIGN * gyr[IMU_GYRO_AXIS];
  if (!angleValid) {
    angle = accAngle;
    angleValid = true;
  }
  const float alpha = Params::P.tau / (Params::P.tau + dt);
  angle = alpha * (angle + gyroRate * dt) + (1.0f - alpha) * accAngle;
  float tilt = angle - Params::P.off;
  // Tham số đổi lúc chạy (Params): thiết kế lại notch; đổi Ksi thì quy đổi tích phân để Ksi·speedInt không nhảy
  if (Params::notchDirty) {
    Params::notchDirty = false;
    accelNotch = Notch();
    accelNotch.design(Params::P.notch, Params::P.nq, LOOP_HZ);
  }
  static float lastKsi = Params::P.ksi;
  if (Params::P.ksi != lastKsi) {
    if (Params::P.ksi > 0 && lastKsi > 0) speedInt *= lastKsi / Params::P.ksi;
    lastKsi = Params::P.ksi;
  }
  Params::serviceSave(state == BALANCING);

  Link::update(dt);

  if (state == WAITING) {
    if (fabsf(tilt) < START_ANGLE_DEG) {
      if (uprightSince == 0) uprightSince = millis();
      if (millis() - uprightSince > START_HOLD_MS) {
        resetController();
        Link::clear();
        Steppers::enable(true);
        state = BALANCING;
        Link::sendText("ST:BALANCING");
      }
    } else {
      uprightSince = 0;
    }
    sendTelemetry(tSample);
    return;
  }

  if (fabsf(tilt) > FALL_ANGLE_DEG) {
    stopMotors("FALLEN");
    state = WAITING;
    uprightSince = 0;
    sendTelemetry(tSample);
    return;
  }

  // --- Lệnh từ Pi ---
  // speedInt·SPEED_KI = trim + phần giữ vị trí (quãng đã trôi so với điểm giữ). Đổi lệnh đáng kể thì đặt về trim
  // (bỏ phần vị trí), nếu không dừng lại xe sẽ chạy ngược về điểm xuất phát.
  if (Link::consumeTargetChanged()) speedInt = speedIntAtTrim();
  float cmdSpeed = Link::speed();
  // Dừng khẩn bằng siêu âm: cảm biến trước chặn chiều TIẾN, cảm biến sau chặn chiều LÙI (vẫn cho xoay tại chỗ).
  // Đã chặn thì giữ tới khi vật xa hơn ngưỡng + SONAR_RELEASE_MM liên tục SONAR_RELEASE_MS: không thì xe dừng, trôi
  // lùi vài cm (giữ vị trí), số đo vừa qua ngưỡng -> chạy -> lại dừng, lắc lư mãi sát vật.
  const int dir = cmdSpeed > 0 ? 1 : cmdSpeed < 0 ? -1 : 0;
  int blk = dir ? Sonar::blockingSensor(dir) : -1;
  if (blk >= 0) {
    sonarClearSince = 0;
  } else if (sonarBlock >= 0 && dir == sonarBlockDir) {
    const int hold = Sonar::blockingSensor(dir, SONAR_RELEASE_MM);
    if (hold >= 0) {
      blk = hold;
      sonarClearSince = 0;
    } else {
      if (sonarClearSince == 0) sonarClearSince = millis() | 1;   // | 1: 0 nghĩa là "chưa đếm"
      if (millis() - sonarClearSince < SONAR_RELEASE_MS) blk = sonarBlock;
    }
  }
  if ((blk >= 0) != (sonarBlock >= 0)) {
    speedInt = speedIntAtTrim();   // đổi đích tốc độ đột ngột: đặt lại tích phân như khi đổi lệnh
    if (blk >= 0) Link::sendText("SONAR:STOP %d %u", blk, Sonar::nearestMm(blk));
    else Link::sendText("SONAR:CLEAR");
  }
  sonarBlock = blk;
  sonarBlockDir = blk >= 0 ? dir : 0;
  if (blk >= 0) cmdSpeed = 0;
  const float cmdTurn = Link::turn();

  // --- Vòng ngoài: PI tốc độ -> góc đặt ---
  speedFilt += (wheelSpeed - speedFilt) * (dt / (SPEED_FILTER_TAU + dt));
  float speedErr = cmdSpeed - speedFilt;
  const float KSP = Params::P.ksp, KSI = Params::P.ksi;
  if (KSI > 0) {
    speedInt += speedErr * dt;
    const float lim = MAX_TILT_TARGET / KSI;
    speedInt = clampf(speedInt, -lim, lim);
  }
  targetAngle = clampf(KSP * speedErr + KSI * speedInt, -MAX_TILT_TARGET, MAX_TILT_TARGET);
  // Học trim khi đã bám lệnh (không đang tăng/giảm tốc): lúc đó phần tích phân chính là góc cân bằng thật
  if (fabsf(speedErr) < 0.02f && fabsf(Link::speed() - Link::target()) < 0.01f && fabsf(cmdSpeed - Link::speed()) < 1e-4f)
    trimDeg = clampf(trimDeg + (KSI * speedInt - trimDeg) * (dt / TRIM_TAU_S), -TRIM_MAX_DEG, TRIM_MAX_DEG);

  // --- Vòng trong: PID góc -> gia tốc bánh ---
  float err = (tilt - targetAngle) * DEG_TO_RAD;
  if (ANGLE_KI > 0) {
    angleInt += err * dt;
    const float lim = MAX_ACCEL_MPS2 / ANGLE_KI;
    angleInt = clampf(angleInt, -lim, lim);
  }
  float accel = Params::P.kp * err + ANGLE_KI * angleInt + Params::P.kd * gyroRate * DEG_TO_RAD;
  accel = accelNotch.step(accel);
  if (fabsf(accel) >= MAX_ACCEL_MPS2) satLatch = true;
  accel = clampf(accel, -MAX_ACCEL_MPS2, MAX_ACCEL_MPS2);

  float prevSpeed = wheelSpeed;
  wheelSpeed = clampf(wheelSpeed + accel * dt, -SPEED_LIMIT, SPEED_LIMIT);
  if (fabsf(wheelSpeed) >= SPEED_LIMIT) satLatch = true;
  wheelAccel = (wheelSpeed - prevSpeed) / dt;

  // Quay = vi sai cộng SAU vòng cân bằng (quay quanh trục đứng không ảnh
  // hưởng cân bằng chúi). Thu nhỏ cùng tỉ lệ nếu vượt để giữ đúng hướng.
  float sps = wheelSpeed * STEPS_PER_METER;
  float dps = cmdTurn * STEPS_PER_METER;
  const float peak = fabsf(sps) + fabsf(dps);
  if (peak > MAX_STEP_RATE) {
    satLatch = true;
    const float k = MAX_STEP_RATE / peak;
    sps *= k;
    dps *= k;
  }
  Steppers::setSpeed(Steppers::LEFT, sps + dps);
  Steppers::setSpeed(Steppers::RIGHT, sps - dps);

  sendTelemetry(tSample);
}

void updateLed() {
  bool on = (state == WAITING) ? (millis() % 1000) < 100 : true;
  digitalWrite(PIN_LED, on);
}

#if DEBUG_LOG
void printLog() {
  static uint32_t last = 0;
  if (millis() - last < 50) return;
  last = millis();
  Serial.printf("goc:%.2f dat:%.2f v_cm:%.1f lenh_cm:%.1f\n", angle - Params::P.off, targetAngle,
                wheelSpeed * 100, Link::speed() * 100);
}
#endif

void setup() {
  Params::begin();   // tham số đã lưu trong flash (nếu có); notch thiết kế ở vòng đầu
#if LINK_UART != 0
  Serial.setTxBufferSize(1024);
  Serial.begin(115200);
#endif
  pinMode(PIN_LED, OUTPUT);
  Steppers::begin();  // EN = HIGH -> động cơ tắt
  Link::begin();
  Sonar::begin();
  delay(300);
  Link::log("%s: xe can bang + SLAM 2D | %.2f m/s, %.1f m/s2 | UART%d RX=%d TX=%d @%d | IMU %d Hz | sieu am %d", FW_VERSION,
            SPEED_LIMIT, MAX_ACCEL_MPS2, LINK_UART, PIN_LINK_RX, PIN_LINK_TX, LINK_BAUD, LOOP_HZ / TELEM_DIV,
            Sonar::count());

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(400000);
  while (!imu.begin(Wire, MPU_ADDR)) {
    // Quét bus I2C để biết là mất dây hay sai địa chỉ
    char found[64] = "";
    for (uint8_t a = 1; a < 127; a++) {
      Wire.beginTransmission(a);
      if (Wire.endTransmission() == 0 && strlen(found) < 58) sprintf(found + strlen(found), " %02X", a);
    }
    Link::sendText("ST:IMU_ERROR");
    Link::log("Khong thay MPU-6050 (0x%02X). I2C SDA=%d SCL=%d thay:%s", MPU_ADDR, PIN_I2C_SDA, PIN_I2C_SCL,
              found[0] ? found : " (khong co thiet bi nao)");
    digitalWrite(PIN_LED, !digitalRead(PIN_LED));
    Link::poll();
    Sonar::poll();
    delay(1000);
  }

  Link::log("Hieu chinh gyro - DE XE NAM YEN...");
  digitalWrite(PIN_LED, HIGH);
  // Bias gyro sai (xe đang bị cầm / xoay lúc đo) làm góc lệch bias × COMP_TAU mãi: chờ tới khi xe nằm yên thật
  // (tối đa ~1 phút), không chấp nhận lần đo đang động.
  for (int tries = 0; !imu.calibrateGyro(1000); tries++) {
    Link::sendText("GYRO:MOVING %d", tries + 1);   // hiện trên web: để xe nằm yên
    if (tries >= 30) {
      Link::sendText("GYRO:CAL_FAILED");
      break;
    }
  }

  state = WAITING;
  Link::sendText("ST:READY");
  Params::report();
}

void loop() {
  Link::poll();
  Sonar::poll();
  if (Link::consumeInfoRequest()) Sonar::sendGeometry();

  constexpr uint32_t PERIOD_US = 1000000UL / LOOP_HZ;
  static uint32_t lastUs = micros();
  static uint32_t nextUs = lastUs + PERIOD_US;
  uint32_t now = micros();
  if ((int32_t)(now - nextUs) >= 0) {
    float dt = (now - lastUs) * 1e-6f;
    if (dt > 0.05f) dt = 0.05f;
    lastUs = now;
    nextUs += PERIOD_US;
    if ((int32_t)(now - nextUs) >= 0) nextUs = now + PERIOD_US;
    controlStep(dt);
#if DEBUG_LOG
    printLog();
#endif
  }

  static uint32_t lastInfo = 0;  // nhắc lại trạng thái mỗi 2 s (Pi mới mở cổng cũng biết)
  if (millis() - lastInfo > 2000) {
    lastInfo = millis();
    static const char *NAMES[] = {"CALIBRATING", "WAITING", "BALANCING"};
    Link::sendText("HB:%s", NAMES[state]);
  }
  updateLed();
}
