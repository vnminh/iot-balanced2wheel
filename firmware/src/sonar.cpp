#include "sonar.h"

#include "config.h"
#include "link.h"

namespace {

struct SonarDef {
  uint8_t trig, echo;
  int16_t x_mm, y_mm, yaw_deg;
  uint8_t half_deg;
  uint16_t stop_mm;
};

#ifdef SONAR_SENSORS
const SonarDef DEFS[] = {SONAR_SENSORS};
constexpr int N = sizeof(DEFS) / sizeof(DEFS[0]);
#else
const SonarDef *DEFS = nullptr;
constexpr int N = 0;
#endif
static_assert(N <= 8, "Toi da 8 cam bien sieu am");

// ECHO HIGH tối đa cho tầm SONAR_MAX_RANGE_MM (âm thanh 343 m/s, đi + về) + 2 ms dự phòng
constexpr uint32_t TIMEOUT_US = uint32_t(SONAR_MAX_RANGE_MM) * 2000UL / 343UL + 2000UL;
constexpr uint32_t GLITCH_US = 100;         // ECHO lên sớm hơn / ngắn hơn mức này sau TRIG = nhiễu
constexpr uint32_t RISE_TIMEOUT_US = 5000;   // HC-SR04 nâng ECHO 0,2-2,3 ms sau TRIG (tuỳ loại); quá 5 ms = không có cảm biến

volatile uint32_t riseUs[N > 0 ? N : 1], fallUs[N > 0 ? N : 1];
volatile bool rose[N > 0 ? N : 1], fell[N > 0 ? N : 1];

uint16_t last[N > 0 ? N : 1];
uint16_t hist[N > 0 ? N : 1][3];
uint32_t lastMs[N > 0 ? N : 1];
uint8_t faults[N > 0 ? N : 1];

enum { IDLE, WAIT } state = IDLE;
int cur = -1;
uint32_t trigUs = 0, endUs = 0, lastGeomMs = 0;

// arg = chỉ số + 1: Arduino-ESP32 3.x gọi hàm KHÔNG truyền arg khi arg == NULL (k = 0 sẽ thành rác -> crash)
void IRAM_ATTR echoIsr(void *arg) {
  const int k = (int)(intptr_t)arg - 1;
  if (k < 0 || k >= N) return;
  const uint32_t now = micros();
  if (digitalRead(DEFS[k].echo)) {
    riseUs[k] = now;
    rose[k] = true;
  } else if (rose[k]) {
    fallUs[k] = now;
    fell[k] = true;
  }
}

// Số đo có vang gần nhất trong 3 lần gần đây (NO_ECHO nếu không có). Không dùng trung vị: vật nằm ở mép chùm làm số
// đo nhảy giữa vật (~12 cm) và tường phía sau (~1 m), trung vị bỏ mất vật -> xe không dừng / dừng rồi đi tiếp.
uint16_t nearest3(const uint16_t *h) {
  using Sonar::FAULT, Sonar::NO_ECHO;
  uint16_t m = NO_ECHO;
  for (int i = 0; i < 3; i++)
    if (h[i] != NO_ECHO && h[i] != FAULT && (m == NO_ECHO || h[i] < m)) m = h[i];
  return m;
}

void finish(int k, uint16_t mm, uint32_t tUs) {
  last[k] = mm;
  lastMs[k] = millis();
  hist[k][0] = hist[k][1];
  hist[k][1] = hist[k][2];
  hist[k][2] = mm;
  Link::SonarReading r{tUs, (uint8_t)k, mm};
  Link::sendFrame(Link::T_SONAR, &r, sizeof r);
}

}  // namespace

namespace Sonar {

int count() { return N; }
uint16_t lastMm(int k) { return (k >= 0 && k < N) ? last[k] : FAULT; }
uint16_t nearestMm(int k) { return (k >= 0 && k < N) ? nearest3(hist[k]) : FAULT; }

void begin() {
  for (int k = 0; k < N; k++) {
    pinMode(DEFS[k].trig, OUTPUT);
    digitalWrite(DEFS[k].trig, LOW);
    pinMode(DEFS[k].echo, INPUT);
    attachInterruptArg(digitalPinToInterrupt(DEFS[k].echo), echoIsr, (void *)(intptr_t)(k + 1), CHANGE);
    last[k] = NO_ECHO;
    hist[k][0] = hist[k][1] = hist[k][2] = NO_ECHO;
    lastMs[k] = 0;
    faults[k] = 0;
  }
  endUs = micros();
  sendGeometry();
}

void sendGeometry() {
  uint8_t buf[4 + 9 * 8];
  buf[0] = 1;   // version
  buf[1] = (uint8_t)N;
  const uint16_t mr = SONAR_MAX_RANGE_MM;
  memcpy(buf + 2, &mr, 2);
  for (int k = 0; k < N; k++) {
    Link::SonarGeomItem it{DEFS[k].x_mm, DEFS[k].y_mm, (int16_t)(DEFS[k].yaw_deg * 100), DEFS[k].half_deg,
                           DEFS[k].stop_mm};
    memcpy(buf + 4 + 9 * k, &it, 9);
  }
  Link::sendFrame(Link::T_SONAR_GEOM, buf, (uint8_t)(4 + 9 * N));
  lastGeomMs = millis();
}

void poll() {
  if (millis() - lastGeomMs >= SONAR_GEOM_PERIOD_MS) sendGeometry();
  if (N == 0) return;
  const uint32_t now = micros();
  if (state == IDLE) {
    if (now - endUs < SONAR_GAP_US) return;
    // Cảm biến kế tiếp. Đang chạy tới / lùi: ưu tiên cảm biến nhìn về hướng đó, cảm biến khác chỉ đo lại khi số đo
    // cũ hơn SONAR_SIDE_MS. Bỏ qua cái còn đang giữ ECHO HIGH từ lần trước (HC-SR04 không vang giữ ~38 ms).
    const float sp = Link::speed();
    const int dir = sp > 0.005f ? 1 : sp < -0.005f ? -1 : 0;
    const uint32_t ms = millis();
    int pick = -1;
    for (int tries = 0; tries < N; tries++) {
      const int k = (cur + 1 + tries) % N;
      const bool front = DEFS[k].yaw_deg > -90 && DEFS[k].yaw_deg < 90;
      const bool wanted = dir == 0 || (dir > 0) == front || ms - lastMs[k] >= SONAR_SIDE_MS;
      if (wanted && !digitalRead(DEFS[k].echo)) {
        pick = k;
        break;
      }
    }
    if (pick < 0) return;
    cur = pick;
    rose[cur] = false;
    fell[cur] = false;
    digitalWrite(DEFS[cur].trig, HIGH);
    delayMicroseconds(10);
    digitalWrite(DEFS[cur].trig, LOW);
    trigUs = micros();
    state = WAIT;
    return;
  }
  // WAIT
  const int k = cur;
  if (fell[k]) {
    const uint32_t w = fallUs[k] - riseUs[k];
    // Gai nhiễu (xuyên âm từ dây TRIG chạy cạnh): HC-SR04 thật nâng ECHO ≥ 150 µs sau TRIG và xung ≥ 117 µs (2 cm).
    // Bỏ qua, chờ xung thật (hết RISE_TIMEOUT_US mà không có thì tính như không trả lời).
    if (riseUs[k] - trigUs < GLITCH_US || w < GLITCH_US) {
      rose[k] = false;
      fell[k] = false;
      return;
    }
    uint32_t mm = w * 343UL / 2000UL;   // µs -> mm (đi + về)
    faults[k] = 0;
    finish(k, (mm > SONAR_MAX_RANGE_MM) ? NO_ECHO : (uint16_t)max<uint32_t>(mm, 20), fallUs[k]);
    state = IDLE;
    endUs = micros();
  } else if (!rose[k] && now - trigUs > RISE_TIMEOUT_US) {
    if (faults[k] < 255) faults[k]++;
    finish(k, faults[k] >= 3 ? FAULT : NO_ECHO, now);   // 3 lần liền không có ECHO mới coi là hỏng
    state = IDLE;
    endUs = now;
  } else if (now - trigUs > TIMEOUT_US) {
    faults[k] = 0;
    finish(k, NO_ECHO, now);   // ECHO vẫn HIGH: vật xa hơn tầm hoặc không có vang
    state = IDLE;
    endUs = now;
  }
}

int blockingSensor(int dir, uint16_t extra_mm) {
  const uint32_t ms = millis();
  for (int k = 0; k < N; k++) {
    const bool front = DEFS[k].yaw_deg > -90 && DEFS[k].yaw_deg < 90;
    if ((dir > 0) != front) continue;
    if (!DEFS[k].stop_mm || ms - lastMs[k] > SONAR_FRESH_MS) continue;
    const uint16_t m = nearest3(hist[k]);
    if (m != NO_ECHO && m < DEFS[k].stop_mm + extra_mm) return k;
  }
  return -1;
}

}  // namespace Sonar
