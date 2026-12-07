// =============================================================================
//  TEST RIÊNG SIÊU ÂM HC-SR04 (không cần Pi, không chạy động cơ)
//  Nạp:  NO_PI=1 ./scripts/flash_esp32.sh test_sonar      (hoặc pio run -e test_sonar -t upload)
//  Xem:  pio device monitor -b 115200
//
//  Dùng đúng bảng SONAR_SENSORS trong include/config.h. Mỗi 0,5 s in một bảng:
//    ECHO nghỉ : mức chân ECHO TRƯỚC khi phát TRIG (phải là 0). 1 = kẹt HIGH (dây ECHO/cầu chia sai, cảm biến hỏng)
//    xung lên  : thời gian từ TRIG tới khi ECHO lên (HC-SR04 tốt: ~200-600 µs). "KHÔNG" = cảm biến không trả lời
//    mm        : khoảng cách lần đo cuối ("xa" = không có vang trong 2 m)
//    ok/tổng   : số lần đo có xung ECHO trong 0,5 s vừa rồi
//  Lệnh (gõ rồi Enter): 0..7 = chỉ đo một cảm biến (nhanh hơn, dễ dò dây), a = đo tất cả, p = tạm dừng / chạy tiếp
//                        f = thử chân ECHO có bị hở không (bật điện trở kéo lên / kéo xuống bên trong rồi đọc)
//                        s = dò cặp chân TRIG/ECHO trên các chân trống (khi không biết dây đang cắm chân nào)
//                        h = giữ TẤT CẢ chân TRIG ở 3,3 V liên tục (dừng đo) để đo bằng đồng hồ; h lần nữa = trả lại
// =============================================================================
#include <Arduino.h>

#include "config.h"

namespace {

struct SonarDef {
  uint8_t trig, echo;
  int16_t x_mm, y_mm, yaw_deg;
  uint8_t half_deg;
  uint16_t stop_mm;
};
const SonarDef DEFS[] = {SONAR_SENSORS};
constexpr int N = sizeof(DEFS) / sizeof(DEFS[0]);

constexpr uint32_t RISE_TIMEOUT_US = 10000;   // rộng hơn firmware chính để thấy cảm biến trả lời chậm
constexpr uint32_t WIDTH_TIMEOUT_US = uint32_t(SONAR_MAX_RANGE_MM) * 2000UL / 343UL + 2000UL;

struct Stat {
  int idleHigh = 0;      // số lần ECHO đang HIGH trước khi phát
  int noRise = 0;        // không có xung lên
  int stuck = 0;         // lên nhưng không xuống trong thời gian chờ (không vang / xa)
  int ok = 0, total = 0;
  uint32_t riseUs = 0;   // độ trễ xung lên lần cuối
  int mm = -1;           // -1 chưa có, 0 = xa
};
Stat st[N];
int only = -1;           // -1 = tất cả
bool paused = false;
bool holdTrig = false;   // lệnh h: TRIG = HIGH liên tục cho đồng hồ đo được

// Đo một lần (chặn tối đa ~17 ms)
void measure(int k) {
  const SonarDef &d = DEFS[k];
  Stat &s = st[k];
  s.total++;
  if (digitalRead(d.echo)) {
    s.idleHigh++;
    return;
  }
  digitalWrite(d.trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(d.trig, LOW);
  const uint32_t t0 = micros();
  while (!digitalRead(d.echo)) {
    if (micros() - t0 > RISE_TIMEOUT_US) {
      s.noRise++;
      return;
    }
  }
  const uint32_t t1 = micros();
  s.riseUs = t1 - t0;
  while (digitalRead(d.echo)) {
    if (micros() - t1 > WIDTH_TIMEOUT_US) {
      s.stuck++;
      s.ok++;
      s.mm = 0;
      return;
    }
  }
  const uint32_t w = micros() - t1;
  const uint32_t mm = w * 343UL / 2000UL;
  s.ok++;
  s.mm = mm > SONAR_MAX_RANGE_MM ? 0 : (int)mm;
}

const char *verdict(const Stat &s) {
  if (s.total == 0) return "";
  if (s.idleHigh == s.total) return "ECHO KẸT HIGH: kiểm tra cầu chia (R2+R3 xuống GND), dây ECHO";
  if (s.noRise == s.total) return "KHÔNG TRẢ LỜI: kiểm tra 5V, GND chung, TRIG đúng chân, ECHO qua R1 tới đúng GPIO";
  if (s.noRise + s.idleHigh > 0) return "chập chờn: dây lỏng / thiếu GND chung / nguồn 5V yếu";
  return "OK";
}

void printTable() {
  Serial.printf("\n#  TRIG ECHO  vị trí(mm)  hướng | ECHO nghỉ  xung lên    mm   ok/tổng | kết luận\n");
  for (int k = 0; k < N; k++) {
    if (only >= 0 && k != only) continue;
    const SonarDef &d = DEFS[k];
    Stat &s = st[k];
    char rise[16], mm[12];
    if (s.ok == 0) snprintf(rise, sizeof rise, "KHÔNG");
    else snprintf(rise, sizeof rise, "%lu us", (unsigned long)s.riseUs);
    if (s.mm < 0 || s.ok == 0) snprintf(mm, sizeof mm, "-");
    else if (s.mm == 0) snprintf(mm, sizeof mm, "xa");
    else snprintf(mm, sizeof mm, "%d", s.mm);
    Serial.printf("%d  %4d %4d  (%4d,%4d) %5d° |     %s     %8s  %5s  %3d/%-3d | %s\n", k, d.trig, d.echo, d.x_mm, d.y_mm,
                  d.yaw_deg, s.idleHigh ? "1" : "0", rise, mm, s.ok, s.total, verdict(s));
    const int keepMm = s.mm;
    s = Stat();
    s.mm = keepMm;
  }
}

// Chân ECHO lúc nghỉ: bình thường cầu chia (2 kΩ xuống GND) giữ nó ở 0 dù bật kéo lên trong (~45 kΩ).
//  kéo lên -> 1, kéo xuống -> 0 : chân HỞ (dây ECHO/cầu chia không nối tới GPIO)
//  luôn 1                       : có thứ đang đẩy chân lên cao (cảm biến giữ ECHO HIGH, chạm dây 3,3/5 V)
void floatTest() {
  Serial.println("\n# ECHO  kéo-lên kéo-xuống  kết luận");
  for (int k = 0; k < N; k++) {
    const uint8_t e = DEFS[k].echo;
    if (e >= 34) {   // 34..39 chỉ-vào, không có điện trở kéo trong
      Serial.printf("%d %4d       -        -      (chân chỉ-vào, không thử được)\n", k, e);
      continue;
    }
    int hiCnt = 0, loCnt = 0;
    for (int i = 0; i < 20; i++) {
      pinMode(e, INPUT_PULLUP);
      delayMicroseconds(300);
      hiCnt += digitalRead(e);
      pinMode(e, INPUT_PULLDOWN);
      delayMicroseconds(300);
      loCnt += digitalRead(e);
      delay(5);
    }
    pinMode(e, INPUT);
    const char *v = (hiCnt == 0 && loCnt == 0)   ? "OK (cầu chia giữ ở 0)"
                    : (hiCnt == 20 && loCnt == 0) ? "HỞ: GPIO không nối tới cầu chia / R2-R3 không xuống GND"
                    : (loCnt == 20)               ? "BỊ ĐẨY LÊN CAO: cảm biến giữ ECHO HIGH hoặc chạm dây nguồn"
                                                  : "chập chờn: tiếp xúc kém";
    Serial.printf("%d %4d    %2d/20    %2d/20     %s\n", k, e, hiCnt, loCnt, v);
  }
}

// Lệnh s: thử mọi cặp (TRIG, ECHO) trong các chân chưa dùng; cặp nào có xung ECHO lên sau TRIG là đúng dây.
// Chân thử TRIG chỉ bị lái ra 10 µs; nếu đó thật ra là ECHO (qua R1 1 kΩ) thì dòng < 4 mA, vô hại.
void scanPins() {
  // mọi chân ra được (trừ flash 6-11, UART0 1/3); ECHO thêm các chân chỉ-vào 34/35
  const uint8_t CAND[] = {0, 2, 4, 5, 12, 13, 14, 15, 16, 17, 18, 19, 21, 22, 23, 25, 26, 27, 32, 33};
  const uint8_t ECAND[] = {0, 2, 4, 5, 12, 13, 14, 15, 16, 17, 18, 19, 21, 22, 23, 25, 26, 27, 32, 33, 34, 35};
  Serial.println("\n=== DÒ CHÂN: TRIG -> ECHO (chỉ in cặp có trả lời) ===");
  int found = 0;
  for (uint8_t t : CAND) {
    for (uint8_t e : ECAND) {
      if (t == e) continue;
      int ok = 0;
      uint32_t lat = 0;
      for (int rep = 0; rep < 3; rep++) {
        pinMode(e, INPUT);
        pinMode(t, OUTPUT);
        digitalWrite(t, LOW);
        delay(rep == 0 ? 2 : 40);
        if (digitalRead(e)) continue;
        digitalWrite(t, HIGH);
        delayMicroseconds(10);
        digitalWrite(t, LOW);
        const uint32_t t0 = micros();
        while (!digitalRead(e) && micros() - t0 < 10000) {}
        if (digitalRead(e)) {
          ok++;
          lat = micros() - t0;
          const uint32_t t1 = micros();
          while (digitalRead(e) && micros() - t1 < 40000) {}
        } else if (rep == 0) {
          break;   // lần đầu không trả lời -> bỏ cặp này cho nhanh
        }
      }
      pinMode(t, INPUT);
      if (ok >= 2) {
        Serial.printf("  TRIG G%-2d -> ECHO G%-2d : %d/3 lần, ECHO lên sau %lu us\n", t, e, ok, (unsigned long)lat);
        found++;
      }
    }
  }
  if (!found) Serial.println("  không cặp nào trả lời: cảm biến không có nguồn, hoặc dây không nằm trong các chân trên");
  Serial.println("=== xong ===");
  // trả các chân của bảng cấu hình về như cũ
  for (int k = 0; k < N; k++) {
    pinMode(DEFS[k].trig, OUTPUT);
    digitalWrite(DEFS[k].trig, LOW);
    pinMode(DEFS[k].echo, INPUT);
  }
}

}  // namespace

void setup() {
  Serial.begin(115200);
  pinMode(PIN_MOTOR_EN, OUTPUT);
  digitalWrite(PIN_MOTOR_EN, HIGH);   // tắt A4988
  for (int k = 0; k < N; k++) {
    pinMode(DEFS[k].trig, OUTPUT);
    digitalWrite(DEFS[k].trig, LOW);
    pinMode(DEFS[k].echo, INPUT);
  }
  delay(500);
  Serial.printf("\n=== TEST SIÊU ÂM: %d cảm biến, tầm %d mm ===\n", N, SONAR_MAX_RANGE_MM);
  Serial.println("Lệnh: 0..7 = chỉ đo 1 cảm biến, a = tất cả, p = dừng/chạy");
}

void loop() {
  while (Serial.available()) {
    const char c = Serial.read();
    if (c >= '0' && c < '0' + N) {
      only = c - '0';
      Serial.printf(">> chỉ đo cảm biến #%d\n", only);
    } else if (c == 'a') {
      only = -1;
      Serial.println(">> đo tất cả");
    } else if (c == 'f') {
      floatTest();
      delay(1500);
    } else if (c == 's') {
      scanPins();
      delay(1500);
    } else if (c == 'h') {
      holdTrig = !holdTrig;
      for (int k = 0; k < N; k++) digitalWrite(DEFS[k].trig, holdTrig ? HIGH : LOW);
      Serial.println(holdTrig ? ">> GIỮ TRIG = 3,3 V (đo TRIG-GND tại cảm biến phải ~3,3 V). Gõ h để trả lại"
                              : ">> trả TRIG về bình thường, đo tiếp");
    } else if (c == 'p') {
      paused = !paused;
      Serial.println(paused ? ">> tạm dừng" : ">> chạy tiếp");
    }
  }
  if (holdTrig) {
    static uint32_t lastMsg = 0;
    if (millis() - lastMsg > 3000) {
      lastMsg = millis();
      Serial.println(">> đang GIỮ TRIG = 3,3 V. Gõ h để trả lại");
    }
    return;
  }
  if (paused) return;

  static int cur = 0;
  static uint32_t lastPrint = 0;
  cur = (only >= 0) ? only : (cur + 1) % N;
  measure(cur);
  delay(30);   // chờ tiếng vang cũ tắt trước khi phát cảm biến kế tiếp
  if (millis() - lastPrint >= 500) {
    lastPrint = millis();
    printTable();
  }
}
