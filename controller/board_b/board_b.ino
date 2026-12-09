// Board B (điều khiển): joystick qua ADS1115, nút nhấn, màn TFT 1.8" ST7735 (SPI cứng), WebSocket tới robotd trên Pi.
// Sơ đồ chân: ../MACH_DIEU_KHIEN.md mục 10. Giao thức lái: {"type":"drive","v":m/s,"t":m/s} và {"type":"stop"}
// tới ws://PI_HOST:PI_PORT/ws (robotd). v + = tiến, t + = quay phải. robotd tự dừng xe sau 0,4 s không nhận lệnh.
//
// An toàn:
//  - Mở máy ở trạng thái AN TOAN: cần joystick không điều khiển xe.
//  - Bấm nhanh nút joystick (khi cần ở giữa) để chuyển SAN SANG <-> AN TOAN.
//  - Mất WiFi hoặc mất kết nối tới Pi: tự về AN TOAN.
//  - Giữ nút > 1,5 s (cần ở giữa): đo lại tâm joystick.
//  - Chỉ gửi "drive" khi cần lệch khỏi vùng chết. Về giữa thì gửi đúng một lệnh "stop". Không gửi lệnh khi cần ở giữa,
//    để không huỷ lệnh giọng nói hoặc goto đang chạy (robotd coi mọi "drive"/"stop" là lái tay).
#include <ESP8266WiFi.h>
#include <Wire.h>
#include <SPI.h>
#include <Adafruit_ADS1X15.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>

#include "secrets.h"      // WIFI_SSID, WIFI_PASS, PI_HOST, PI_PORT
#include "ws_client.h"
#include "ota_8266.h"     // nạp firmware qua WiFi: ota://iotck-ctrl-b.local
#include "vi_ascii.h"    // viJsonToAscii: bỏ dấu tiếng Việt để vẽ bằng font ASCII

#define FW_VERSION "iotck-ctrl-esp8266-1.1"   // 1.1: nạp qua WiFi (OTA)
#define DEVICE_NAME "iotck-ctrl-b"             // mDNS: iotck-ctrl-b.local

// ----------------------------------------------------------------- chân
#define PIN_SDA 5   // D1 (ADS1115 SDA, đúng như đã đấu)
#define PIN_SCL 4   // D2
#define PIN_SW  0   // D3, nhấn = nối GND
#define TFT_ROTATION 3   // nằm ngang 160x128. Đã thử: 1 bị ngược 180 độ trên mạch này, 3 là chiều đúng
#define TFT_DC  16  // D0, SCL = GPIO14 (D5), SDA = GPIO13 (D7), CS = GND, RST = chân RST

// ------------------------------------------------------------- joystick
#define INVERT_X 0              // 1 = đảo trái/phải (sau khi đã hoán đổi trục như trong loop())
#define INVERT_Y 0              // 1 = đảo tiến/lùi
#define DEADZONE 0.15f          // vùng chết quanh tâm (tỉ lệ nửa hành trình)
#define V_MAX 0.15f             // m/s tiến/lùi ở hết cỡ (robotd còn giới hạn max_speed 0,20)
#define T_MAX 0.08f             // m/s chênh lệch hai bánh khi quay ở hết cỡ (robotd giới hạn max_turn 0,10)
#define ADS_FULL 26400          // 3,3 V ở thang ±4,096 V (GAIN_ONE)
#define JOY_HALF_RANGE 9500     // nửa hành trình mỗi hướng (đơn vị ADS). Đo trên cần này: từ tâm ~16300 tới ~6100 và ~26500
#define LONG_PRESS_MS 1500

// ------------------------------------------------------------- mạng
#define WS_PATH "/ws"
#define WIFI_RETRY_MS 8000
#define WS_RETRY_MS 2500
#define DRIVE_PERIOD_MS 100     // gửi lệnh lái 10 lần/giây

Adafruit_ST7735 tft(-1, TFT_DC, -1);
Adafruit_ADS1115 ads;
WsClient ws;
IPAddress piIp;

// ------------------------------------------------------------- trạng thái
static bool adsOk = false;
static int16_t rawX = ADS_FULL / 2, rawY = ADS_FULL / 2;
static int16_t cenX = ADS_FULL / 2, cenY = ADS_FULL / 2;
static int16_t loX = 0, hiX = ADS_FULL, loY = 0, hiY = ADS_FULL;   // tự mở rộng nếu cần đẩy xa hơn
static float jx = 0, jy = 0;          // -1..1 sau chuẩn hoá + vùng chết
static float cmdV = 0, cmdT = 0;
static bool armed = false;
static bool wasDeflected = false;
static char robotState[16] = "-";
static uint32_t adsBad = 0, adsReads = 0, sent = 0, wsCount = 0;

static bool swDown = false;
static uint32_t swSince = 0;
static bool longDone = false;

static uint32_t lastAds = 0, lastDrive = 0, lastUi = 0, lastLog = 0, lastWifi = 0, lastWs = 0;
static String uiMsg = "";
static uint32_t uiMsgUntil = 0;

// ------------------------------------------------------------- tiện ích
static float norm(int16_t a, int16_t c, int16_t lo, int16_t hi) {
  float x = a >= c ? float(a - c) / max(1, hi - c) : -float(c - a) / max(1, c - lo);
  x = constrain(x, -1.0f, 1.0f);
  const float m = fabsf(x);
  if (m < DEADZONE) return 0;
  const float s = (m - DEADZONE) / (1.0f - DEADZONE);
  return x < 0 ? -s : s;
}

static void setMsg(const char *m, uint32_t ms = 2500) {
  uiMsg = m;
  uiMsgUntil = millis() + ms;
}

static void sendStop() {
  if (ws.connected()) {
    ws.sendText("{\"type\":\"stop\"}");
    sent++;
  }
}

static void setArmed(bool on) {
  if (armed == on) return;
  armed = on;
  if (!on && wasDeflected) sendStop();
  wasDeflected = false;
  Serial.printf("ARM %s\n", on ? "SAN SANG" : "AN TOAN");
}

static bool calibrateCenter() {
  if (!adsOk) return false;
  long sx = 0, sy = 0;
  int n = 0;
  for (int i = 0; i < 16; i++) {
    const int16_t x = ads.readADC_SingleEnded(0), y = ads.readADC_SingleEnded(1);
    if (x < 0 || x > ADS_FULL + 1100 || y < 0 || y > ADS_FULL + 1100) continue;
    sx += x; sy += y; n++;
    delay(8);
  }
  if (n < 8) return false;
  cenX = sx / n;
  cenY = sy / n;
  loX = cenX - JOY_HALF_RANGE;  hiX = cenX + JOY_HALF_RANGE;   // hành trình đo được ~10000 mỗi phía; tự mở rộng nếu đẩy xa hơn
  loY = cenY - JOY_HALF_RANGE;  hiY = cenY + JOY_HALF_RANGE;
  Serial.printf("CAL tam X=%d Y=%d\n", cenX, cenY);
  return true;
}

// ------------------------------------------------------------- nhận từ robotd
// Kết quả giọng nói: robotd phát các sự kiện {"type":"event","msg":"🎤 ..."} tới mọi client web (board B là một client).
//   "🎤 Nghe: “TIẾNG MƯỜI” → Tiến 10 cm"   câu Pi nghe được và lệnh hiểu ra (không có phần sau → "không có lệnh")
//   "🎤 Tiến 10 cm" / "🎤 Xoay trái 90°"      lệnh bắt đầu chạy
//   "🎤 Xong: Xoay trái 90° (đo được 87.4°)" lệnh chạy xong, đo được bao nhiêu
//   "🎤 Bỏ qua lệnh giọng nói: ..." / "🎤 Huỷ ..." / "🎤 Dừng lệnh giọng nói: ..."   bị từ chối hoặc huỷ
// Màn hình chỉ có font ASCII nên vi_ascii.h bỏ dấu tiếng Việt.
static char vHeard[48] = "", vCmd[48] = "", vResult[48] = "", vWarn[48] = "";

static void copyTrunc(char *dst, size_t cap, const char *src, size_t n) {
  if (n >= cap) n = cap - 1;
  memcpy(dst, src, n);
  dst[n] = 0;
}

// thay "from" bằng "to" (to ngắn hơn from) để câu dài vừa một dòng 26 ký tự
static void shorten(char *s, const char *from, const char *to) {
  char *p = strstr(s, from);
  if (!p) return;
  const size_t lf = strlen(from), lt = strlen(to);
  memmove(p + lt, p + lf, strlen(p + lf) + 1);
  memcpy(p, to, lt);
}

static void onVoiceEvent(const char *a) {
  while (*a == ' ') a++;
  if (strncmp(a, "Nghe:", 5) == 0) {
    a += 5;
    while (*a == ' ') a++;
    const char *q1 = strchr(a, '"');
    const char *arrow = strstr(a, "\" > ");
    if (q1 && arrow && arrow > q1) {
      copyTrunc(vHeard, sizeof vHeard, q1 + 1, (size_t)(arrow - q1 - 1));
      copyTrunc(vCmd, sizeof vCmd, arrow + 4, strlen(arrow + 4));
    } else if (q1) {
      const char *q2 = strrchr(a, '"');
      copyTrunc(vHeard, sizeof vHeard, q1 + 1, q2 > q1 ? (size_t)(q2 - q1 - 1) : strlen(q1 + 1));
      strcpy(vCmd, "(khong co lenh)");
    } else {
      copyTrunc(vHeard, sizeof vHeard, a, strlen(a));
      strcpy(vCmd, "(khong co lenh)");
    }
    vResult[0] = 0;       // câu mới: xoá kết quả và cảnh báo của câu trước
    vWarn[0] = 0;
    Serial.printf("VOICE nghe=\"%s\" lenh=\"%s\"\n", vHeard, vCmd);
  } else if (strncmp(a, "Xong:", 5) == 0) {
    copyTrunc(vResult, sizeof vResult, a, strlen(a));
    shorten(vResult, "Xong: ", "OK ");
    shorten(vResult, "(do duoc ", "(");
    Serial.printf("VOICE ket qua=\"%s\"\n", vResult);
  } else if (strncmp(a, "Bo qua", 6) == 0 || strncmp(a, "Huy", 3) == 0 || strncmp(a, "Dung lenh", 9) == 0) {
    copyTrunc(vWarn, sizeof vWarn, a, strlen(a));
    shorten(vWarn, "lenh giong noi: ", "");
    shorten(vWarn, "lenh giong noi", "lenh");
    Serial.printf("VOICE canh bao=\"%s\"\n", vWarn);
  } else if (strncmp(a, "Da dung", 7) == 0) {
    copyTrunc(vResult, sizeof vResult, a, strlen(a));
  } else if (strncmp(a, "Tien ", 5) == 0 || strncmp(a, "Lui ", 4) == 0 || strncmp(a, "Xoay ", 5) == 0) {
    snprintf(vResult, sizeof vResult, "Dang chay: %s", a);
    vWarn[0] = 0;
  }
}

static void onText(const char *msg, size_t, bool) {
  if (strstr(msg, "\"type\":\"event\"")) {
    const char *m = strstr(msg, "\"msg\":\"");
    if (m && memcmp(m + 7, "\xF0\x9F\x8E\xA4", 4) == 0) {   // chỉ nhận sự kiện bắt đầu bằng emoji micro
      char a[110];
      viJsonToAscii(m + 7, a, sizeof a);
      onVoiceEvent(a);
    }
    return;
  }
  if (!strstr(msg, "\"type\":\"state\"")) return;
  const char *r = strstr(msg, "\"robot\":{");
  if (!r) return;
  const char *s = strstr(r, "\"state\":\"");
  if (!s) return;
  s += 9;
  size_t i = 0;
  while (s[i] && s[i] != '"' && i < sizeof(robotState) - 1) { robotState[i] = s[i]; i++; }
  robotState[i] = 0;
}

// ------------------------------------------------------------- màn hình
// Màn nằm ngang 160x128 (TFT_ROTATION). Cột chữ rộng 6 px, dòng cao 12 px (tối đa 26 ký tự).
//   y=2        WiFi / Pi / trạng thái xe
//   y=14..36   dải AN TOAN / SAN SANG (bên trái) và ô joystick 50x50 (bên phải, y=14..64)
//   y=40, 52   v, t và hướng cần (bên trái)
//   y=66..122  khu GIONG NOI: nghe được gì, lệnh hiểu ra, kết quả chạy, cảnh báo
static char uiLast[10][32];   // nội dung từng dòng đã vẽ (để chỉ vẽ lại khi đổi); xoá khi xoá màn hình

static void textLine(int y, const char *txt, uint16_t fg, int cols = 26) {
  char (&last)[10][32] = uiLast;
  const int slot = y / 12;
  char buf[32];
  snprintf(buf, sizeof buf, "%-*.*s", cols, cols, txt);
  if (strcmp(buf, last[slot]) == 0) return;
  strcpy(last[slot], buf);
  tft.setTextColor(fg, ST77XX_BLACK);
  tft.setCursor(2, y);
  tft.print(buf);
}

static void banner(const char *txt, uint16_t bg) {
  static char last[16] = "";
  static uint16_t lastBg = 0;
  if (strcmp(last, txt) == 0 && lastBg == bg) return;
  strncpy(last, txt, sizeof last - 1);
  lastBg = bg;
  tft.fillRect(0, 14, 98, 22, bg);
  tft.setTextSize(2);
  tft.setTextColor(ST77XX_BLACK, bg);
  tft.setCursor(49 - (int)strlen(txt) * 6, 18);
  tft.print(txt);
  tft.setTextSize(1);
}

static void drawUi() {
  const bool wifiOk = WiFi.status() == WL_CONNECTED;
  const bool piOk = ws.connected();
  char b[48];
  snprintf(b, sizeof b, "WiFi %s Pi %s Xe %s", wifiOk ? "OK" : "..", piOk ? "OK" : "..", piOk ? robotState : "-");
  textLine(2, b, (wifiOk && piOk) ? ST77XX_GREEN : ST77XX_YELLOW);

  if (!adsOk) banner("ADS LOI", ST77XX_RED);
  else if (armed) banner("SAN SANG", ST77XX_GREEN);
  else banner("AN TOAN", ST77XX_ORANGE);

  snprintf(b, sizeof b, "v%+.2f t%+.2f", cmdV, cmdT);
  textLine(40, b, ST77XX_WHITE, 16);
  if (millis() < uiMsgUntil) {
    textLine(52, uiMsg.c_str(), ST77XX_CYAN, 16);
  } else {
    const char *dir = jy > 0 ? "TIEN" : (jy < 0 ? "LUI" : "");
    const char *side = jx > 0 ? "PHAI" : (jx < 0 ? "TRAI" : "");
    snprintf(b, sizeof b, "%s %s", dir, side);
    textLine(52, b, ST77XX_YELLOW, 16);
  }

  // khu giọng nói
  textLine(66, "---- GIONG NOI ----", 0x7BEF);
  snprintf(b, sizeof b, "> %s", vHeard);
  textLine(78, vHeard[0] ? b : "(chua nghe gi)", ST77XX_CYAN);
  textLine(90, vCmd, strncmp(vCmd, "(khong", 6) == 0 ? ST77XX_ORANGE : ST77XX_YELLOW);
  textLine(102, vResult, ST77XX_GREEN);
  textLine(114, vWarn, ST77XX_ORANGE);

  // ô joystick 50x50 ở bên phải
  const int bx = 104, by = 14, bs = 50;
  static int px = -1, py = -1;
  static bool boxDrawn = false;
  if (!boxDrawn) {
    tft.drawRect(bx - 1, by - 1, bs + 2, bs + 2, ST77XX_WHITE);
    boxDrawn = true;
  }
  const int cx = bx + bs / 2, cy = by + bs / 2;
  const int nx = cx + (int)(jx * (bs / 2 - 4)), ny = cy - (int)(jy * (bs / 2 - 4));
  const uint16_t col = !armed ? ST77XX_ORANGE : ((jx != 0 || jy != 0) ? ST77XX_YELLOW : ST77XX_GREEN);
  if (nx != px || ny != py) {
    if (px >= 0) tft.fillRect(px - 3, py - 3, 7, 7, ST77XX_BLACK);
    tft.drawFastHLine(bx, cy, bs, 0x4208);
    tft.drawFastVLine(cx, by, bs, 0x4208);
    tft.fillRect(nx - 3, ny - 3, 7, 7, col);
    px = nx; py = ny;
  }
}

// ------------------------------------------------------------- vòng chính
static void handleButton(uint32_t now) {
  const bool down = digitalRead(PIN_SW) == LOW;
  if (down && !swDown) {
    swDown = true;
    swSince = now;
    longDone = false;
  } else if (down && swDown && !longDone && now - swSince > LONG_PRESS_MS) {
    longDone = true;                       // giữ lâu: đo lại tâm
    setArmed(false);
    if (calibrateCenter()) setMsg("Da do lai tam");
    else setMsg("Do tam that bai");
  } else if (!down && swDown) {
    swDown = false;
    if (!longDone && now - swSince > 30) { // bấm nhanh: DỪNG KHẨN + bật/tắt SAN SANG
      // Bấm nút LUÔN gửi một lệnh dừng (kể cả khi đang AN TOAN): robotd coi "stop" là lái tay nên huỷ cả lệnh giọng nói
      // và goto đang chạy rồi dừng xe. Giọng nói "dừng" không đáng tin (đo thực), nút này là đường dừng chắc chắn.
      const bool stopSent = ws.connected();
      if (stopSent) sendStop();
      if (armed) {
        setArmed(false);
        setMsg(stopSent ? "DUNG - AN TOAN" : "AN TOAN");
      } else if (!adsOk) {
        setMsg(stopSent ? "DUNG - ADS loi" : "ADS loi");
      } else if (!stopSent) {
        setMsg("Chua noi Pi");
      } else if (jx != 0 || jy != 0) {
        setMsg("DUNG, can lech");
      } else {
        setArmed(true);
        setMsg("DUNG - SAN SANG", 1500);
      }
    }
  }
}

// nạp qua WiFi: loop() bị chặn vài giây -> dừng xe trước, báo trên màn hình
static void otaStarted() {
  setArmed(false);
  sendStop();
  textLine(2, "NAP FIRMWARE QUA WIFI...", ST77XX_MAGENTA);
  textLine(52, "DANG NAP...", ST77XX_MAGENTA, 16);
}
static void otaFailed() { setMsg("Nap loi: chay ban cu", 5000); }

void setup() {
  Serial.begin(115200);
  delay(200);
  // ESP8266 tự lưu WiFi vào flash và tự vào lại WiFi cũ ngay khi khởi động (trước cả WiFi.begin() bên dưới);
  // đang nối rồi thì WiFi.begin() với WiFi mới KHÔNG chuyển mạng. Chỉ dùng WiFi trong secrets.h:
  WiFi.persistent(false);
  WiFi.setAutoConnect(false);
  WiFi.disconnect();
  Serial.println();
  Serial.printf("BOARD_B start %s\n", FW_VERSION);
  pinMode(PIN_SW, INPUT_PULLUP);

  tft.initR(INITR_BLACKTAB);
  tft.setRotation(TFT_ROTATION);
  tft.fillScreen(ST77XX_BLACK);
  tft.setTextSize(1);
  textLine(2, "BO DIEU KHIEN XE", ST77XX_WHITE);
  textLine(26, "Giu can o giua...", ST77XX_YELLOW);

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);
  adsOk = ads.begin(0x48, &Wire);
  Serial.printf("ADS1115: %s\n", adsOk ? "OK" : "KHONG KET NOI");
  if (adsOk) {
    ads.setGain(GAIN_ONE);
    ads.setDataRate(RATE_ADS1115_250SPS);
    delay(300);
    if (!calibrateCenter()) Serial.println("CAL that bai, dung tam mac dinh");
  }

  piIp.fromString(PI_HOST);
  ws.onText(onText);
  WiFi.mode(WIFI_STA);
  // Bật lại DHCP: vùng cấu hình SDK ở cuối flash (esptool không ghi đè) có thể còn IP tĩnh của firmware cũ
  // -> board "có IP" sai mạng, gateway trống, không ai tới được. IP do WiFi (hotspot / router) cấp.
  WiFi.config(IPAddress(0, 0, 0, 0), IPAddress(0, 0, 0, 0), IPAddress(0, 0, 0, 0));
  WiFi.setSleepMode(WIFI_NONE_SLEEP);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  lastWifi = millis();
  otaBegin(DEVICE_NAME, FW_VERSION, otaStarted, otaFailed);
  tft.fillScreen(ST77XX_BLACK);
  memset(uiLast, 0, sizeof uiLast);   // màn đã xoá: buộc vẽ lại mọi dòng (kể cả tiêu đề)
}

void loop() {
  otaPoll();
  const uint32_t now = millis();

  // ---- joystick (20 Hz)
  if (now - lastAds >= 50) {
    lastAds = now;
    if (adsOk) {
      const int16_t x = ads.readADC_SingleEnded(0), y = ads.readADC_SingleEnded(1);
      adsReads++;
      if (x < -200 || y < -200 || x > ADS_FULL + 1100 || y > ADS_FULL + 1100) {
        adsBad++;                          // giá trị vô lý (lỗi I2C): giữ giá trị cũ
      } else {
        rawX = x; rawY = y;
        loX = min(loX, x); hiX = max(hiX, x);
        loY = min(loY, y); hiY = max(hiY, y);
      }
    } else if (now % 2000 < 60) {
      adsOk = ads.begin(0x48, &Wire);
      if (adsOk) { ads.setGain(GAIN_ONE); ads.setDataRate(RATE_ADS1115_250SPS); }
    }
    // Đã kiểm tra trên cần thật: trục A0 (rawX) là TIẾN/LÙI (A0 tăng = lùi), trục A1 (rawY) là TRÁI/PHẢI (A1 tăng = trái).
    const float n0 = norm(rawX, cenX, loX, hiX);
    const float n1 = norm(rawY, cenY, loY, hiY);
    jy = -n0 * (INVERT_Y ? -1 : 1);   // + = tiến
    jx = -n1 * (INVERT_X ? -1 : 1);   // + = phải
  }

  handleButton(now);

  // ---- WiFi và WebSocket (không chặn lâu)
  const bool wifiOk = WiFi.status() == WL_CONNECTED;
  if (!wifiOk) {
    if (now - lastWifi > WIFI_RETRY_MS) {
      lastWifi = now;
      WiFi.disconnect();
      WiFi.begin(WIFI_SSID, WIFI_PASS);
    }
  } else if (!ws.connected() && now - lastWs > WS_RETRY_MS) {
    lastWs = now;
    char host[24];
    snprintf(host, sizeof host, "%s", PI_HOST);
    if (ws.connect(piIp, PI_PORT, host, WS_PATH)) {
      wsCount++;
      Serial.println("WS: da noi robotd");
    }
  }
  ws.poll();
  if (armed && !ws.connected()) {
    setArmed(false);
    setMsg("Mat ket noi", 4000);
  }

  // ---- gửi lệnh lái (10 Hz)
  cmdV = armed ? jy * V_MAX : 0;
  cmdT = armed ? jx * T_MAX : 0;
  if (now - lastDrive >= DRIVE_PERIOD_MS) {
    lastDrive = now;
    const bool deflected = armed && (jx != 0 || jy != 0);
    if (deflected && ws.connected()) {
      char m[64];
      snprintf(m, sizeof m, "{\"type\":\"drive\",\"v\":%.3f,\"t\":%.3f}", cmdV, cmdT);
      ws.sendText(m);
      sent++;
      wasDeflected = true;
    } else if (wasDeflected) {
      sendStop();                          // vừa thả cần: một lệnh dừng
      wasDeflected = false;
    }
  }

  // ---- màn hình (chỉ vẽ phần đổi, tối đa 10 lần/giây)
  if (now - lastUi >= 100) {
    lastUi = now;
    drawUi();
  }

  // ---- nhật ký 1 Hz
  if (now - lastLog >= 1000) {
    lastLog = now;
    Serial.printf("B up=%lus wifi=%s ws=%s armed=%d raw=(%d,%d) cen=(%d,%d) j=(%+.2f,%+.2f) v=%+.3f t=%+.3f xe=%s ads=%lu bad=%lu sent=%lu heap=%u\n",
                  (unsigned long)(now / 1000), wifiOk ? "OK" : "chua", ws.connected() ? "OK" : "chua", armed, rawX, rawY, cenX, cenY, jx, jy,
                  cmdV, cmdT, robotState, (unsigned long)adsReads, (unsigned long)adsBad, (unsigned long)sent,
                  (unsigned)ESP.getFreeHeap());
  }
}
