// Board A (micro): INMP441 -> I2S -> PCM16 16 kHz mono -> WebSocket -> Pi (Speech-control, ws://PI_HOST:8765/audio).
// Giao thức khớp WsAudioSource trong realtime_asr_streaming.py:
//   mở kết nối: text {"type":"hello","device":...,"rate":16000,"format":"s16le","channels":1,"frame_ms":20,...}
//   rồi mỗi 20 ms một khung NHỊ PHÂN 320 mẫu int16 little-endian (640 byte); mỗi 5 s một tin text {"type":"stat",...}.
//
// Dây (ESP8266, chân I2S cố định): INMP441 SCK -> D7 (GPIO13), WS -> D5 (GPIO14), SD -> D6 (GPIO12), VDD -> 3V3, GND, L/R -> GND.
// ESP8266 thu 32 kHz (BCLK 1,024 MHz, mic chạy ổn) rồi lấy trung bình từng cặp mẫu xuống 16 kHz, như esp8266_mic cũ.
// Mic nằm ở một trong hai từ của khung I2S (trên các board này là từ TRÁI, từ kia là nhiễu đầy thang ~19000):
// lúc khởi động firmware đo cả hai và chọn từ có rms nhỏ hơn, nên không phụ thuộc cách nối chân L/R.
//
// Đèn LED trên board (board A có thể chạy không có USB nên LED là cách xem trạng thái):
//   chớp nhanh (4 lần/giây) = chưa có WiFi; chớp chậm (1 lần/giây) = có WiFi, chưa nối Pi; sáng liên tục = đang gửi âm thanh.
#include <ESP8266WiFi.h>
#include <I2S.h>

#include "secrets.h"      // WIFI_SSID, WIFI_PASS, PI_HOST, PI_PORT, PI_PATH
#include "ws_client.h"
#include "ota_8266.h"     // nạp firmware qua WiFi: ota://iotck-mic-a.local

#define FW_VERSION "iotck-mic-esp8266-1.1"   // 1.1: nạp qua WiFi (OTA)
#define DEVICE_NAME "iotck-mic-a"
#define SOFTWARE_GAIN 0.5f       // nửa mức (-6 dB): đo thực 2026-11-29 nói sát micro chạm 0 dBFS (vỡ tiếng). Pi còn có --gain
#define CAPTURE_RATE 32000
#define OUT_RATE 16000
#define FRAME_MS 40              // 1280 byte: vừa một gói TCP, giảm một nửa số gói so với 20 ms (đường WiFi hay mất gói)
#define RECONNECT_MS 2500
#define STAT_PERIOD_MS 5000
#define HPF_R 0.995f             // lọc thông cao một cực: ~13 Hz ở 16 kHz, bỏ thành phần một chiều của mic

static const int FRAME = OUT_RATE * FRAME_MS / 1000;   // 320 mẫu = 640 byte
static int16_t pcm[FRAME];

static WsClient ws;
static IPAddress piIp;
static bool useRight = false;
static float hpX = 0, hpY = 0;
static uint32_t lastTry = 0, lastStat = 0, sent = 0, dropped = 0, connects = 0;
static double sumSq = 0;
static uint32_t sumN = 0;
static float peakDb = -120;

static void led(bool on) { digitalWrite(LED_BUILTIN, on ? LOW : HIGH); }   // LED nối nguồn dương: LOW = sáng

// Đo rms (đã bỏ thành phần một chiều) của từ trái và từ phải, chọn từ yên tĩnh hơn.
static void detectChannel() {
  double sl = 0, sl2 = 0, sr = 0, sr2 = 0;
  const int skip = 3000, n = 5000;
  for (int i = 0; i < skip + n; i++) {
    int16_t l, r;
    i2s_read_sample(&l, &r, true);
    if (i < skip) continue;
    sl += l; sl2 += (double)l * l;
    sr += r; sr2 += (double)r * r;
  }
  const double ml = sl / n, mr = sr / n;
  const double rl = sqrt(max(0.0, sl2 / n - ml * ml)), rr = sqrt(max(0.0, sr2 / n - mr * mr));
  useRight = rr < rl;
  Serial.printf("MIC rms trai=%.0f phai=%.0f -> dung kenh %s\n", rl, rr, useRight ? "PHAI" : "TRAI");
}

static void ensureConnection(uint32_t now) {
  if (ws.connected() || WiFi.status() != WL_CONNECTED || now - lastTry < RECONNECT_MS) return;
  lastTry = now;
  Serial.printf("Noi ws://%s:%d%s ...\n", PI_HOST, PI_PORT, PI_PATH);
  if (!ws.connect(piIp, PI_PORT, PI_HOST, PI_PATH)) {
    Serial.println("Noi that bai");
    return;
  }
  char hello[200];
  snprintf(hello, sizeof hello,
           "{\"type\":\"hello\",\"device\":\"%s\",\"fw\":\"%s\",\"rate\":%d,\"format\":\"s16le\",\"channels\":1,"
           "\"frame_ms\":%d,\"mic_shift\":0}",
           DEVICE_NAME, FW_VERSION, OUT_RATE, FRAME_MS);
  ws.sendText(hello);
  connects++;
  Serial.println("Da noi Pi, dang gui am thanh");
}

static void sendStat() {
  const float db = sumN ? 10.0f * log10f(float(sumSq / sumN) + 1e-12f) : -120.0f;
  Serial.printf("muc am TB %.1f dBFS, dinh %.1f dBFS, RSSI %d, gui %lu, bo %lu, ws=%s, heap=%u\n", db, peakDb, WiFi.RSSI(),
                (unsigned long)sent, (unsigned long)dropped, ws.connected() ? "OK" : "chua", (unsigned)ESP.getFreeHeap());
  if (ws.connected()) {
    char s[200];
    snprintf(s, sizeof s,
             "{\"type\":\"stat\",\"rssi\":%d,\"sent\":%lu,\"dropped\":%lu,\"level_dbfs\":%.1f,\"peak_dbfs\":%.1f,\"uptime_s\":%lu}",
             WiFi.RSSI(), (unsigned long)sent, (unsigned long)dropped, db, peakDb, (unsigned long)(millis() / 1000));
    ws.sendText(s);
  }
  sumSq = 0;
  sumN = 0;
  peakDb = -120;
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_BUILTIN, OUTPUT);
  // ESP8266 tự lưu WiFi vào flash và tự vào lại WiFi cũ ngay khi khởi động (trước cả WiFi.begin() bên dưới);
  // đang nối rồi thì WiFi.begin() với WiFi mới KHÔNG chuyển mạng. Chỉ dùng WiFi trong secrets.h:
  WiFi.persistent(false);
  WiFi.setAutoConnect(false);
  WiFi.disconnect();
  led(false);
  delay(200);
  Serial.printf("\n%s: INMP441 I2S %d Hz -> %d Hz, khung %d ms -> ws://%s:%d%s\n", FW_VERSION, CAPTURE_RATE, OUT_RATE, FRAME_MS,
                PI_HOST, PI_PORT, PI_PATH);
  if (!i2s_rxtx_begin(true, false)) {          // GPIO13 BCK, GPIO14 WS, GPIO12 DATA; ESP8266 là master
    Serial.println("LOI: i2s_rxtx_begin that bai");
    while (true) { led(true); delay(100); led(false); delay(100); }
  }
  i2s_set_rate(CAPTURE_RATE);
  detectChannel();

  piIp.fromString(PI_HOST);
  WiFi.mode(WIFI_STA);
  // Bật lại DHCP: vùng cấu hình SDK ở cuối flash (esptool không ghi đè) có thể còn IP tĩnh của firmware cũ
  // -> board "có IP" sai mạng, gateway trống, không ai tới được. IP do WiFi (hotspot / router) cấp.
  WiFi.config(IPAddress(0, 0, 0, 0), IPAddress(0, 0, 0, 0), IPAddress(0, 0, 0, 0));
  WiFi.setSleepMode(WIFI_NONE_SLEEP);          // ngủ WiFi làm âm thanh giật
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  otaBegin(DEVICE_NAME, FW_VERSION);
}

void loop() {
  otaPoll();   // trước khi đọc I2S: luôn nhận được yêu cầu nạp qua WiFi
  // 1) thu một khung 20 ms: 640 cặp mẫu 32 kHz -> 320 mẫu 16 kHz (chặn ~20 ms, DMA tự đệm)
  float peak = 0;
  for (int i = 0; i < FRAME; i++) {
    int32_t acc = 0;
    for (int d = 0; d < 2; d++) {
      int16_t l, r;
      i2s_read_sample(&l, &r, true);
      acc += useRight ? r : l;
    }
    const float x = (acc / 2.0f) * SOFTWARE_GAIN;
    hpY = HPF_R * (hpY + x - hpX);
    hpX = x;
    const float y = hpY > 32767.f ? 32767.f : (hpY < -32768.f ? -32768.f : hpY);
    pcm[i] = (int16_t)y;
    const float nrm = y / 32768.f;
    sumSq += nrm * nrm;
    if (fabsf(nrm) > peak) peak = fabsf(nrm);
  }
  sumN += FRAME;
  const float pdb = 20.0f * log10f(peak + 1e-9f);
  if (pdb > peakDb) peakDb = pdb;

  // 2) gửi
  const uint32_t now = millis();
  ensureConnection(now);
  if (ws.connected()) {
    if (ws.sendBinaryNoBlock(reinterpret_cast<const uint8_t *>(pcm), sizeof pcm)) sent++;
    else dropped++;
    ws.poll();
  } else {
    dropped++;
  }
  if (now - lastStat >= STAT_PERIOD_MS) {
    lastStat = now;
    sendStat();
  }

  // 3) LED trạng thái
  if (ws.connected()) led(true);
  else if (WiFi.status() == WL_CONNECTED) led((now / 500) % 2);
  else led((now / 125) % 2);
}
