// Nạp firmware qua WiFi cho ESP8266: xem ota_8266.h. Giống hệt nhau ở controller/board_a và controller/board_b.
#include "ota_8266.h"

#include <Arduino.h>
#include <ESP8266WebServer.h>
#include <ESP8266WiFi.h>
#include <ESP8266mDNS.h>
#include <Updater.h>

#include "secrets.h"

#ifndef OTA_PASS
#define OTA_PASS ""   // secrets.h cũ chưa có OTA_PASS: không cần mật khẩu (ai cùng mạng cũng nạp được)
#endif
#define OTA_PORT 80

namespace {

ESP8266WebServer server(OTA_PORT);
const char *devName = "esp8266";
const char *fwVer = "?";
void (*cbStart)() = nullptr;
void (*cbFail)() = nullptr;
bool got = false, authOk = false, wasConnected = false;
String err;
size_t written = 0;
uint32_t restartAt = 0, sketchSize = 0;

bool checkAuth() { return strlen(OTA_PASS) == 0 || server.header("X-OTA-Token") == OTA_PASS; }

void handleInfo() {
  char s[320];
  snprintf(s, sizeof s,
           "{\"device\":\"%s\",\"fw\":\"%s\",\"chip\":\"esp8266\",\"ip\":\"%s\",\"uptime_s\":%u,\"rssi\":%d,\"heap\":%u,"
           "\"sketch\":%u,\"free_sketch\":%u,\"auth\":%s}",
           devName, fwVer, WiFi.localIP().toString().c_str(), (unsigned)(millis() / 1000), WiFi.RSSI(),
           (unsigned)ESP.getFreeHeap(), (unsigned)sketchSize, (unsigned)ESP.getFreeSketchSpace(),
           strlen(OTA_PASS) ? "true" : "false");
  server.send(200, "application/json", s);
}

void handleUpload() {
  HTTPUpload &up = server.upload();
  if (up.status == UPLOAD_FILE_START) {
    got = true;
    err = "";
    written = 0;
    authOk = checkAuth();
    if (!authOk) return;
    Serial.printf("OTA: nhan %s tu %s\n", up.filename.c_str(), server.client().remoteIP().toString().c_str());
    if (cbStart) cbStart();
    WiFiUDP::stopAll();   // mDNS và UDP khác: không cần trong lúc ghi flash
    const uint32_t space = (ESP.getFreeSketchSpace() - 0x1000) & 0xFFFFF000;
    if (!Update.begin(space, U_FLASH)) {
      err = Update.getErrorString();
      return;
    }
    const String md5 = server.header("X-OTA-MD5");
    if (md5.length() == 32) Update.setMD5(md5.c_str());
  } else if (up.status == UPLOAD_FILE_WRITE) {
    if (!authOk || err.length()) return;
    if (Update.write(up.buf, up.currentSize) != up.currentSize) err = Update.getErrorString();
    written += up.currentSize;
  } else if (up.status == UPLOAD_FILE_END) {
    if (!authOk || err.length()) return;
    if (!Update.end(true)) err = Update.getErrorString();   // kiểm tra kích thước + MD5, đánh dấu chép khi khởi động
  } else if (up.status == UPLOAD_FILE_ABORTED) {
    err = "ket noi bi ngat giua chung";
  }
  yield();
}

void handleDone() {
  const bool ok = got && authOk && !err.length() && !Update.hasError();
  if (Update.isRunning()) Update.end(false);   // chưa xong: bỏ phần đã nhận, giữ firmware cũ
  if (!got) server.send(400, "text/plain", "thieu file firmware");
  else if (!authOk) server.send(401, "text/plain", "sai mat khau OTA (OTA_PASS trong secrets.h)");
  else if (!ok) server.send(500, "text/plain", "loi ghi firmware: " + err);
  else {
    server.send(200, "text/plain", "OK");
    Serial.printf("OTA: da ghi %u byte, khoi dong lai\n", (unsigned)written);
    restartAt = millis() + 300;   // gửi xong câu trả lời rồi mới khởi động lại
  }
  if (!ok) {
    Serial.printf("OTA that bai: %s\n", !got ? "thieu file" : !authOk ? "sai mat khau" : err.c_str());
    if (got && authOk && cbFail) cbFail();
  }
  got = authOk = false;
}

}  // namespace

void otaBegin(const char *device, const char *fw, void (*onStart)(), void (*onFail)()) {
  devName = device;
  fwVer = fw;
  cbStart = onStart;
  cbFail = onFail;
  sketchSize = ESP.getSketchSize();
  server.collectHeaders("X-OTA-Token", "X-OTA-MD5");
  server.on("/", HTTP_GET, handleInfo);
  server.on("/update", HTTP_POST, handleDone, handleUpload);
  server.begin();
  MDNS.begin(device);   // <device>.local
  MDNS.addService("http", "tcp", OTA_PORT);
}

void otaPoll() {
  // trạng thái WiFi chi tiết (để biết vì sao chưa có IP): in mỗi khi đổi
  static int lastSt = -1;
  static uint32_t stSince = 0;
  const int st = wifi_station_get_connect_status();
  if (st != lastSt) {
    static const char *const names[] = {"chua bat dau", "dang ket noi / dang xin IP (DHCP)", "SAI MAT KHAU WiFi",
                                        "KHONG THAY WiFi (sai ten? WiFi 5 GHz?)", "ket noi that bai", "da co IP"};
    Serial.printf("WiFi: %s\n", st >= 0 && st <= 5 ? names[st] : "?");
    lastSt = st;
    stSince = millis();
  } else if (st == STATION_CONNECTING && millis() - stSince > 6000) {
    stSince = millis();
    // RSSI 31 = chưa vào điểm phát; số âm = đã vào, đang chờ DHCP trả IP
    const int rssi = WiFi.RSSI();
    if (rssi < 0)
      Serial.printf("WiFi: da vao diem phat (RSSI %d) nhung chua duoc cap IP: DHCP cua WiFi / hotspot khong tra loi\n", rssi);
    else
      Serial.println("WiFi: chua vao duoc diem phat");
  }
  const bool conn = WiFi.status() == WL_CONNECTED;
  if (conn && !wasConnected) {
    Serial.printf("WiFi OK: \"%s\" (BSSID %s, kenh %d, RSSI %d), IP %s, gateway %s\n", WiFi.SSID().c_str(),
                  WiFi.BSSIDstr().c_str(), WiFi.channel(), WiFi.RSSI(), WiFi.localIP().toString().c_str(),
                  WiFi.gatewayIP().toString().c_str());
    if (!WiFi.gatewayIP().isSet())
      Serial.println("!! Khong co gateway: IP khong do DHCP cap (IP tinh cu trong flash?). Xoa flash roi nap lai");
    Serial.printf("Nap qua WiFi: ota://%s.local hoac ota://%s%s\n", devName, WiFi.localIP().toString().c_str(),
                  strlen(OTA_PASS) ? " (co mat khau OTA)" : "");
  }
  wasConnected = conn;
  server.handleClient();
  MDNS.update();
  if (restartAt && (int32_t)(millis() - restartAt) >= 0) {
    delay(50);
    ESP.restart();
  }
}
