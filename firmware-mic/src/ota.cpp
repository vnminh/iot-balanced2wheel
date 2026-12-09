#include "ota.h"

#include <Arduino.h>
#include <ESPmDNS.h>
#include <Update.h>
#include <WebServer.h>
#include <WiFi.h>

#include "config.h"

namespace {

WebServer server(OTA_PORT);
bool got = false;        // đã nhận phần file của yêu cầu /update
bool authOk = false;
String err;
size_t written = 0;
uint32_t restartAt = 0;

bool checkAuth() { return strlen(OTA_PASS) == 0 || server.header("X-OTA-Token") == OTA_PASS; }

void handleInfo() {
  char s[256];
  snprintf(s, sizeof s,
           "{\"device\":\"%s\",\"fw\":\"%s\",\"uptime_s\":%u,\"rssi\":%d,\"sketch\":%u,\"free_sketch\":%u,"
           "\"auth\":%s}",
           DEVICE_NAME, FW_VERSION, (unsigned)(millis() / 1000), WiFi.RSSI(), (unsigned)ESP.getSketchSize(),
           (unsigned)ESP.getFreeSketchSpace(), strlen(OTA_PASS) ? "true" : "false");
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
    if (!Update.begin(UPDATE_SIZE_UNKNOWN, U_FLASH)) {
      err = Update.errorString();
      return;
    }
    const String md5 = server.header("X-OTA-MD5");
    if (md5.length() == 32) Update.setMD5(md5.c_str());
  } else if (up.status == UPLOAD_FILE_WRITE) {
    if (!authOk || err.length()) return;
    if (Update.write(up.buf, up.currentSize) != up.currentSize) err = Update.errorString();
    written += up.currentSize;
  } else if (up.status == UPLOAD_FILE_END) {
    if (!authOk || err.length()) return;
    if (!Update.end(true)) err = Update.errorString();   // kiểm tra header ảnh + MD5, đặt phân vùng khởi động
  } else if (up.status == UPLOAD_FILE_ABORTED) {
    err = "ket noi bi ngat giua chung";
  }
}

void handleDone() {
  const bool ok = got && authOk && !err.length() && !Update.hasError();
  if (Update.isRunning()) Update.abort();   // chưa end() thành công: bỏ, giữ firmware cũ
  if (!got) server.send(400, "text/plain", "thieu file firmware");
  else if (!authOk) server.send(401, "text/plain", "sai mat khau OTA (OTA_PASS trong secrets.h)");
  else if (!ok) server.send(500, "text/plain", "loi ghi firmware: " + err);
  else {
    server.send(200, "text/plain", "OK");
    Serial.printf("OTA: da ghi %u byte, khoi dong lai\n", (unsigned)written);
    restartAt = millis() + 300;   // gửi xong câu trả lời rồi mới khởi động lại
  }
  if (!ok) Serial.printf("OTA that bai: %s\n", !got ? "thieu file" : !authOk ? "sai mat khau" : err.c_str());
  got = authOk = false;
}

}  // namespace

void otaBegin() {
  const char *keys[] = {"X-OTA-Token", "X-OTA-MD5"};
  server.collectHeaders(keys, 2);
  server.on("/", HTTP_GET, handleInfo);
  server.on("/update", HTTP_POST, handleDone, handleUpload);
  server.begin();
  MDNS.addService("http", "tcp", OTA_PORT);
}

void otaPoll() {
  server.handleClient();
  if (restartAt && (int32_t)(millis() - restartAt) >= 0) {
    delay(50);
    ESP.restart();
  }
}
