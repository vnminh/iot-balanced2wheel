#pragma once
// WebSocket client tối giản (RFC 6455) trên WiFiClient của ESP8266: bắt tay HTTP, gửi khung có mask,
// trả lời ping, nhận close, nhận khung text từ server (chỉ giữ phần đầu, phần còn lại bỏ qua).
// Chuyển từ iot-balanced2wheel/firmware-mic/src/ws_client.cpp (ESP32).
#include <Arduino.h>
#include <ESP8266WiFi.h>

class WsClient {
public:
  // msg: phần đầu của khung text (kết thúc bằng '\0'), truncated = khung dài hơn bộ đệm
  typedef void (*TextHandler)(const char *msg, size_t n, bool truncated);

  void onText(TextHandler h) { onText_ = h; }
  bool connect(const IPAddress &ip, uint16_t port, const char *host, const char *path);
  bool connected() { return ok_ && cli_.connected(); }
  void close();
  bool sendText(const char *s) { return sendFrame(0x1, reinterpret_cast<const uint8_t *>(s), strlen(s)); }
  void poll();   // gọi mỗi vòng loop(); không chặn lâu

private:
  bool sendFrame(uint8_t opcode, const uint8_t *d, size_t n);
  bool readExact(uint8_t *buf, size_t n, uint32_t timeout_ms);
  void fail();

  WiFiClient cli_;
  TextHandler onText_ = nullptr;
  bool ok_ = false;
  uint64_t skip_ = 0;      // số byte của khung lớn còn phải bỏ qua
  uint8_t tx_[8 + 256];
  uint8_t rx_[384 + 1];
};
