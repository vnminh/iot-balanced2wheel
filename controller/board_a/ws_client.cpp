#include "ws_client.h"

#include <base64.h>

static uint32_t randomWord() {
  return *reinterpret_cast<volatile uint32_t *>(0x3FF20E44);   // bộ tạo số ngẫu nhiên phần cứng của ESP8266
}

bool WsClient::connect(const IPAddress &ip, uint16_t port, const char *host, const char *path) {
  close();
  skip_ = 0;
  cli_.setTimeout(800);
  if (!cli_.connect(ip, port)) return false;
  cli_.setNoDelay(true);
  uint8_t key[16];
  for (int i = 0; i < 16; i += 4) {
    const uint32_t r = randomWord();
    memcpy(key + i, &r, 4);
  }
  const String key64 = base64::encode(key, sizeof key, false);
  char req[256];
  snprintf(req, sizeof req,
           "GET %s HTTP/1.1\r\nHost: %s:%u\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
           "Sec-WebSocket-Key: %s\r\nSec-WebSocket-Version: 13\r\n\r\n",
           path, host, port, key64.c_str());
  cli_.print(req);
  String status, line;
  const uint32_t t0 = millis();
  bool first = true, gotEnd = false;
  while (millis() - t0 < 1500 && cli_.connected()) {
    while (cli_.available()) {
      const char c = cli_.read();
      if (c == '\n') {
        if (first) status = line, first = false;
        if (line.length() <= 1) {   // "\r" hoặc rỗng: hết header
          gotEnd = true;
          break;
        }
        line = "";
      } else {
        line += c;
      }
    }
    if (gotEnd) break;
    delay(2);
  }
  if (!gotEnd || status.indexOf(" 101") < 0) {
    Serial.printf("WS: bat tay that bai: %s\n", status.c_str());
    cli_.stop();
    return false;
  }
  ok_ = true;
  lastOk_ = millis();
  return true;
}

void WsClient::fail() {
  cli_.stop();
  ok_ = false;
  skip_ = 0;
}

void WsClient::close() {
  if (ok_ && cli_.connected()) {
    const uint8_t code[2] = {0x03, 0xE8};   // 1000 đóng bình thường
    sendFrame(0x8, code, 2);
  }
  fail();
}

bool WsClient::sendFrame(uint8_t opcode, const uint8_t *d, size_t n) {
  if (!ok_ || n > 1400) return false;
  size_t h = 0;
  tx_[h++] = 0x80 | opcode;               // FIN + opcode
  tx_[h++] = 0x80 | uint8_t(n);           // client -> server luôn có mask; n <= 125 cho khung điều khiển
  if (n >= 126) {
    tx_[1] = 0x80 | 126;
    tx_[h++] = uint8_t(n >> 8);
    tx_[h++] = uint8_t(n);
  }
  const uint32_t m = randomWord();
  const uint8_t mask[4] = {uint8_t(m), uint8_t(m >> 8), uint8_t(m >> 16), uint8_t(m >> 24)};
  memcpy(tx_ + h, mask, 4);
  h += 4;
  for (size_t i = 0; i < n; i++) tx_[h + i] = d[i] ^ mask[i & 3];
  const size_t total = h + n;
  const uint32_t t0 = millis();
  const size_t w = cli_.write(tx_, total);
  if (w != total) {   // mạng nghẽn / mất: đóng, vòng chính sẽ nối lại
    Serial.printf("WS: ghi ngan %u/%u sau %lu ms\n", (unsigned)w, (unsigned)total, (unsigned long)(millis() - t0));
    fail();
    return false;
  }
  return true;
}

bool WsClient::readExact(uint8_t *buf, size_t n, uint32_t timeout_ms) {
  const uint32_t t0 = millis();
  size_t got = 0;
  while (got < n && millis() - t0 < timeout_ms && cli_.connected()) {
    const int a = cli_.available();
    if (a > 0) got += cli_.read(buf + got, n - got);
    else delay(1);
  }
  return got == n;
}

void WsClient::poll() {
  if (!ok_) return;
  // 1) còn đang bỏ qua phần đuôi của một khung lớn
  while (skip_ > 0 && cli_.available() > 0) {
    uint8_t scratch[128];
    const size_t want = skip_ < sizeof scratch ? size_t(skip_) : sizeof scratch;
    const int got = cli_.read(scratch, want);
    if (got <= 0) break;
    skip_ -= got;
  }
  if (skip_ > 0) {
    if (!cli_.connected()) fail();
    return;
  }
  // 2) khung mới
  for (int guard = 0; guard < 8 && ok_ && cli_.available() >= 2; guard++) {
    uint8_t hdr[2];
    if (!readExact(hdr, 2, 100)) break;
    const uint8_t op = hdr[0] & 0x0F;
    uint64_t len = hdr[1] & 0x7F;
    const bool masked = hdr[1] & 0x80;
    if (len == 126) {
      uint8_t b[2];
      if (!readExact(b, 2, 100)) break;
      len = (uint16_t(b[0]) << 8) | b[1];
    } else if (len == 127) {
      uint8_t b[8];
      if (!readExact(b, 8, 100)) break;
      len = 0;
      for (int i = 0; i < 8; i++) len = (len << 8) | b[i];
    }
    uint8_t mk[4] = {0, 0, 0, 0};
    if (masked && !readExact(mk, 4, 100)) break;
    const size_t keep = len < sizeof(rx_) - 1 ? size_t(len) : sizeof(rx_) - 1;
    if (keep && !readExact(rx_, keep, 200)) {
      fail();
      break;
    }
    if (masked)
      for (size_t i = 0; i < keep; i++) rx_[i] ^= mk[i & 3];
    skip_ = len - keep;                         // phần dư của khung lớn, bỏ qua dần ở các lần poll sau
    rx_[keep] = 0;
    if (op == 0x9) {                            // ping -> pong cùng nội dung (<= 125 byte)
      sendFrame(0xA, rx_, keep <= 125 ? keep : 125);
    } else if (op == 0x8) {
      Serial.println("WS: server dong ket noi");
      fail();
    } else if (op == 0x1 && onText_) {
      onText_(reinterpret_cast<const char *>(rx_), keep, skip_ > 0);
    }
    if (skip_ > 0) break;                       // xử lý phần đuôi ở lần poll kế
  }
  if (ok_ && !cli_.connected()) fail();
}

bool WsClient::sendBinaryNoBlock(const uint8_t *d, size_t n) {
  if (!ok_) return false;
  if (cli_.availableForWrite() < (int)(n + 8)) {
    if (millis() - lastOk_ > 3000) {
      Serial.println("WS: nghen hon 3 s, dong ket noi");
      fail();
    }
    return false;   // bo khung nay, giu ket noi
  }
  const bool r = sendFrame(0x2, d, n);
  if (r) lastOk_ = millis();
  return r;
}
