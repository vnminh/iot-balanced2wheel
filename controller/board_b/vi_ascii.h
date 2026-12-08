#pragma once
// Chuyển chuỗi JSON UTF-8 (tiếng Việt, emoji, dấu ngoặc cong) sang ASCII để vẽ bằng font mặc định của Adafruit_GFX.
// Không phụ thuộc Arduino: kiểm thử được bằng g++ trên máy tính (controller/board_b/test_vi_ascii.cpp).
#include <stddef.h>
#include <stdint.h>

// Mã Unicode -> một ký tự ASCII (bỏ dấu). 0 = bỏ ký tự (dấu kết hợp, emoji...).
static inline char viBaseChar(uint32_t cp) {
  if (cp < 0x80) return (char)cp;
  switch (cp) {
    case 0x0102: return 'A'; case 0x0103: return 'a';   // Ă ă
    case 0x0110: return 'D'; case 0x0111: return 'd';   // Đ đ
    case 0x0128: return 'I'; case 0x0129: return 'i';   // Ĩ ĩ
    case 0x0168: return 'U'; case 0x0169: return 'u';   // Ũ ũ
    case 0x01A0: return 'O'; case 0x01A1: return 'o';   // Ơ ơ
    case 0x01AF: return 'U'; case 0x01B0: return 'u';   // Ư ư
    case 0x00B0: return 'd';                            // ° (độ)
    case 0x201C: case 0x201D: return '"';               // “ ”
    case 0x2018: case 0x2019: return '\'';
    case 0x2192: return '>';                            // →
    case 0x2022: return '*';                            // •
    case 0x2713: return '+';                            // ✓
    case 0x2717: return 'x';                            // ✗
    case 0x26A0: case 0x26A1: return '!';               // ⚠ ⚡
    default: break;
  }
  if (cp >= 0x0300 && cp <= 0x036F) return 0;           // dấu kết hợp (chuẩn NFD)
  if (cp >= 0x00C0 && cp <= 0x00FF) {                   // Latin-1: À Á Â Ã È É Ê Ì Í Ò Ó Ô Õ Ù Ú Ý ...
    static const char L[] = "AAAAAAACEEEEIIIIDNOOOOO*OUUUUYTsaaaaaaaceeeeiiiidnooooo/ouuuuyty";
    return L[cp - 0x00C0];
  }
  if (cp >= 0x1EA0 && cp <= 0x1EB7) return (cp & 1) ? 'a' : 'A';
  if (cp >= 0x1EB8 && cp <= 0x1EC7) return (cp & 1) ? 'e' : 'E';
  if (cp >= 0x1EC8 && cp <= 0x1ECB) return (cp & 1) ? 'i' : 'I';
  if (cp >= 0x1ECC && cp <= 0x1EE3) return (cp & 1) ? 'o' : 'O';
  if (cp >= 0x1EE4 && cp <= 0x1EF1) return (cp & 1) ? 'u' : 'U';
  if (cp >= 0x1EF2 && cp <= 0x1EF9) return (cp & 1) ? 'y' : 'Y';
  return 0;
}

// Đọc giá trị chuỗi JSON bắt đầu NGAY SAU dấu " mở, tới dấu " đóng (hoặc hết bộ đệm), ghi ASCII vào out (có '\0').
// Xử lý \" \\ \n và \uXXXX. Trả số ký tự ghi ra.
static inline size_t viJsonToAscii(const char *s, char *out, size_t cap) {
  size_t n = 0;
  auto put = [&](char c) {
    if (c && n + 1 < cap) out[n++] = c;
  };
  while (*s && *s != '"') {
    const uint8_t c = (uint8_t)*s;
    if (c == '\\') {
      const char e = s[1];
      if (e == 'u') {
        uint32_t cp = 0;
        int k = 0;
        for (; k < 4 && s[2 + k]; k++) {
          const char h = s[2 + k];
          cp = cp * 16 + (h >= '0' && h <= '9' ? h - '0' : (h | 32) - 'a' + 10);
        }
        put(viBaseChar(cp));
        s += 2 + k;
      } else {
        put(e == 'n' || e == 't' ? ' ' : e);
        s += e ? 2 : 1;
      }
    } else if (c < 0x80) {
      put((char)c);
      s++;
    } else if ((c & 0xE0) == 0xC0 && s[1]) {
      put(viBaseChar(((uint32_t)(c & 0x1F) << 6) | ((uint8_t)s[1] & 0x3F)));
      s += 2;
    } else if ((c & 0xF0) == 0xE0 && s[1] && s[2]) {
      put(viBaseChar(((uint32_t)(c & 0x0F) << 12) | (((uint32_t)(uint8_t)s[1] & 0x3F) << 6) | ((uint8_t)s[2] & 0x3F)));
      s += 3;
    } else if ((c & 0xF8) == 0xF0) {            // emoji 4 byte: bỏ
      for (int k = 0; k < 4 && *s; k++) s++;
    } else {
      s++;                                      // byte lạ
    }
  }
  out[n] = 0;
  return n;
}
