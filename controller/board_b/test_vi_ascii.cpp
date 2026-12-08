// Kiểm thử trên máy tính:  g++ -std=c++11 -o test_vi_ascii test_vi_ascii.cpp && ./test_vi_ascii
#include <stdio.h>
#include <string.h>

#include "vi_ascii.h"

static int fails = 0;
static void check(const char *json_value, const char *want) {
  char out[160];
  viJsonToAscii(json_value, out, sizeof out);
  const bool ok = strcmp(out, want) == 0;
  if (!ok) fails++;
  printf("%s  got=\"%s\"  want=\"%s\"\n", ok ? "OK  " : "FAIL", out, want);
}

int main() {
  // chuỗi trong mã nguồn là UTF-8; kết thúc bằng dấu " như trong JSON thật
  check("TIẾNG MƯỜI\",\"x\":1", "TIENG MUOI");
  check("🎤 Nghe: “XE TẢI CHÍN MƯƠI” → Xoay trái 90°\"}", " Nghe: \"XE TAI CHIN MUOI\" > Xoay trai 90d");
  check("Xong: Xoay trái 90° (đo được 87.4°)\"", "Xong: Xoay trai 90d (do duoc 87.4d)");
  check("Bỏ qua lệnh giọng nói: xe chưa cân bằng (WAITING)\"", "Bo qua lenh giong noi: xe chua can bang (WAITING)");
  check("ĐƯỜNG ĐI ĂN ƠI ƯU ĨÃ\"", "DUONG DI AN OI UU IA");
  check("dừng lại, lùi, tiến, xoay, quay, phải\"", "dung lai, lui, tien, xoay, quay, phai");
  check("ạ ả ấ ầ ẩ ẫ ậ ắ ằ ẳ ẵ ặ\"", "a a a a a a a a a a a a");
  check("ẹ ẻ ẽ ế ề ể ễ ệ ọ ỏ ố ồ ổ ỗ ộ ớ ờ ở ỡ ợ\"", "e e e e e e e e o o o o o o o o o o o o");
  check("ụ ủ ứ ừ ử ữ ự ỳ ỵ ỷ ỹ ị ỉ\"", "u u u u u u u y y y y i i");
  check("Ạ Ả Ấ Ẹ Ẻ Ế Ị Ỉ Ọ Ỏ Ố Ụ Ủ Ứ Ỳ Ỵ\"", "A A A E E E I I O O O U U U Y Y");
  check("a\\\"b\\\\c\\nd\"", "a\"b\\c d");
  check("\\u1ebf\\u00e1\"", "ea");
  check("e\xcc\x81 o\xcc\x82\"", "e o");              // chuẩn NFD: chữ + dấu kết hợp
  printf(fails ? "CO %d LOI\n" : "TAT CA DAT\n", fails);
  return fails != 0;
}
