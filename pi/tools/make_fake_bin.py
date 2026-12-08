"""Tạo file .bin GIẢ để thử tab Firmware khi chưa build được (testfirmware.md).

File có đúng cấu trúc ảnh ứng dụng ESP32 (header 0xE9 + extended header, 1 segment DROM, checksum, SHA-256),
esptool image_info đọc được, nhưng KHÔNG chạy được trên chip thật (không có code). Bên trong có chuỗi
phiên bản (vd "iot-ck-9.9") để tools/mock_esptool.py + tools/fake_esp32.py báo đúng firmware "mới" sau khi nạp.

  python tools/make_fake_bin.py                      -> fake_bins/  (xe iot-ck-9.9, mic iot-ck-mic-9.9, file hỏng)
  python tools/make_fake_bin.py --fw iot-ck-3.0 --size 400 -o fake_bins/xe-3.0.bin

KHÔNG nạp các file này vào ESP32 thật: chip sẽ không chạy (nạp lại firmware thật là hết).
"""
from __future__ import annotations

import argparse
import hashlib
import os
import struct
from pathlib import Path

DROM = 0x3F400020      # vùng dữ liệu chỉ đọc (flash-mapped) của ESP32


def app_image(fw: str, size_kb: int) -> bytes:
    # dữ liệu segment: chuỗi giống firmware thật (FW_VERSION + dòng INFO) + phần đệm giả ngẫu nhiên cố định
    text = (f"{fw}\0INFO:fw=%s steps_per_m=%.3f\0{fw}: FILE GIA LAP (tools/make_fake_bin.py)\0").encode()
    n = max(4096, size_kb * 1024 - 64)
    seed = hashlib.sha256(fw.encode()).digest()
    pad = bytearray()
    while len(text) + len(pad) < n:
        seed = hashlib.sha256(seed).digest()
        pad += seed
    data = (text + bytes(pad))[:n]
    data += b"\0" * (-len(data) % 4)

    hdr = struct.pack("<BBBBI", 0xE9, 1, 2, 0x20, 0x400D0018)        # magic, 1 segment, DIO, 4MB@40MHz, entry
    ext = struct.pack("<B3sHBHH4sB", 0xEE, b"\0\0\0", 0, 0, 0, 0xFFFF, b"\0" * 4, 1)   # chip ESP32, có SHA-256
    seg = struct.pack("<II", DROM, len(data)) + data
    body = hdr + ext + seg
    chk = 0xEF
    for b in data:
        chk ^= b
    body += b"\0" * (15 - len(body) % 16) + bytes([chk])   # checksum ở byte cuối của khối 16 byte
    return body + hashlib.sha256(body).digest()


def main() -> int:
    ap = argparse.ArgumentParser(description="Tạo file .bin giả cho tab Firmware")
    ap.add_argument("--fw", help="chuỗi phiên bản trong file, vd iot-ck-9.9")
    ap.add_argument("--size", type=int, default=300, help="kích thước gần đúng (kB), firmware thật ~300 kB")
    ap.add_argument("-o", "--out", help="file ra (mặc định: tạo bộ 3 file trong tools/fake_bins/)")
    a = ap.parse_args()
    if a.fw or a.out:
        out = Path(a.out or f"fake_{a.fw or 'iot-ck-9.9'}.bin")
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_bytes(app_image(a.fw or "iot-ck-9.9", a.size))
        print(f"{out}  ({out.stat().st_size / 1024:.0f} kB)")
        return 0
    d = Path(__file__).resolve().parent / "fake_bins"
    d.mkdir(exist_ok=True)
    files = {
        "xe_iot-ck-9.9.bin": app_image("iot-ck-9.9", a.size),          # ESP32 #1: web báo fw=iot-ck-9.9 sau khi nạp
        "mic_iot-ck-mic-9.9.bin": app_image("iot-ck-mic-9.9", 250),    # ESP32 #2
        "hong_khong_header.bin": os.urandom(64 * 1024),                 # không có 0xE9: web phải cảnh báo
    }
    for name, data in files.items():
        (d / name).write_bytes(data)
        print(f"{d / name}  ({len(data) / 1024:.0f} kB)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
