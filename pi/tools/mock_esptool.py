"""esptool GIẢ cho tab Firmware (testfirmware.md): nạp vào tools/fake_esp32.py thay cho chip thật.

robotd dùng nó thay esptool khi đặt biến môi trường  IOTCK_ESPTOOL=tools/mock_esptool.py
Nhận đúng tham số web truyền cho esptool thật:
  --chip esp32 --port socket://127.0.0.1:7000 --baud 460800 --before no_reset|default_reset --after hard_reset
  write_flash -z 0x10000 firmware.bin [0x1000 bootloader.bin ...]      hoặc      flash_id
và in log cùng kiểu (thanh tiến trình dùng \\r). Thời gian ghi tính theo baud như thật.
Cổng không phải socket:// (COMx, /dev/ttyUSB0) -> báo không mở được, như khi không cắm chip.

Giả lập lỗi:  MOCK_FAIL=write  (đứt giữa chừng)   MOCK_FAIL=hash  (sai checksum)
"""
from __future__ import annotations

import argparse
import os
import re
import socket
import sys
import time
import zlib


def out(s: str = "", end: str = "\n") -> None:
    sys.stdout.write(s + end)
    sys.stdout.flush()


def fatal(msg: str) -> None:
    out(f"\nA fatal error occurred: {msg}")
    raise SystemExit(2)


CHIP = "ESP32"


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--chip", default="auto")
    ap.add_argument("--port", "-p", required=True)
    ap.add_argument("--baud", "-b", type=int, default=115200)
    ap.add_argument("--before", default="default_reset")
    ap.add_argument("--after", default="hard_reset")
    ap.add_argument("--connect-attempts", type=int, default=7)
    ap.add_argument("command")
    ap.add_argument("rest", nargs=argparse.REMAINDER)
    a = ap.parse_args()
    # esptool 4.x dùng no_reset / write_flash, 5.x dùng no-reset / write-flash: nhận cả hai
    a.before, a.after, a.command = (x.replace("-", "_") for x in (a.before, a.after, a.command))

    out("esptool.py v4.13.0 (MÔ PHỎNG: pi/tools/mock_esptool.py)")
    out(f"Serial port {a.port}")
    esp8266 = a.chip.lower() == "esp8266"   # khối điều khiển (controller/board_a, board_b): ảnh nạp ở 0x0
    global CHIP
    CHIP = "ESP8266" if esp8266 else "ESP32"
    m = re.fullmatch(r"socket://([^:/]+):(\d+)", a.port)
    if not m:
        fatal(f"Could not open {a.port}, the port is busy or doesn't exist.\n"
              f"(bản mô phỏng chỉ nạp được vào tools/fake_esp32.py: chọn cổng socket://127.0.0.1:7000)")
    try:
        s = socket.create_connection((m.group(1), int(m.group(2))), timeout=3)
    except OSError as e:
        fatal(f"Could not open {a.port}, the port is busy or doesn't exist.\n({e}: chưa chạy tools/fake_esp32.py?)")
    f = s.makefile("rb")

    def req(line: str, payload: bytes = b"") -> str:
        s.sendall((line + "\n").encode() + payload)
        while True:   # bỏ qua khung IMU nhị phân nếu chip đang chạy firmware
            r = f.readline()
            if not r:
                fatal(f"Could not open {a.port}, the port is busy or doesn't exist.\n"
                      f"(cổng đang bị tiến trình khác giữ: robotd chưa nhả UART?)")
            hit = re.search(rb"(SYNC|ID|WROTE|ERR|BYE)\b[^\n]*", r)
            if hit:
                return hit.group().decode("ascii", "replace").strip()

    out("Connecting...", end="")
    ok = False
    for _ in range(6 if a.before == "no_reset" else 3):
        if req(f"SIMSYNC {a.before}") == "SYNC OK":
            ok = True
            break
        out(".", end="")
        time.sleep(0.4)
    out()
    if not ok:
        fatal(f"Failed to connect to {CHIP}: Wrong boot mode detected (0x13)! The chip needs to be in download mode.\n"
              "For troubleshooting steps visit: https://docs.espressif.com/projects/esptool/en/latest/troubleshooting.html")
    mac, size = req("SIMID").split()[1:3]
    if esp8266:
        out("Chip is ESP8266EX")
        out("Features: WiFi")
        out("Crystal is 26MHz")
    else:
        out("Chip is ESP32-D0WD-V3 (revision v3.1)")
        out("Features: WiFi, BT, Dual Core, 240MHz, VRef calibration in efuse, Coding Scheme None")
        out("Crystal is 40MHz")
    out(f"MAC: {mac}")
    out("Uploading stub...")
    out("Running stub...")
    out("Stub running...")
    if a.baud != 115200:
        out(f"Changing baud rate to {a.baud}")
        out("Changed.")

    if a.command == "flash_id":
        out("Manufacturer: 20")
        out("Device: 4016")
        out(f"Detected flash size: {size}")
    elif a.command == "write_flash":
        args = [x for x in a.rest if not x.startswith("-")]
        if len(args) % 2:
            fatal("write_flash: cần cặp <địa chỉ> <file>")
        pairs = [(int(args[i], 0), args[i + 1]) for i in range(0, len(args), 2)]
        out("Configuring flash size...")
        fw_ver = "-"
        for off, path in pairs:
            try:
                data = open(path, "rb").read()
            except OSError as e:
                fatal(f"{e}")
            if off in ((0x0,) if esp8266 else (0x1000, 0x10000)) and data[:1] != b"\xe9":
                out(f"Warning: Image file at 0x{off:x} doesn't look like an image file, so not changing any flash settings.")
            v = re.search(rb"iot-?ck-[0-9A-Za-z.\-]+", data)
            if v and off == 0x10000 or (v and off == 0 and fw_ver == "-"):
                fw_ver = v.group().decode()
            comp = zlib.compress(data, 9)
            out(f"Flash will be erased from 0x{off:08x} to 0x{off + len(data) - 1 | 0xfff:08x}...")
            out(f"Compressed {len(data)} bytes to {len(comp)}...")
            t0, n = time.monotonic(), len(comp)
            step, sent = 16384, 0
            while sent < n:
                chunk = min(step, n - sent)
                time.sleep(chunk * 10 / a.baud)
                sent += chunk
                pct = 100 * sent // n
                if os.environ.get("MOCK_FAIL") == "write" and pct >= 40:
                    fatal("Packet content transfer stopped (received 8 bytes) (MOCK_FAIL=write)")
                out(f"Writing at 0x{off + len(data) * sent // n:08x}... ({pct} %)", end="\r" if sent < n else "\n")
            dt = time.monotonic() - t0
            if req(f"SIMWRITE 0x{off:x} {len(data)}", data) != "WROTE":
                fatal("Write failed: chip không ở chế độ nạp")
            out(f"Wrote {len(data)} bytes ({n} compressed) at 0x{off:08x} in {dt:.1f} seconds "
                f"(effective {len(data) * 8 / max(dt, 1e-3) / 1000:.1f} kbit/s)...")
            if os.environ.get("MOCK_FAIL") == "hash":
                fatal("MD5 of file does not match data in flash! (MOCK_FAIL=hash)")
            out("Hash of data verified.")
        out()
        out("Leaving...")
        if a.after == "hard_reset":
            out("Hard resetting via RTS pin...")
        req(f"SIMDONE {a.after} {fw_ver}")
    else:
        fatal(f"bản mô phỏng không hỗ trợ lệnh '{a.command}' (chỉ write_flash, flash_id)")
    s.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
