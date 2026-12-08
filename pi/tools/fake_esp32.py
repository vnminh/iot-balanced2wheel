"""ESP32 #1 GIẢ: thử tab Firmware + robotd trên laptop khi chưa có phần cứng (testfirmware.md).

Là một TCP server đóng vai cổng UART của ESP32. robotd mở nó bằng  --port socket://127.0.0.1:7000
(pyserial serial_for_url). Mỗi lúc chỉ MỘT client được nối, giống cổng serial thật: nếu robotd chưa nhả cổng
thì công cụ nạp bị từ chối ("port is busy").

Hành vi giống firmware thật (firmware/src/link.cpp):
  - Chạy firmware: gửi khung IMU 32 byte 200 Hz (A5 5A 01 len payload crc8), 2 s đầu CALIBRATING rồi BALANCING.
  - Nhận VEL:<v>,<t> (cộng dồn số bước bánh), INFO -> "INFO:fw=...", PING -> PONG, CMD:x -> ACK:x.
Hành vi của ROM bootloader (để tools/mock_esptool.py nạp):
  - Chế độ nạp: không gửi IMU. Lệnh SIMSYNC / SIMID / SIMWRITE / SIMDONE (giao thức riêng của bản mô phỏng).
  - --mode uart (mặc định, giống /dev/serial0: Pi không nối EN/IO0): phải tự vào chế độ nạp bằng phím
        b + Enter  = giữ BOOT, nhấn-thả EN, thả BOOT
        r + Enter  = nhấn EN (chạy firmware; sau khi nạp thì chạy firmware MỚI)
  - --mode usb (giống cổng USB CP2102): esptool tự reset vào chế độ nạp và tự chạy lại sau khi nạp.
  Phiên bản firmware mới lấy từ chuỗi "iot-ck-x.y" trong file .bin đã nạp (FW_VERSION trong config.h).
Nạp qua WiFi (ESP32 #2, firmware-mic/src/ota.cpp):  --ota 7081  mở thêm HTTP OTA server giả ở 127.0.0.1:7081
  (GET / -> thông tin, POST /update -> nhận firmware.bin, "khởi động lại" ~3 s). robotd cần IOTCK_OTA_HOST=127.0.0.1:7081.

Chạy:  python tools/fake_esp32.py [--port 7000] [--mode uart|usb] [--fw iot-ck-2.2] [--ota 7081 [--ota-pass xxx]]
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import re
import random
import socket
import struct
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

IMU_P = struct.Struct("<I3h3h2iBBHf")
STEPS_PER_M = 3200 / (math.pi * 0.065)


def _crc_table() -> list:
    t = []
    for i in range(256):
        c = i
        for _ in range(8):
            c = ((c << 1) ^ 0x07) & 0xFF if c & 0x80 else (c << 1) & 0xFF
        t.append(c)
    return t


CRC = _crc_table()


def frame(ftype: int, payload: bytes) -> bytes:
    body = bytes([ftype, len(payload)]) + payload
    c = 0
    for b in body:
        c = CRC[c ^ b]
    return b"\xa5\x5a" + body + bytes([c])


def say(msg: str) -> None:
    print(f"[{time.strftime('%H:%M:%S')}] {msg}", flush=True)


class FakeEsp:
    def __init__(self, mode: str, fw: str):
        self.mode, self.fw, self.pending_fw = mode, fw, None
        self.lock = threading.Lock()
        self.busy = False
        self.flash_bytes = 0
        self.boot()

    # ------------------------------------------------------------ trạng thái chip
    def boot(self, download: bool = False) -> None:
        with self.lock:
            self.state = "download" if download else "run"
            self.boot_t = time.monotonic()
            self.v = self.t = 0.0
            self.steps = [0.0, 0.0]
            self.seq = 0
            self.last_cmd = 0.0
            self.n_sent = 0
        if download:
            say("ESP32 vào CHẾ ĐỘ NẠP (ROM bootloader, không gửi IMU)")
        else:
            say(f"ESP32 khởi động firmware {self.fw}: hiệu chỉnh gyro 2 s rồi cân bằng")

    def press_en(self) -> None:
        if self.pending_fw:
            self.fw, self.pending_fw = self.pending_fw, None
        self.boot(download=False)

    # ------------------------------------------------------------ luồng gửi IMU
    def _tx(self, conn: socket.socket, wlock: threading.Lock, stop: threading.Event) -> None:
        last = time.monotonic()
        while not stop.is_set():
            time.sleep(0.005)
            now = time.monotonic()
            n = int((now - last) * 200)
            if n <= 0:
                continue
            last += n / 200
            if self.state != "run":
                continue
            out = b""
            with self.lock:
                age = now - self.boot_t
                bal = age > 2.0
                for _ in range(min(n, 20)):
                    if now - self.last_cmd > 0.5:
                        self.v = self.t = 0.0
                    if bal:
                        self.steps[0] += (self.v + self.t) * STEPS_PER_M / 200
                        self.steps[1] += (self.v - self.t) * STEPS_PER_M / 200
                    flags = (2 if bal else 0) | (1 if now - self.last_cmd < 0.5 else 0)
                    pitch = math.radians(0.5 * math.sin(age * 3)) if bal else 0.0
                    p = IMU_P.pack(int(age * 1e6) & 0xFFFFFFFF,
                                   random.randint(-40, 40), random.randint(-40, 40), 8192 + random.randint(-40, 40),
                                   random.randint(-5, 5), random.randint(-5, 5), random.randint(-5, 5),
                                   int(self.steps[0]), int(self.steps[1]), 2 if bal else 0, flags,
                                   self.seq & 0xFFFF, pitch)
                    self.seq += 1
                    out += frame(0x01, p)
            try:
                with wlock:
                    conn.sendall(out)
            except OSError:
                return

    # ------------------------------------------------------------ một client
    def handle(self, conn: socket.socket, addr) -> None:
        wlock, stop = threading.Lock(), threading.Event()
        f = conn.makefile("rb")

        def text(s: str) -> None:        # text của firmware: khung loại 0x02
            with wlock:
                conn.sendall(frame(0x02, s.encode()[:200]))

        def line(s: str) -> None:        # trả lời giao thức mô phỏng của mock_esptool
            with wlock:
                conn.sendall((s + "\n").encode())

        threading.Thread(target=self._tx, args=(conn, wlock, stop), daemon=True).start()
        sim = False
        try:
            if self.state == "run":
                text(f"LOG:{self.fw}: xe can bang (GIA LAP) | UART0 @460800 | IMU 200 Hz")
            while True:
                raw = f.readline()
                if not raw:
                    break
                cmd = raw.strip().decode("ascii", "replace")
                if cmd.startswith("SIM"):
                    if not sim:
                        sim = True
                        say("Công cụ nạp đã nối cổng")
                    self._sim(cmd, f, line)
                elif self.state == "run":
                    self._link(cmd, text)
        except OSError:
            pass
        finally:
            stop.set()
            try:
                conn.close()
            except OSError:
                pass
            self.busy = False
            say(("Công cụ nạp" if sim else "robotd") + " đã nhả cổng")

    def _link(self, cmd: str, text) -> None:
        if cmd.startswith("VEL:"):
            try:
                v, t = (float(x) for x in cmd[4:].split(","))
            except ValueError:
                return
            with self.lock:
                self.v, self.t, self.last_cmd = max(-0.35, min(0.35, v)), max(-0.2, min(0.2, t)), time.monotonic()
        elif cmd == "INFO":
            text(f"INFO:fw={self.fw} steps_per_m={STEPS_PER_M:.3f} wheel_d=0.0650 acc_lsb_g=8192 "
                 f"gyro_lsb_dps=32.8 rate=200 (GIA LAP)")
        elif cmd == "PING":
            text("PONG")
        elif cmd.startswith("CMD:"):
            text("ACK:" + cmd[4:])

    def _sim(self, cmd: str, f, line) -> None:
        parts = cmd.split()
        op = parts[0]
        if op == "SIMSYNC":
            before = parts[1] if len(parts) > 1 else "default_reset"
            if self.state != "download" and self.mode == "usb" and before == "default_reset":
                say("esptool kéo DTR/RTS: tự reset vào chế độ nạp (cổng USB)")
                self.boot(download=True)
            line("SYNC OK" if self.state == "download" else "SYNC NO")
            if self.state != "download":
                say("!! esptool không đồng bộ được: chip chưa ở chế độ nạp (gõ b + Enter = BOOT + EN)")
        elif op == "SIMID":
            line("ID 24:0a:c4:12:34:56 4MB")
        elif op == "SIMWRITE":
            off, size = int(parts[1], 0), int(parts[2])
            data = f.read(size)
            if self.state != "download":
                line("ERR not in download mode")
                return
            self.flash_bytes += len(data)
            say(f"Ghi flash 0x{off:05x}: {len(data)} byte")
            line("WROTE")
        elif op == "SIMDONE":
            after = parts[1] if len(parts) > 1 else "hard_reset"
            fw = parts[2] if len(parts) > 2 and parts[2] != "-" else None
            if fw:
                self.pending_fw = fw
            line("BYE")
            if self.mode == "usb" and after == "hard_reset":
                say("esptool kéo RTS: tự reset, chạy firmware mới")
                self.press_en()
            else:
                self.state = "halted"
                say(f"Nạp xong ({fw or 'không rõ phiên bản'}). Pi không nối chân EN: gõ r + Enter (= nhấn EN)")

    # ------------------------------------------------------------ server
    def serve(self, port: int) -> None:
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind(("127.0.0.1", port))
        srv.listen(4)
        say(f"ESP32 giả ({self.mode}) nghe ở socket://127.0.0.1:{port}")
        say("Phím: b+Enter = BOOT+EN (vào chế độ nạp) · r+Enter = nhấn EN · s+Enter = trạng thái · q+Enter = thoát")
        while True:
            conn, addr = srv.accept()
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            if self.busy:   # cổng serial chỉ một tiến trình mở được
                say("!! Có tiến trình thứ hai mở cổng khi cổng đang bận: từ chối")
                conn.close()
                continue
            self.busy = True
            threading.Thread(target=self.handle, args=(conn, addr), daemon=True).start()


def serve_ota(esp: FakeEsp, port: int, password: str) -> None:
    """HTTP OTA giả, cùng giao thức với firmware-mic/src/ota.cpp."""
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def reply(self, code: int, text: str, ctype: str = "text/plain") -> None:
            b = text.encode()
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(b)))
            self.send_header("Connection", "close")
            self.end_headers()
            self.wfile.write(b)

        def do_GET(self):
            if esp.state != "run":
                self.close_connection = True   # đang khởi động lại: không trả lời
                return
            self.reply(200, json.dumps({"device": "iotck-mic", "fw": esp.fw, "rssi": -52, "sketch": 905216,
                                        "uptime_s": int(time.monotonic() - esp.boot_t), "free_sketch": 1310720,
                                        "auth": bool(password)}), "application/json")

        def do_POST(self):
            n = int(self.headers.get("Content-Length") or 0)
            body = self.rfile.read(n)
            if self.path != "/update" or esp.state != "run":
                return self.reply(404, "khong co")
            if password and self.headers.get("X-OTA-Token") != password:
                say("!! OTA: sai mật khẩu")
                return self.reply(401, "sai mat khau OTA (OTA_PASS trong secrets.h)")
            m = re.search(rb"\r\n\r\n(.*)\r\n--[0-9a-zA-Z'()+_,./:=?-]+--\r\n$", body, re.S)
            if not m or m.group(1)[:1] != b"\xe9":
                return self.reply(500, "loi ghi firmware: khong phai anh app")
            data = m.group(1)
            md5 = self.headers.get("X-OTA-MD5", "")
            if md5 and md5 != hashlib.md5(data).hexdigest():
                return self.reply(500, "loi ghi firmware: MD5 Check Failed")
            v = re.search(rb"iot-?ck[\w-]*?-\d+\.\d+", data)   # iot-ck-2.2 (ESP32), iotck-ctrl-esp8266-1.1
            esp.flash_bytes += len(data)
            say(f"OTA: nhận {len(data)} byte qua WiFi ({v.group().decode() if v else 'không rõ phiên bản'}), khởi động lại")
            self.reply(200, "OK")
            if v:
                esp.pending_fw = v.group().decode()
            esp.state = "halted"
            threading.Timer(3.0, esp.press_en).start()

    srv = ThreadingHTTPServer(("127.0.0.1", port), H)
    say(f"OTA qua WiFi giả nghe ở http://127.0.0.1:{port} (web: cổng ota://127.0.0.1:{port})"
        + (f", mật khẩu '{password}'" if password else ""))
    srv.serve_forever()


def main() -> int:
    ap = argparse.ArgumentParser(description="ESP32 #1 giả cho tab Firmware (testfirmware.md)")
    ap.add_argument("--port", type=int, default=7000)
    ap.add_argument("--mode", choices=("uart", "usb"), default="uart",
                    help="uart = như /dev/serial0 (bấm b / r), usb = tự reset như cổng CP2102")
    ap.add_argument("--fw", default="iot-ck-2.2", help="phiên bản firmware 'đang có' trên chip")
    ap.add_argument("--ota", type=int, default=0, help="mở HTTP OTA giả ở cổng này (ESP32 #2 mic, vd 7081)")
    ap.add_argument("--ota-pass", default="", help="mật khẩu OTA (OTA_PASS), trống = không cần")
    args = ap.parse_args()
    esp = FakeEsp(args.mode, args.fw)
    threading.Thread(target=esp.serve, args=(args.port,), daemon=True).start()
    if args.ota:
        threading.Thread(target=serve_ota, args=(esp, args.ota, args.ota_pass), daemon=True).start()
    try:
        for raw in sys.stdin:
            k = raw.strip().lower()
            if k == "b":
                esp.boot(download=True)
            elif k == "r":
                esp.press_en()
            elif k == "s":
                say(f"trạng thái={esp.state} fw={esp.fw} chờ_nạp={esp.pending_fw} cổng_bận={esp.busy} "
                    f"đã_ghi={esp.flash_bytes} byte")
            elif k == "q":
                break
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
