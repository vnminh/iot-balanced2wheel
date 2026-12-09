"""Tab "Firmware" của web: mã nguồn các vi điều khiển trong hệ thống, build và nạp.

  Web ──HTTP /api/fw/...──► Firmware ──► pio run (PlatformIO)  ──► firmware/.pio/build/<env>/*.bin
                                     └─► esptool write_flash ──► ESP32 (cổng USB hoặc /dev/serial0)
  Log của tiến trình con ──WebSocket {"type": "fw_log"/"fw_job"}──► web

Nạp qua /dev/serial0 (dây UART Pi <-> ESP32 RX0/TX0, LINK_UART 0): chính là cổng của ROM bootloader,
không cần laptop. Pi không nối chân EN / IO0 nên người dùng tự đưa ESP32 vào chế độ nạp
(giữ BOOT, nhấn-thả EN, thả BOOT), robotd tạm đóng UART trong lúc nạp rồi mở lại và kiểm tra IMU.
Nạp qua cổng USB cắm vào Pi khi dây Pi còn nối UART0: thả GPIO14 (pinctrl) như scripts/flash_esp32.sh.

Chạy trên laptop (không có ESP32 nối Pi): build + nạp thẳng qua cổng USB (COMx / /dev/ttyUSBx).

Khối điều khiển: 2 board ESP8266 NodeMCU (controller/board_a mic, controller/board_b joystick + TFT), nạp qua cổng
USB của NodeMCU (esptool tự reset vào chế độ nạp), ảnh firmware.bin ghi ở 0x0 (bootloader nằm sẵn trong ảnh).

Nạp qua WiFi (OTA, cổng "ota://<host>[:port]"), cho target có "ota_host": HTTP OTA server trên chip
(vd firmware-mic/src/ota.cpp).
Pi POST firmware.bin (ảnh app) tới http://<host>/update, ESP32 ghi vào phân vùng OTA còn lại rồi tự khởi động lại.
Mật khẩu: OTA_PASS trong secrets.h (hoặc include/secrets.h) của target, hoặc "ota_password" trong cấu hình.
Khối điều khiển ESP8266 có OTA từ firmware 1.1 (controller/*/ota_8266.cpp): ota://iotck-mic-a.local, ota://iotck-ctrl-b.local.
Lần nạp đầu (chip chưa có firmware hỗ trợ OTA) vẫn phải qua USB.
"""
from __future__ import annotations

import asyncio
import configparser
import glob
import hashlib
import importlib.util
import json
import os
import re
import shlex
import shutil
import socket
import sys
import time
import uuid
from collections import deque
from pathlib import Path
from typing import Callable, Optional
from urllib.parse import urlsplit

from aiohttp import web

ANSI = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]")
SRC_EXT = {".h", ".hpp", ".c", ".cpp", ".ino", ".ini", ".txt", ".md", ".csv", ".json", ".example"}
MAX_SRC = 512 * 1024
MAX_BIN = 16 * 1024 * 1024
SAFE_NAME = re.compile(r"[^A-Za-z0-9_.-]+")
OTA = "ota://"

# pi_uart: vi điều khiển nối UART với robotd (tạm đóng UART / thả GPIO14 khi nạp, kiểm tra IMU sau khi nạp)
# main_env: env chạy thật; env khác là firmware test.  require: file cần có trước khi build -> (file mẫu, chuỗi chưa điền)
DEFAULT_TARGETS = [{
    "id": "esp32", "name": "ESP32 #1 · xe", "role": "Cân bằng PID 400 Hz · IMU + bước bánh + siêu âm sang Pi (UART)",
    "chip": "esp32", "project": "../../firmware", "pi_uart": True, "main_env": "main", "require": {},
    "app_offset": 0x10000, "bootloader_offset": 0x1000, "partitions_offset": 0x8000, "otadata_offset": 0xE000,
}] + [{
    # khối điều khiển: ESP8266 NodeMCU cắm USB (laptop hoặc Pi). firmware.bin của ESP8266 chứa luôn bootloader, nạp ở 0x0
    "id": tid, "name": name, "role": role, "chip": "esp8266", "project": f"../../controller/{tid}",
    "pi_uart": False, "main_env": tid, "require": {"secrets.h": ["secrets.h.example", '"TEN_WIFI"']},
    "app_offset": 0x0, "bootloader_offset": None, "partitions_offset": None, "otadata_offset": None,
    "ota_host": f"{dev}.local",   # DEVICE_NAME trong board_x.ino (mDNS), hoặc nhập ota://<IP>
} for tid, name, role, dev in (
    ("board_a", "ESP8266 A · mic", "Khối điều khiển: mic INMP441 → WiFi WebSocket → Pi :8765 (Speech-control)",
     "iotck-mic-a"),
    ("board_b", "ESP8266 B · joystick", "Khối điều khiển: joystick ADS1115 + TFT → WiFi WebSocket → robotd :8080",
     "iotck-ctrl-b"),
)]


def _resolve(base: Path, p: str) -> Path:
    return Path(p) if os.path.isabs(p) else (base / p).resolve()


def is_ota(port: str) -> bool:
    return port.startswith(OTA)


def _ota_addr(port: str) -> tuple[str, int]:
    u = urlsplit("http://" + port[len(OTA):].strip().strip("/"))
    if not u.hostname:
        raise FwError(f"Cổng OTA sai: {port} (vd ota://iotck-mic.local hoặc ota://192.168.1.60)")
    return u.hostname, u.port or 80


def _real(p: str) -> str:
    try:
        return os.path.realpath(p)
    except OSError:
        return p


class FwError(Exception):
    pass


class Firmware:
    def __init__(self, cfg: dict, cfg_dir: Path, robot):
        fc = cfg.get("firmware") or {}
        self.robot = robot
        self.targets: dict = {}
        for t in fc.get("targets") or DEFAULT_TARGETS:
            t = {**DEFAULT_TARGETS[0], **t}
            t["dir"] = _resolve(cfg_dir, t["project"])
            t.setdefault("ota_host", None)
            self.targets[t["id"]] = t
        # vd IOTCK_OTA_HOST=127.0.0.1:7081 cho ESP32 #2 giả (tools/fake_esp32.py --ota, testfirmware.md)
        sim = os.environ.get("IOTCK_OTA_HOST")
        if sim:
            for t in self.targets.values():
                if t["ota_host"]:
                    t["ota_host"] = sim
        self.flash_baud = int(fc.get("flash_baud", 460800))
        self.share_uart0 = bool(fc.get("share_uart0", True))      # dây Pi đang nối UART0 (LINK_UART 0)
        self.release_tx = fc.get("release_tx", "pinctrl set 14 ip pn")
        self.restore_tx = fc.get("restore_tx", "pinctrl set 14 a0 pn")
        # Nạp bằng tay (BOOT + EN): esptool mặc định chỉ thử 7 lần (~5 s), không kịp bấm nút trên xe đã đóng vỏ.
        # 40 lần ~ 30 s: bấm BOOT/EN lúc log hiện "Connecting...." là được (đã thử trên xe 09/12/2026).
        self.manual_attempts = int(fc.get("manual_connect_attempts", 40))
        self.emit: Callable[[dict], None] = lambda m: None
        self.job: Optional[dict] = None
        self.log: deque = deque(maxlen=1500)   # nhật ký build / nạp: [text, cr]
        self.serlog: deque = deque(maxlen=3000)   # Serial monitor: text
        self.bjob: Optional[dict] = None
        self.mjob: Optional[dict] = None
        self._task: Optional[asyncio.Task] = None
        self._proc = None
        self._cancel = False
        self._reset_req = False   # Serial monitor: yêu cầu reset board (luồng đọc cổng thực hiện)

    # ------------------------------------------------------------ công cụ
    @staticmethod
    def pio_path() -> Optional[str]:
        p = shutil.which("pio") or shutil.which("platformio")
        if p:
            return p
        penv = Path.home() / ".platformio" / "penv"
        venv = Path(sys.executable).parent   # pip install platformio trong venv của robotd (systemd không có PATH venv)
        for c in (venv / "pio", venv / "pio.exe", penv / "bin" / "pio", penv / "Scripts" / "pio.exe"):
            if c.is_file():
                return str(c)
        return None

    @staticmethod
    def esptool() -> tuple[Optional[list], str]:
        mock = os.environ.get("IOTCK_ESPTOOL")   # vd tools/mock_esptool.py: nạp giả lập (testfirmware.md)
        if mock:
            return [sys.executable, str(Path(mock).resolve())], f"MÔ PHỎNG ({Path(mock).name})"
        if importlib.util.find_spec("esptool"):
            try:
                from importlib.metadata import version
                ver = version("esptool")
            except Exception:
                ver = "?"
            return [sys.executable, "-m", "esptool"], f"esptool {ver}"
        # esptool đi kèm PlatformIO
        for c in glob.glob(str(Path.home() / ".platformio" / "packages" / "tool-esptoolpy*" / "esptool.py")):
            return [sys.executable, c], "esptool (PlatformIO)"
        return None, ""

    def ports(self) -> list:
        out, seen = [], set()
        link_port = self.robot.cfg["serial"].get("port")
        link_real = _real(link_port) if link_port else None
        try:
            from serial.tools import list_ports
            for p in list_ports.comports():
                if p.device.startswith("/dev/ttyS") and not p.vid and _real(p.device) != link_real:
                    continue   # cổng ảo của SoC
                r = _real(p.device)
                seen.add(r)
                out.append({"device": p.device, "desc": p.description if p.description != "n/a" else "",
                            "usb": bool(p.vid), "link": r == link_real})
        except Exception:
            pass
        if link_port and (os.path.exists(link_port) or "://" in link_port):   # socket://: ESP32 giả
            for o in out:   # /dev/serial0 thay cho ttyAMA0: tên quen thuộc hơn
                if o["link"]:
                    o["device"] = link_port
            if link_real not in seen:
                out.append({"device": link_port, "desc": "", "usb": False, "link": True})
        for o in out:
            if o["link"]:
                o["desc"] = "ESP32 giả, UART của robotd" if "://" in o["device"] else "UART Pi ↔ ESP32 RX0/TX0 (robotd)"
        out.sort(key=lambda o: (not o["usb"], o["device"]))
        return out

    # ---------------------------------------------------------- mã nguồn
    def target(self, tid: str) -> dict:
        t = self.targets.get(tid)
        if not t:
            raise FwError(f"Không có vi điều khiển '{tid}'")
        return t

    def envs(self, t: dict) -> tuple[list, str]:
        ini = t["dir"] / "platformio.ini"
        if not ini.is_file():
            return [], ""
        text = ini.read_text(encoding="utf-8", errors="replace")
        desc = {m.group(1): m.group(2).strip() for m in re.finditer(r"-e\s+(\S+)\b.*?\s{2,}(\S.*)$", text, re.M)}
        cp = configparser.ConfigParser(interpolation=None, strict=False, inline_comment_prefixes=(";",))
        try:
            cp.read_string(text)
        except configparser.Error:
            return [], ""
        names = [s[4:] for s in cp.sections() if s.startswith("env:")]
        default = cp.get("platformio", "default_envs", fallback="").split(",")[0].strip() or (names[0] if names else "")
        return [{"name": n, "desc": desc.get(n, "")} for n in names], default

    def files(self, t: dict) -> list:
        root, out = t["dir"], []
        if not root.is_dir():
            return out
        for d, dirs, fnames in os.walk(root):
            dirs[:] = sorted(x for x in dirs if not x.startswith("."))
            for f in sorted(fnames):
                p = Path(d) / f
                if p.suffix in SRC_EXT and not f.startswith("."):
                    st = p.stat()
                    if st.st_size <= MAX_SRC:
                        out.append({"path": p.relative_to(root).as_posix(), "size": st.st_size})
        return out

    def _src(self, t: dict, rel: str) -> Path:
        root = t["dir"].resolve()
        p = (root / rel).resolve()
        if root not in p.parents or any(x.startswith(".") for x in p.relative_to(root).parts) or p.suffix not in SRC_EXT:
            raise FwError("Đường dẫn không hợp lệ")
        return p

    def read_src(self, t: dict, rel: str) -> str:
        p = self._src(t, rel)
        if not p.is_file():
            raise FwError("Không có file")
        if p.stat().st_size > MAX_SRC:
            raise FwError("File quá lớn")
        return p.read_text(encoding="utf-8", errors="replace")

    def save_src(self, t: dict, rel: str, text: str) -> None:
        if self.busy():
            raise FwError("Đang build / nạp, lưu sau")
        p = self._src(t, rel)
        if len(text.encode()) > MAX_SRC:
            raise FwError("File quá lớn")
        old = p.read_bytes() if p.is_file() else b""
        if old:   # bản sao trước khi sửa (trên Pi không có git)
            bk = t["dir"] / ".pio" / "backup"
            bk.mkdir(parents=True, exist_ok=True)
            (bk / f"{rel.replace('/', '__')}.{time.strftime('%Y%m%d_%H%M%S')}").write_bytes(old)
        text = text.replace("\r\n", "\n")
        if b"\r\n" in old:
            text = text.replace("\n", "\r\n")
        p.write_bytes(text.encode("utf-8"))

    # ------------------------------------------------------------ ảnh nạp
    def _upload_dir(self, t: dict) -> Path:
        return t["dir"] / ".pio" / "uploads"

    def _bin_kind(self, p: Path, t: dict) -> tuple[str, Optional[int]]:
        with open(p, "rb") as f:
            head = f.read(0x1001)
        if head[:1] == b"\xe9":
            return "app", t["app_offset"]
        if len(head) > 0x1000 and head[0x1000:0x1001] == b"\xe9":
            return "merged", 0
        return "unknown", None

    def images(self, t: dict) -> list:
        out = []
        envs, _ = self.envs(t)
        b = t["dir"] / ".pio" / "build"
        for e in envs:
            f = b / e["name"] / "firmware.bin"
            if f.is_file():
                st = f.stat()
                out.append({"id": f"build:{e['name']}", "name": f"build · {e['name']}", "size": st.st_size,
                            "mtime": st.st_mtime, "kind": "app", "offset": t["app_offset"],
                            "full": (b / e["name"] / "bootloader.bin").is_file() and (b / e["name"] / "partitions.bin").is_file()})
        u = self._upload_dir(t)
        if u.is_dir():
            for f in sorted(u.glob("*.bin"), key=lambda x: x.stat().st_mtime, reverse=True):
                st = f.stat()
                kind, off = self._bin_kind(f, t)
                out.append({"id": f"upload:{f.name}", "name": f"tải lên · {f.name}", "size": st.st_size,
                            "mtime": st.st_mtime, "kind": kind, "offset": off, "full": False})
        return out

    async def save_upload(self, t: dict, request: web.Request) -> dict:
        reader = await request.multipart()
        field = await reader.next()
        while field is not None and field.name != "file":
            field = await reader.next()
        if field is None:
            raise FwError("Thiếu file")
        name = SAFE_NAME.sub("_", Path(field.filename or "firmware.bin").name)[:60]
        if not name.lower().endswith(".bin"):
            raise FwError("Chỉ nhận file .bin")
        u = self._upload_dir(t)
        u.mkdir(parents=True, exist_ok=True)
        dst, tmp, size = u / name, u / (name + ".part"), 0
        with open(tmp, "wb") as f:
            while chunk := await field.read_chunk(65536):
                size += len(chunk)
                if size > MAX_BIN:
                    f.close()
                    tmp.unlink(missing_ok=True)
                    raise FwError("File quá 16 MB")
                f.write(chunk)
        if size < 256:
            tmp.unlink(missing_ok=True)
            raise FwError("File quá nhỏ, không phải firmware")
        os.replace(tmp, dst)
        kind, off = self._bin_kind(dst, t)
        return {"id": f"upload:{name}", "kind": kind, "offset": off, "size": size}

    def _flash_pairs(self, t: dict, image: str, full: bool, offset: Optional[int]) -> list:
        kind, _, name = image.partition(":")
        if kind == "build":
            d = t["dir"] / ".pio" / "build" / name
            app = d / "firmware.bin"
            if not app.is_file():
                raise FwError(f"Chưa build env '{name}'")
            if not full or t.get("bootloader_offset") is None:   # ESP8266: firmware.bin đã có bootloader
                return [(t["app_offset"], app)]
            pairs = [(t["bootloader_offset"], d / "bootloader.bin"), (t["partitions_offset"], d / "partitions.bin")]
            for _, f in pairs:
                if not f.is_file():
                    raise FwError(f"Thiếu {f.name}: build lại")
            boot_app0 = glob.glob(str(Path.home() / ".platformio" / "packages" / "framework-arduinoespressif32*"
                                      / "tools" / "partitions" / "boot_app0.bin"))
            if boot_app0:
                pairs.append((t["otadata_offset"], Path(boot_app0[0])))
            return pairs + [(t["app_offset"], app)]
        if kind == "upload":
            f = self._upload_dir(t) / SAFE_NAME.sub("_", name)
            if not f.is_file():
                raise FwError("Không còn file đã tải lên")
            if offset is None:
                offset = self._bin_kind(f, t)[1]
            if offset is None:
                raise FwError("Không nhận ra loại file .bin: nhập địa chỉ nạp")
            return [(offset, f)]
        raise FwError("Chưa chọn file nạp")

    def delete_upload(self, t: dict, name: str) -> None:
        f = self._upload_dir(t) / SAFE_NAME.sub("_", name)
        if f.is_file():
            f.unlink()

    # ---------------------------------------------------------------- job
    def busy(self) -> bool:
        return self._task is not None and not self._task.done()

    def info(self) -> dict:
        esp, esp_ver = self.esptool()
        targets = []
        for t in self.targets.values():
            envs, default = self.envs(t)
            targets.append({"id": t["id"], "name": t["name"], "role": t.get("role", ""), "chip": t["chip"],
                            "dir": str(t["dir"]), "exists": t["dir"].is_dir(), "envs": envs, "default_env": default,
                            "images": self.images(t), "app_offset": t["app_offset"], "pi_uart": t["pi_uart"],
                            "main_env": t["main_env"], "ota": OTA + t["ota_host"] if t["ota_host"] else None,
                            "missing": [r for r in (t.get("require") or {}) if not (t["dir"] / r).is_file()]})
        return {"targets": targets, "ports": self.ports(), "flash_baud": self.flash_baud,
                "tools": {"pio": self.pio_path(), "esptool": esp_ver if esp else None},
                "link": {"port": self.robot.cfg["serial"].get("port") or None, "open": bool(self.robot.link),
                         "imu_rate": round(self.robot.imu_rate, 1)},
                # job: tác vụ hiện tại / gần nhất (mọi loại); bjob: build / nạp / đọc chip gần nhất; mjob: Serial gần nhất
                "job": self.job, "bjob": self.bjob, "mjob": self.mjob,
                "log": list(self.log)[-400:], "serlog": list(self.serlog)[-600:]}

    def _line(self, text: str, cr: bool = False) -> None:
        """Nhật ký build / nạp."""
        text = ANSI.sub("", text).rstrip()
        if cr and self.log and self.log[-1][1]:
            self.log[-1] = [text, True]
        else:
            self.log.append([text, cr])
        self.emit({"type": "fw_log", "line": text, "cr": cr})

    def _ser_line(self, text: str) -> None:
        """Serial monitor: bộ nhớ riêng, không đẩy trôi nhật ký build / nạp."""
        self.serlog.append(text)
        self.emit({"type": "fw_ser", "line": text})

    def _start(self, kind: str, title: str, coro) -> dict:
        if self.busy():
            coro.close()
            raise FwError("Đang có tác vụ khác, chờ xong hoặc huỷ")
        self._cancel = False
        self.job = {"kind": kind, "title": title, "state": "running", "started": time.time(), "ended": None}
        if kind == "monitor":
            self.mjob = self.job
        else:
            self.log.clear()
            self.bjob = self.job
        self.emit({"type": "fw_job", "job": self.job, "reset": kind != "monitor"})
        self._task = asyncio.create_task(self._wrap(coro))
        return self.job

    async def _wrap(self, coro) -> None:
        monitor = self.job["kind"] == "monitor"   # Serial monitor: "Dừng" là kết thúc bình thường
        out = self._ser_line if monitor else self._line
        state = "error"
        try:
            state = "ok" if await coro else ("cancelled" if self._cancel else "error")
        except FwError as e:
            out(f"✗ {e}")
        except Exception as e:   # lỗi bất ngờ vẫn phải kết thúc job
            out(f"✗ Lỗi: {type(e).__name__}: {e}")
        finally:
            if self._cancel and not monitor:
                state = "cancelled"
            self.job = {**self.job, "state": state, "ended": time.time()}
            if monitor:
                self.mjob = self.job
            else:
                self.bjob = self.job
                self._line({"ok": "✓ Xong", "cancelled": "■ Đã huỷ", "error": "✗ Thất bại"}[state])
            self.emit({"type": "fw_job", "job": self.job})

    def cancel(self) -> None:
        if not self.busy():
            return
        self._cancel = True
        if self._proc and self._proc.returncode is None:
            try:
                self._proc.terminate()
            except ProcessLookupError:
                pass

    async def _exec(self, cmd: list, cwd: Optional[Path] = None, force: bool = False) -> int:
        if self._cancel and not force:
            return -1
        self._line("$ " + " ".join(shlex.quote(str(c)) for c in cmd))
        env = {**os.environ, "PYTHONUNBUFFERED": "1", "PYTHONIOENCODING": "utf-8", "PLATFORMIO_FORCE_ANSI": "false"}
        try:
            proc = await asyncio.create_subprocess_exec(*[str(c) for c in cmd], cwd=str(cwd) if cwd else None, env=env,
                                                        stdin=asyncio.subprocess.DEVNULL,
                                                        stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.STDOUT)
        except OSError as e:
            raise FwError(f"Không chạy được {cmd[0]}: {e}")
        self._proc = proc
        buf = b""
        while True:
            chunk = await proc.stdout.read(4096)
            buf += chunk
            # tách dòng theo \n và \r (thanh tiến trình của esptool / pio dùng \r)
            while True:
                m = re.search(rb"\r\n|\n|\r", buf)
                if not m or (m.group() == b"\r" and m.end() == len(buf) and chunk):
                    break   # \r ở cuối buffer: có thể \n tới ở khối sau
                line, sep, buf = buf[:m.start()], m.group(), buf[m.end():]
                if line.strip():
                    self._line(line.decode("utf-8", "replace"), cr=sep == b"\r")
            if not chunk:
                break
        if buf.strip():
            self._line(buf.decode("utf-8", "replace"))
        rc = await proc.wait()
        self._proc = None
        if rc and not self._cancel:
            self._line(f"(mã thoát {rc})")
        return rc

    # ------------------------------------------------------------- build
    def start_build(self, t: dict, env: str, then_flash: Optional[dict] = None) -> dict:
        envs, _ = self.envs(t)
        if env not in [e["name"] for e in envs]:
            raise FwError(f"Không có env '{env}' trong platformio.ini")
        pio = self.pio_path()
        if not pio:
            raise FwError("Chưa cài PlatformIO (pio). Cài: pip install platformio — hoặc build trên laptop rồi tải file .bin lên")
        if then_flash:
            self._check_flash(then_flash)
        self._check_require(t)

        async def run():
            self._line(f"Build {t['name']} · env {env} · {t['dir']}")
            if await self._exec([pio, "run", "-d", t["dir"], "-e", env]) != 0:
                return False
            self.emit({"type": "fw_images"})
            if then_flash:
                return await self._flash(t, **{**then_flash, "image": f"build:{env}"})
            return True
        return self._start("build", f"Build {env}" + (" + nạp" if then_flash else ""), run())

    def _check_require(self, t: dict) -> None:
        """vd firmware-mic cần include/secrets.h (WiFi, không có trên git / không được deploy lên Pi)."""
        for rel, (example, placeholder) in (t.get("require") or {}).items():
            p, ex = t["dir"] / rel, t["dir"] / example
            if not p.is_file():
                if not ex.is_file():
                    raise FwError(f"Thiếu {rel}")
                shutil.copyfile(ex, p)
                self.emit({"type": "fw_images"})   # web tải lại cây mã nguồn
                raise FwError(f"Đã tạo {rel} từ {example}: mở file đó, điền thông tin rồi build lại")
            if placeholder and placeholder in p.read_text(encoding="utf-8", errors="replace"):
                raise FwError(f"Chưa điền {rel} (còn {placeholder})")

    # -------------------------------------------------------------- nạp
    def _check_flash(self, a: dict) -> None:
        if not a.get("port"):
            raise FwError("Chưa chọn cổng nạp")
        if is_ota(a["port"]):
            _ota_addr(a["port"])
            if a.get("full"):
                raise FwError("Nạp qua WiFi chỉ ghi phần app, không ghi được bootloader / bảng phân vùng: bỏ tích "
                              "'Nạp đầy đủ' hoặc nạp qua USB")
            return
        if not self.esptool()[0]:
            raise FwError("Chưa cài esptool: pip install esptool")

    def start_flash(self, t: dict, image: str, port: str, baud: int, manual: bool, full: bool,
                    offset: Optional[int]) -> dict:
        a = {"port": port, "baud": baud, "manual": manual, "full": full, "offset": offset}
        self._check_flash(a)
        self._flash_pairs(t, image, full, offset)   # báo lỗi ngay nếu thiếu file
        return self._start("flash", f"Nạp {image.partition(':')[2]} → {port}", self._flash(t, image=image, **a))

    def start_chip(self, t: dict, port: str, baud: int, manual: bool) -> dict:
        self._check_flash({"port": port})
        if is_ota(port):
            return self._start("chip", f"Hỏi {t['name']} qua WiFi", self._ota_probe(t, port))
        return self._start("chip", f"Đọc chip qua {port}",
                           self._with_port(t, port, baud, manual, ["flash_id"], verify=False))

    async def _flash(self, t: dict, image: str, port: str, baud: int, manual: bool, full: bool,
                     offset: Optional[int]) -> bool:
        if is_ota(port):
            return await self._flash_ota(t, image, port, offset)
        pairs = self._flash_pairs(t, image, full, offset)
        for off, f in pairs:
            self._line(f"  0x{off:05x}  {f.name}  ({f.stat().st_size / 1024:.0f} kB)")
        args = ["write_flash", "-z"] + [x for off, f in pairs for x in (f"0x{off:x}", str(f))]
        verify = t["pi_uart"] and (image == f"build:{t['main_env']}" or image.startswith("upload:"))
        return await self._with_port(t, port, baud, manual, args, verify=verify)

    async def _with_port(self, t: dict, port: str, baud: int, manual: bool, args: list, verify: bool) -> bool:
        """Chạy esptool trên cổng `port`: tạm đóng UART của robotd nếu dùng chung, mở lại sau đó."""
        rob, loop = self.robot, asyncio.get_running_loop()
        link_port = rob.cfg["serial"].get("port") or ""
        same = bool(link_port) and _real(port) == _real(link_port)
        paused = released = ok = False
        try:
            # ESP32 khác (mic) cắm USB vào Pi: không đụng tới UART của xe
            if rob.link and (same or (self.share_uart0 and t["pi_uart"])):
                self._line("Tạm đóng UART robotd ↔ ESP32 (xe dừng, SLAM không nhận IMU trong lúc nạp)")
                paused = await loop.run_in_executor(None, rob.pause_link)
            if paused and not same and self.release_tx and shutil.which(self.release_tx.split()[0]):
                self._line("Thả GPIO14 (TX của Pi) để cổng USB nạp được")
                released = await self._exec(shlex.split(self.release_tx)) == 0
            chip = t["chip"].upper()
            if manual:
                self._line(f"▶ Khi log hiện \"Connecting....\" (chờ tối đa ~{self.manual_attempts * 3 // 4} s): "
                           f"giữ BOOT → nhấn-thả EN (RST) → thả BOOT. Đèn xanh trên {chip} tắt = đã vào chế độ nạp")
            esp, ver = self.esptool()
            m = re.search(r"esptool (\d+)\.", ver)
            # esptool 5.x đổi tên tham số sang gạch ngang (tên cũ vẫn chạy nhưng in cảnh báo)
            n = (lambda s: s.replace("_", "-")) if m and int(m.group(1)) >= 5 else (lambda s: s)
            cmd = esp + ["--chip", t["chip"], "--port", port, "--baud", str(baud),
                         "--before", n("no_reset" if manual else "default_reset"), "--after", n("hard_reset")]
            if manual:
                cmd += ["--connect-attempts", str(self.manual_attempts)]
            cmd += [n(args[0])] + args[1:]
            ok = await self._exec(cmd) == 0
            if ok and manual and args[0] == "write_flash":   # args giữ tên cũ, cmd mới đổi
                self._line(f"Nạp xong: NHẤN EN (RST) trên {chip} để chạy firmware mới")
            if not ok and not self._cancel:
                self._line(f"Gợi ý: kiểm tra cổng (đúng board {chip}? cáp USB có dây dữ liệu?), đưa chip vào chế độ nạp "
                           f"(BOOT + EN)" + (", hoặc giảm baud xuống 115200" if baud > 115200 else ""))
            return ok
        finally:
            if released:
                self._line("Trả GPIO14 về TXD")
                if await self._exec(shlex.split(self.restore_tx), force=True) != 0:
                    self._line(f"✗ Không trả được GPIO14. Trên Pi chạy: {self.restore_tx}")
            if paused:
                await asyncio.sleep(0.5)
                if await loop.run_in_executor(None, rob.resume_link):
                    self._line("Đã mở lại UART robotd ↔ ESP32")
                    if verify and ok and not self._cancel:
                        await self._verify()
                else:
                    self._line(f"✗ Không mở lại được UART: {rob.link_error}")

    async def _verify(self) -> None:
        rob = self.robot
        self._line("Chờ ESP32 khởi động và gửi IMU (tối đa 20 s, hiệu chỉnh gyro ~2 s: để xe nằm yên)…")
        t0 = time.monotonic()
        n0 = rob.link.stats["imu"] if rob.link else 0
        asked = False
        while time.monotonic() - t0 < 20 and not self._cancel:
            await asyncio.sleep(0.5)
            link = rob.link
            if not link:
                break
            if link.stats["imu"] - n0 > 200:
                if not asked:
                    link.send_line("INFO")
                    asked = True
                    await asyncio.sleep(0.4)
                info = next((x for x in reversed(rob.texts) if "INFO:" in x), "")
                self._line(f"✓ ESP32 đang gửi IMU {rob.imu_rate:.0f} Hz · trạng thái {link.robot_state}"
                           + (f" · {info.split('INFO:', 1)[1]}" if info else ""))
                return
        self._line("! Chưa thấy IMU từ ESP32: nhấn EN trên ESP32, kiểm tra dây UART / nguồn MPU-6050")


    # ------------------------------------------------------ Serial monitor
    def start_monitor(self, t: dict, port: str, baud: int, reset: bool) -> dict:
        """Mở cổng serial của board và đưa mọi dòng Serial.print vào nhật ký (như pio device monitor)."""
        if not port or is_ota(port):
            raise FwError("Serial monitor cần cổng USB / serial (COMx, /dev/ttyUSBx), không dùng được với WiFi OTA")
        link_port = self.robot.cfg["serial"].get("port") or ""
        if link_port and self.robot.link and _real(port) == _real(link_port):
            raise FwError("Cổng này là UART của robotd (đang nhận IMU từ ESP32 #1): không mở Serial monitor được")
        self._reset_req = reset
        return self._start("monitor", f"Serial {port} · {baud} baud", self._monitor(port, baud))

    def monitor_reset(self) -> None:
        if not (self.busy() and self.job and self.job["kind"] == "monitor"):
            raise FwError("Serial monitor chưa mở")
        self._reset_req = True

    async def stop_monitor(self) -> None:
        """Build / nạp / đọc chip cần cổng: tự đóng Serial monitor trước."""
        if self.busy() and self.job and self.job["kind"] == "monitor":
            self.cancel()
            try:
                await asyncio.wait_for(asyncio.shield(self._task), 3)
            except asyncio.TimeoutError:
                pass

    @staticmethod
    def _clean(raw: bytes) -> str:
        s = raw.decode("utf-8", "replace")
        s = re.sub(r"[\x00-\x08\x0b-\x1f\x7f]", "", s).rstrip()
        bad = s.count("�")
        if bad and bad * 3 >= len(s):   # ROM bootloader ESP8266 in ở 74880 baud: thành byte rác ở 115200
            return "·· (byte rác lúc khởi động: ROM in ở 74880 baud, bình thường) ··"
        return s

    async def _monitor(self, port: str, baud: int) -> bool:
        try:
            import serial
        except ImportError:
            raise FwError("Thiếu pyserial: pip install pyserial")
        loop = asyncio.get_running_loop()

        def emit(text: str) -> None:
            loop.call_soon_threadsafe(self._ser_line, text)

        def run() -> Optional[str]:
            try:
                ser = serial.serial_for_url(port, do_not_open=True, baudrate=baud, timeout=0.1)
                # NodeMCU / ESP32 DevKit: DTR và RTS đều nhả = chip chạy bình thường (không reset, không vào chế độ nạp)
                ser.dtr = False
                ser.rts = False
                ser.open()
            except (serial.SerialException, ValueError, OSError) as e:
                return (f"Không mở được {port}: {e}. Cổng đang bị chương trình khác giữ (Arduino IDE, "
                        f"pio device monitor)? Hoặc board đã bị rút")
            emit(f"── Serial {port} · {baud} baud ── (nạp / build sẽ tự đóng cổng)")
            buf, last = b"", time.monotonic()
            try:
                while not self._cancel:
                    if self._reset_req:
                        self._reset_req = False
                        emit("↻ Reset board (RTS kéo EN xuống 0,1 s)")
                        ser.dtr = False
                        ser.rts = True
                        time.sleep(0.1)
                        ser.rts = False
                    data = ser.read(ser.in_waiting or 1)
                    now = time.monotonic()
                    if data:
                        buf += data
                        last = now
                        *lines, buf = re.split(rb"\r?\n", buf)
                        for ln in lines:
                            if ln.strip():
                                emit(self._clean(ln))
                    if buf and (len(buf) > 2000 or now - last > 0.3):   # dòng không có \n (vd prompt)
                        if buf.strip():
                            emit(self._clean(buf))
                        buf = b""
            except (serial.SerialException, OSError) as e:
                return f"Mất cổng {port} ({e}): board bị rút cáp hoặc khởi động lại cổng USB"
            finally:
                ser.close()
            return None

        err = await loop.run_in_executor(None, run)
        if err:
            raise FwError(err)
        self._ser_line(f"■ Đã đóng cổng Serial {port}")
        return True

    # ------------------------------------------------------- nạp qua WiFi
    def _ota_token(self, t: dict) -> str:
        if t.get("ota_password") is not None:
            return str(t["ota_password"])
        for sec in (t["dir"] / "secrets.h", t["dir"] / "include" / "secrets.h"):   # ESP8266: thư mục gốc; PlatformIO: include/
            if sec.is_file():
                m = re.search(r'^\s*#define\s+OTA_PASS\s+"([^"]*)"', sec.read_text(encoding="utf-8", errors="replace"),
                              re.M)
                if m:
                    return m.group(1)
        return ""

    async def _http(self, port: str, method: str, path: str, headers: Optional[dict] = None,
                    body: Optional[list] = None, timeout: float = 8) -> tuple[int, str]:
        """HTTP/1.1 tối giản (asyncio streams) để báo tiến trình khi gửi. body: các khối bytes."""
        host, p = _ota_addr(port)
        loop = asyncio.get_running_loop()
        try:
            await asyncio.wait_for(loop.getaddrinfo(host, p, type=socket.SOCK_STREAM), 8)
        except (OSError, asyncio.TimeoutError):
            raise FwError(f"Không tìm thấy {host} trong mạng: board chưa bật / chưa nối WiFi / khác mạng LAN, hoặc máy này "
                          f"không phân giải được mDNS. Thử nhập IP: Cổng → Nhập cổng khác… → ota://192.168.x.x "
                          f"(IP của board: xem tab Serial lúc board khởi động, dòng 'WiFi OK, IP ...')")
        try:
            reader, writer = await asyncio.wait_for(asyncio.open_connection(host, p), 6)
        except (OSError, asyncio.TimeoutError) as e:
            raise FwError(f"Không kết nối được {host}:{p} ({e.__class__.__name__}). Nếu board đang chạy firmware chưa có "
                          f"OTA (lần đầu) thì phải nạp qua USB một lần")
        try:
            total = sum(len(b) for b in body) if body is not None else 0
            h = {"Host": host, "Connection": "close", **(headers or {})}
            if body is not None:
                h["Content-Length"] = str(total)
            writer.write((f"{method} {path} HTTP/1.1\r\n" + "".join(f"{k}: {v}\r\n" for k, v in h.items())
                          + "\r\n").encode())
            if body is not None:
                sent, last_pct, t0 = 0, -1, time.monotonic()
                for part in body:
                    for i in range(0, len(part), 4096):
                        if self._cancel:
                            raise FwError("Đã huỷ: board bỏ phần đã nhận và giữ firmware cũ")
                        chunk = part[i:i + 4096]
                        writer.write(chunk)
                        await asyncio.wait_for(writer.drain(), 20)
                        sent += len(chunk)
                        pct = sent * 100 // total
                        if pct != last_pct:
                            last_pct = pct
                            kbps = sent / 1024 / max(time.monotonic() - t0, 1e-3)
                            self._line(f"Gửi qua WiFi... {sent // 1024}/{total // 1024} kB ({pct} %) · {kbps:.0f} kB/s",
                                       cr=True)
                self._line("Đã gửi hết, board đang kiểm tra và ghi firmware...")
            head = await asyncio.wait_for(reader.readuntil(b"\r\n\r\n"), timeout)
            lines = head.decode("latin-1").split("\r\n")
            status = int(lines[0].split()[1])
            n = next((int(x.split(":", 1)[1]) for x in lines[1:] if x.lower().startswith("content-length:")), None)
            data = await asyncio.wait_for(reader.readexactly(n) if n is not None else reader.read(), timeout)
            return status, data.decode("utf-8", "replace").strip()
        except asyncio.IncompleteReadError as e:
            return 0, e.partial.decode("utf-8", "replace")
        except (OSError, asyncio.TimeoutError, ValueError, IndexError, asyncio.LimitOverrunError) as e:
            raise FwError(f"Mất kết nối với ESP32 ({e.__class__.__name__}: {e})")
        finally:
            writer.close()
            try:
                await writer.wait_closed()
            except OSError:
                pass

    async def _ota_info(self, port: str) -> dict:
        status, text = await self._http(port, "GET", "/")
        if status != 200:
            raise FwError(f"Board trả lời {status}: {text[:200]} (không phải firmware có OTA?)")
        try:
            return json.loads(text)
        except ValueError:
            raise FwError(f"{port} không phải board có OTA (trả lời: {text[:120]})")

    async def _ota_probe(self, t: dict, port: str) -> bool:
        self._line(f"Hỏi {port} ({':'.join(map(str, _ota_addr(port)))}) qua WiFi")
        i = await self._ota_info(port)
        self._line(f"✓ {i.get('device', '?')} · firmware {i.get('fw', '?')} · chạy {i.get('uptime_s', 0)} s · "
                   f"RSSI {i.get('rssi', '?')} dBm · app {i.get('sketch', 0) // 1024} kB, phân vùng OTA còn "
                   f"{i.get('free_sketch', 0) // 1024} kB · {'có' if i.get('auth') else 'không'} mật khẩu OTA")
        return True

    async def _flash_ota(self, t: dict, image: str, port: str, offset: Optional[int]) -> bool:
        pairs = self._flash_pairs(t, image, False, offset)
        (off, f), = pairs
        if off != t["app_offset"] or self._bin_kind(f, t)[0] != "app":
            raise FwError(f"Nạp qua WiFi chỉ nhận ảnh app (firmware.bin, ghi ở 0x{t['app_offset']:x}): ảnh gộp / "
                          "bootloader phải nạp qua USB")
        data = f.read_bytes()
        self._line(f"  {f.name}  ({len(data) / 1024:.0f} kB)  md5 {hashlib.md5(data).hexdigest()}")
        i = await self._ota_info(port)
        old = i.get("fw", "?")
        self._line(f"{t['chip'].upper()} {i.get('device', '?')} đang chạy {old}, phân vùng OTA còn {i.get('free_sketch', 0) // 1024} kB")
        if i.get("free_sketch") and len(data) > i["free_sketch"]:
            raise FwError(f"File {len(data) // 1024} kB lớn hơn phân vùng OTA ({i['free_sketch'] // 1024} kB)")
        token = self._ota_token(t)
        if i.get("auth") and not token:
            raise FwError("Board yêu cầu mật khẩu OTA nhưng secrets.h trên máy chạy robotd chưa có OTA_PASS: thêm "
                          "#define OTA_PASS \"...\" (giống lúc build firmware đang chạy)")
        b = uuid.uuid4().hex
        pre = (f"--{b}\r\nContent-Disposition: form-data; name=\"firmware\"; filename=\"{f.name}\"\r\n"
               f"Content-Type: application/octet-stream\r\n\r\n").encode()
        post = f"\r\n--{b}--\r\n".encode()
        status, text = await self._http(port, "POST", "/update", body=[pre, data, post], timeout=60, headers={
            "Content-Type": f"multipart/form-data; boundary={b}", "X-OTA-Token": token,
            "X-OTA-MD5": hashlib.md5(data).hexdigest()})
        if status != 200:
            raise FwError(f"Board từ chối ({status}): {text[:200] or 'không trả lời'}")
        self._line("✓ Board đã ghi xong, đang khởi động lại vào firmware mới")
        # chờ ESP32 khởi động lại, nối WiFi và trả lời
        await asyncio.sleep(3)
        t0 = time.monotonic()
        while time.monotonic() - t0 < 25 and not self._cancel:
            try:
                i = await self._ota_info(port)
                self._line(f"✓ {i.get('device', '?')} đã chạy lại: firmware {old} → {i.get('fw', '?')}")
                return True
            except FwError:
                await asyncio.sleep(1.5)
        self._line("! Chưa thấy board trả lời sau khi khởi động lại (WiFi chậm?). Bấm 'Đọc chip' để hỏi lại")
        return True


# =================================================================== HTTP
def add_routes(app: web.Application, fw: Firmware) -> None:
    def err(e: Exception, status: int = 400):
        return web.json_response({"ok": False, "msg": str(e)}, status=status)

    def handler(fn):
        async def h(request: web.Request):
            try:
                t = fw.target(request.match_info["tid"]) if "tid" in request.match_info else None
                return await fn(request, t)
            except FwError as e:
                return err(e)
            except (ValueError, KeyError, TypeError) as e:
                return err(FwError(f"Yêu cầu sai: {e}"))
        return h

    async def body(request) -> dict:
        try:
            d = await request.json()
        except ValueError:
            raise FwError("JSON sai")
        if not isinstance(d, dict):
            raise FwError("JSON sai")
        return d

    def opt_offset(v) -> Optional[int]:
        if v in (None, ""):
            return None
        o = int(str(v), 0)
        if o < 0 or o >= 16 * 1024 * 1024 or o % 0x1000:
            raise FwError("Địa chỉ nạp phải chia hết cho 0x1000")
        return o

    def flash_args(d: dict) -> dict:
        return {"port": str(d.get("port", "")), "baud": max(9600, min(2000000, int(d.get("baud") or fw.flash_baud))),
                "manual": bool(d.get("manual")), "full": bool(d.get("full")), "offset": opt_offset(d.get("offset"))}

    @handler
    async def info(_r, _t):
        return web.json_response(fw.info())

    @handler
    async def files(_r, t):
        return web.json_response(fw.files(t))

    @handler
    async def serial_clear(_r, _t):
        fw.serlog.clear()
        return web.json_response({"ok": True})

    @handler
    async def file_get(r, t):
        return web.Response(text=fw.read_src(t, r.query.get("path", "")), headers={"Cache-Control": "no-store"})

    @handler
    async def file_put(r, t):
        fw.save_src(t, r.query.get("path", ""), await r.text())
        return web.json_response({"ok": True})

    @handler
    async def upload(r, t):
        return web.json_response({"ok": True, **await fw.save_upload(t, r)})

    @handler
    async def upload_del(r, t):
        fw.delete_upload(t, r.match_info["name"])
        return web.json_response({"ok": True})

    @handler
    async def build(r, t):
        d = await body(r)
        then = flash_args(d) if d.get("flash") else None
        if then:
            then["offset"] = None
        await fw.stop_monitor()
        return web.json_response({"ok": True, "job": fw.start_build(t, str(d.get("env", "")), then)})

    @handler
    async def flash(r, t):
        d = await body(r)
        a = flash_args(d)
        await fw.stop_monitor()
        return web.json_response({"ok": True, "job": fw.start_flash(t, str(d.get("image", "")), **a)})

    @handler
    async def chip(r, t):
        a = flash_args(await body(r))
        await fw.stop_monitor()
        return web.json_response({"ok": True, "job": fw.start_chip(t, a["port"], a["baud"], a["manual"])})

    @handler
    async def monitor(r, t):
        d = await body(r)
        baud = max(300, min(2000000, int(d.get("baud") or 115200)))
        return web.json_response({"ok": True, "job": fw.start_monitor(t, str(d.get("port", "")), baud,
                                                                      bool(d.get("reset", True)))})

    @handler
    async def monitor_reset(_r, _t):
        fw.monitor_reset()
        return web.json_response({"ok": True})

    @handler
    async def cancel(_r, _t):
        fw.cancel()
        return web.json_response({"ok": True})

    app.router.add_get("/api/fw", info)
    app.router.add_post("/api/fw/cancel", cancel)
    app.router.add_post("/api/fw/serial/reset", monitor_reset)
    app.router.add_post("/api/fw/serial/clear", serial_clear)
    app.router.add_post("/api/fw/{tid}/monitor", monitor)
    app.router.add_get("/api/fw/{tid}/files", files)
    app.router.add_get("/api/fw/{tid}/file", file_get)
    app.router.add_put("/api/fw/{tid}/file", file_put)
    app.router.add_post("/api/fw/{tid}/upload", upload)
    app.router.add_delete("/api/fw/{tid}/upload/{name}", upload_del)
    app.router.add_post("/api/fw/{tid}/build", build)
    app.router.add_post("/api/fw/{tid}/flash", flash)
    app.router.add_post("/api/fw/{tid}/chip", chip)
