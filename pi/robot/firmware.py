"""Tab "Firmware" của web: mã nguồn các vi điều khiển trong hệ thống, build và nạp.

  Web ──HTTP /api/fw/...──► Firmware ──► pio run (PlatformIO)  ──► firmware/.pio/build/<env>/*.bin
                                     └─► esptool write_flash ──► ESP32 (cổng USB hoặc /dev/serial0)
  Log của tiến trình con ──WebSocket {"type": "fw_log"/"fw_job"}──► web

Nạp qua /dev/serial0 (dây UART Pi <-> ESP32 RX0/TX0, LINK_UART 0): chính là cổng của ROM bootloader,
không cần laptop. Pi không nối chân EN / IO0 nên người dùng tự đưa ESP32 vào chế độ nạp
(giữ BOOT, nhấn-thả EN, thả BOOT), robotd tạm đóng UART trong lúc nạp rồi mở lại và kiểm tra IMU.
Nạp qua cổng USB cắm vào Pi khi dây Pi còn nối UART0: thả GPIO14 (pinctrl) như scripts/flash_esp32.sh.

Chạy trên laptop (không có ESP32 nối Pi): build + nạp thẳng qua cổng USB (COMx / /dev/ttyUSBx).
"""
from __future__ import annotations

import asyncio
import configparser
import glob
import importlib.util
import os
import re
import shlex
import shutil
import sys
import time
from collections import deque
from pathlib import Path
from typing import Callable, Optional

from aiohttp import web

ANSI = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]")
SRC_EXT = {".h", ".hpp", ".c", ".cpp", ".ino", ".ini", ".txt", ".md", ".csv", ".json", ".example"}
MAX_SRC = 512 * 1024
MAX_BIN = 16 * 1024 * 1024
SAFE_NAME = re.compile(r"[^A-Za-z0-9_.-]+")

# pi_uart: vi điều khiển nối UART với robotd (tạm đóng UART / thả GPIO14 khi nạp, kiểm tra IMU sau khi nạp)
# main_env: env chạy thật; env khác là firmware test.  require: file cần có trước khi build -> (file mẫu, chuỗi chưa điền)
DEFAULT_TARGETS = [{
    "id": "esp32", "name": "ESP32 #1 · xe", "role": "Cân bằng PID 400 Hz · IMU + bước bánh + siêu âm sang Pi (UART)",
    "chip": "esp32", "project": "../../firmware", "pi_uart": True, "main_env": "main", "require": {},
    "app_offset": 0x10000, "bootloader_offset": 0x1000, "partitions_offset": 0x8000, "otadata_offset": 0xE000,
}, {
    "id": "esp32-mic", "name": "ESP32 #2 · mic", "role": "Thu âm INMP441 → WiFi WebSocket → Pi (Speech-control)",
    "chip": "esp32", "project": "../../firmware-mic", "pi_uart": False, "main_env": "mic",
    "require": {"include/secrets.h": ["include/secrets.h.example", '"TEN_WIFI"']},
}]


def _resolve(base: Path, p: str) -> Path:
    return Path(p) if os.path.isabs(p) else (base / p).resolve()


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
            self.targets[t["id"]] = t
        self.flash_baud = int(fc.get("flash_baud", 460800))
        self.share_uart0 = bool(fc.get("share_uart0", True))      # dây Pi đang nối UART0 (LINK_UART 0)
        self.release_tx = fc.get("release_tx", "pinctrl set 14 ip pn")
        self.restore_tx = fc.get("restore_tx", "pinctrl set 14 a0 pn")
        self.emit: Callable[[dict], None] = lambda m: None
        self.job: Optional[dict] = None
        self.log: deque = deque(maxlen=1500)   # [text, cr]
        self._task: Optional[asyncio.Task] = None
        self._proc = None
        self._cancel = False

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
        if link_port and os.path.exists(link_port):
            for o in out:   # /dev/serial0 thay cho ttyAMA0: tên quen thuộc hơn
                if o["link"]:
                    o["device"] = link_port
            if link_real not in seen:
                out.append({"device": link_port, "desc": "", "usb": False, "link": True})
        for o in out:
            if o["link"]:
                o["desc"] = "UART Pi ↔ ESP32 RX0/TX0 (robotd)"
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
            if not full:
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
                            "main_env": t["main_env"],
                            "missing": [r for r in (t.get("require") or {}) if not (t["dir"] / r).is_file()]})
        return {"targets": targets, "ports": self.ports(), "flash_baud": self.flash_baud,
                "tools": {"pio": self.pio_path(), "esptool": esp_ver if esp else None},
                "link": {"port": self.robot.cfg["serial"].get("port") or None, "open": bool(self.robot.link),
                         "imu_rate": round(self.robot.imu_rate, 1)},
                "job": self.job, "log": list(self.log)[-400:]}

    def _line(self, text: str, cr: bool = False) -> None:
        text = ANSI.sub("", text).rstrip()
        if cr and self.log and self.log[-1][1]:
            self.log[-1] = [text, True]
        else:
            self.log.append([text, cr])
        self.emit({"type": "fw_log", "line": text, "cr": cr})

    def _start(self, kind: str, title: str, coro) -> dict:
        if self.busy():
            coro.close()
            raise FwError("Đang có tác vụ khác, chờ xong hoặc huỷ")
        self.log.clear()
        self._cancel = False
        self.job = {"kind": kind, "title": title, "state": "running", "started": time.time(), "ended": None}
        self.emit({"type": "fw_job", "job": self.job, "reset": True})
        self._task = asyncio.create_task(self._wrap(coro))
        return self.job

    async def _wrap(self, coro) -> None:
        state = "error"
        try:
            state = "ok" if await coro else ("cancelled" if self._cancel else "error")
        except FwError as e:
            self._line(f"✗ {e}")
        except Exception as e:   # lỗi bất ngờ vẫn phải kết thúc job
            self._line(f"✗ Lỗi: {type(e).__name__}: {e}")
        finally:
            if self._cancel:
                state = "cancelled"
            self.job = {**self.job, "state": state, "ended": time.time()}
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
        return self._start("chip", f"Đọc chip qua {port}",
                           self._with_port(t, port, baud, manual, ["flash_id"], verify=False))

    async def _flash(self, t: dict, image: str, port: str, baud: int, manual: bool, full: bool,
                     offset: Optional[int]) -> bool:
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
        paused = released = False
        try:
            # ESP32 khác (mic) cắm USB vào Pi: không đụng tới UART của xe
            if rob.link and (same or (self.share_uart0 and t["pi_uart"])):
                self._line("Tạm đóng UART robotd ↔ ESP32 (xe dừng, SLAM không nhận IMU trong lúc nạp)")
                paused = await loop.run_in_executor(None, rob.pause_link)
            if paused and not same and self.release_tx and shutil.which(self.release_tx.split()[0]):
                self._line("Thả GPIO14 (TX của Pi) để cổng USB nạp được")
                released = await self._exec(shlex.split(self.release_tx)) == 0
            if manual:
                self._line("ESP32 phải ở CHẾ ĐỘ NẠP: giữ nút BOOT, nhấn-thả EN, rồi thả BOOT")
            esp, _ = self.esptool()
            cmd = esp + ["--chip", t["chip"], "--port", port, "--baud", str(baud),
                         "--before", "no_reset" if manual else "default_reset", "--after", "hard_reset"] + args
            ok = await self._exec(cmd) == 0
            if ok and manual and args[0] == "write_flash":
                self._line("Nạp xong: NHẤN EN (RST) trên ESP32 để chạy firmware mới")
            if not ok and not self._cancel:
                self._line("Gợi ý: kiểm tra cổng, đưa ESP32 vào chế độ nạp (BOOT + EN), hoặc giảm baud xuống 115200")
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
                    if verify and not self._cancel:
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
        return web.json_response({"ok": True, "job": fw.start_build(t, str(d.get("env", "")), then)})

    @handler
    async def flash(r, t):
        d = await body(r)
        a = flash_args(d)
        return web.json_response({"ok": True, "job": fw.start_flash(t, str(d.get("image", "")), **a)})

    @handler
    async def chip(r, t):
        a = flash_args(await body(r))
        return web.json_response({"ok": True, "job": fw.start_chip(t, a["port"], a["baud"], a["manual"])})

    @handler
    async def cancel(_r, _t):
        fw.cancel()
        return web.json_response({"ok": True})

    app.router.add_get("/api/fw", info)
    app.router.add_post("/api/fw/cancel", cancel)
    app.router.add_get("/api/fw/{tid}/files", files)
    app.router.add_get("/api/fw/{tid}/file", file_get)
    app.router.add_put("/api/fw/{tid}/file", file_put)
    app.router.add_post("/api/fw/{tid}/upload", upload)
    app.router.add_delete("/api/fw/{tid}/upload/{name}", upload_del)
    app.router.add_post("/api/fw/{tid}/build", build)
    app.router.add_post("/api/fw/{tid}/flash", flash)
    app.router.add_post("/api/fw/{tid}/chip", chip)
