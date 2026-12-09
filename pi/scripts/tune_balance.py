#!/usr/bin/env python3
"""Tune PID cân bằng trên xe thật (firmware ≥ 2.8: SET/GET qua UART). Chạy TRÊN PI khi xe đang tự cân bằng, pin đầy,
chỗ trống ~0,5 m trước và sau:

    ~/iot-ck/.venv/bin/python ~/iot-ck/pi/scripts/tune_balance.py            # dò lần lượt kd -> kp -> ksp -> ksi
    ~/iot-ck/.venv/bin/python ~/iot-ck/pi/scripts/tune_balance.py --only     # chỉ đo bộ đang chạy
    ... --set kp=16,kd=2.8,ksp=4,ksi=3 --only                              # đo một bộ cụ thể

Mỗi bộ số (~45 s): đặt tham số, chờ 4 s, ghi 40 s (robotd SIGUSR1) gồm 14 s đứng yên rồi tới 6 cm/s 3 s - dừng 3 s -
lùi 3 s - dừng 3 s. Chấm điểm: lắc khi đứng yên, rung 8-30 Hz, trôi, thời gian đạt tốc độ, vọt lố, quãng dừng.
Dò kiểu ArduPilot: mỗi lượt đổi MỘT tham số, giữ giá trị tốt nhất rồi sang tham số sau.
AN TOÀN: nghiêng > 12° hoặc thoát BALANCING -> đặt lại bộ an toàn (bộ lúc bắt đầu), dừng, thoát. Không tự SAVE:
in lệnh để bạn lưu (gửi SAVE rồi đặt xe nằm).
"""
import argparse
import asyncio
import glob
import json
import math
import os
import subprocess
import time

import aiohttp
import numpy as np

WS = "http://127.0.0.1:8080/ws"
LOGS = os.path.expanduser("~/iot-ck/logs")
STEPS_PER_M = 200 * 16 / (math.pi * 0.065)
TILT_ABORT = 12.0
V_STEP = 0.06
# (giây kể từ lúc bắt đầu ghi, lệnh v)
SCHEDULE = [(16.0, V_STEP), (19.0, 0.0), (22.0, -V_STEP), (25.0, 0.0)]
REC_S = 40.0

# Lượt dò: tham số -> các giá trị thử quanh bộ hiện tại
SWEEP = [("ksp", [4, 6, 8]), ("ksi", [3, 4, 5]), ("kd", [2.0, 2.4, 2.8]), ("kp", [14, 16, 19])]
# Vòng tốc độ trước: không chạy theo lệnh thì các số đo khác vô nghĩa. LƯU Ý: xe phải đứng TỰ DO (không dây nguồn
# căng / tay đỡ): dây kéo giữ xe làm xe nghiêng mà không chạy, kết quả sai (đã gặp 09/12/2026).


def parse_param(text):
    out = {}
    for tok in text.split(":", 1)[1].split():
        if "=" in tok:
            k, v = tok.split("=", 1)
            try:
                out[k] = float(v)
            except ValueError:
                out[k] = v
    return out


def metrics(path):
    rows = [ln.split(",") for ln in open(path) if ln.startswith("I,")]
    a = np.array([[float(x) for x in r[1:11]] for r in rows])
    t = a[:, 0] - a[0, 0]
    pitch, gy = a[:, 1], a[:, 3]
    x = (a[:, 5] + a[:, 6]) / 2 / STEPS_PER_M
    cmd = a[:, 8]
    v = np.gradient(x, t)
    k = max(1, int(round(0.05 / np.median(np.diff(t)))))
    vs = np.convolve(v, np.ones(k) / k, mode="same")
    m = (t > 2) & (t < 15.5)
    still = pitch[m]
    g = gy[m] - gy[m].mean()
    F = np.fft.rfftfreq(len(g), 1 / 200)
    S = np.abs(np.fft.rfft(g * np.hanning(len(g)))) ** 2
    hf = math.sqrt(S[(F >= 8) & (F < 30)].sum() / max(S.sum(), 1e-12)) * g.std()
    P = np.abs(np.fft.rfft((still - still.mean()) * np.hanning(len(still)))) ** 2
    Fp = np.fft.rfftfreq(len(still), 1 / 200)
    lf = Fp[np.argmax(P * (Fp > 0.3))]
    r = {"sd": still.std(), "hf": hf, "f_osc": lf, "drift_cm": (x[m].max() - x[m].min()) * 100,
         "tilt_max": np.abs(pitch).max(), "sat": ((a[:, 7].astype(int) & 4) > 0).mean() * 100}
    rises, overs, stops = [], [], []
    for t0, vc in SCHEDULE:
        i0 = np.searchsorted(t, t0)
        i1 = np.searchsorted(t, t0 + 3.0)
        seg_t, seg_v = t[i0:i1] - t0, vs[i0:i1]
        if abs(vc) > 0:
            reach = np.nonzero(np.sign(vc) * seg_v >= 0.9 * abs(vc))[0]
            rises.append(seg_t[reach[0]] if len(reach) else 3.0)
            overs.append(max(0.0, (np.sign(vc) * seg_v).max() / abs(vc) - 1) * 100)
        else:
            stops.append(abs(x[min(i1, len(x) - 1)] - x[i0]) * 100)
    r.update(rise=float(np.mean(rises)), over=float(np.mean(overs)), stop_cm=float(np.mean(stops)))
    # điểm (càng nhỏ càng tốt): mỗi số hạng ~1 ở mức "chấp nhận được"
    r["cost"] = (r["sd"] / 0.3 + r["hf"] / 6 + r["drift_cm"] / 3 + r["rise"] / 0.8 + r["over"] / 30
                 + r["stop_cm"] / 4 + (5 if r["sat"] > 1 else 0))
    return r


class Tuner:
    def __init__(self, ws):
        self.ws = ws
        self.st = {"tilt": 0.0, "state": "?"}
        self.params = None
        self.param_seq = None

    async def rx(self):
        async for m in self.ws:
            try:
                j = json.loads(m.data)
            except Exception:
                continue
            if j.get("type") != "state":
                continue
            r = j["robot"]
            self.st.update(tilt=r.get("tilt") or 0.0, state=r.get("state"))
            seq, body = (r.get("params") or [0, ""])[:2]
            if seq and seq != self.param_seq:
                self.param_seq = seq
                self.params = parse_param("PARAM:" + body)

    async def esp(self, line, wait_param=True):
        await asyncio.sleep(0.3)   # nhận seq hiện tại trước
        self.params = None
        await self.ws.send_json({"type": "esp", "line": line})
        if wait_param:
            for _ in range(40):
                await asyncio.sleep(0.05)
                if self.params:
                    return self.params
            raise RuntimeError("ESP32 không trả PARAM (firmware < 2.8?) cho: " + line)

    def safe(self):
        return self.st["state"] == "BALANCING" and abs(self.st["tilt"]) < TILT_ABORT

    async def run_one(self, setting, safe_set):
        p = await self.esp("SET:" + setting)
        await asyncio.sleep(4.0)
        if not self.safe():
            raise RuntimeError("không an toàn sau khi đặt %s: %s" % (setting, self.st))
        before = set(glob.glob(LOGS + "/rec_*.csv"))
        pid = subprocess.check_output(["systemctl", "--user", "show", "-p", "MainPID", "--value", "robotd"]).decode()
        os.kill(int(pid), 10)
        t0 = time.monotonic()
        sched = list(SCHEDULE)
        v = 0.0
        while (t := time.monotonic() - t0) < REC_S + 1.0:
            while sched and t >= sched[0][0]:
                v = sched.pop(0)[1]
            if not self.safe():
                await self.ws.send_json({"type": "stop"})
                await self.esp("SET:" + safe_set, wait_param=False)
                raise RuntimeError("HUỶ AN TOÀN với %s: %s -> đã về bộ an toàn %s" % (setting, self.st, safe_set))
            await self.ws.send_json({"type": "drive", "v": v, "t": 0.0} if v else {"type": "stop"})
            await asyncio.sleep(0.05)
        await asyncio.sleep(1.5)
        new = sorted(set(glob.glob(LOGS + "/rec_*.csv")) - before, key=os.path.getmtime)
        if not new:
            raise RuntimeError("không thấy file ghi mới")
        return p, metrics(new[-1]), new[-1]


def fmt(p):
    return ",".join("%s=%g" % (k, p[k]) for k in ("kp", "kd", "ksp", "ksi"))


def show(tag, p, r, path):
    print("%-14s %-30s lắc %.2f° (%.2f Hz) rung %4.1f°/s trôi %4.1fcm | đạt %.2fs vọt %3.0f%% dừng %4.1fcm | "
          "nghiêng max %4.1f° | ĐIỂM %.2f  (%s)" % (tag, fmt(p), r["sd"], r["f_osc"], r["hf"], r["drift_cm"], r["rise"],
                                                     r["over"], r["stop_cm"], r["tilt_max"], r["cost"],
                                                     os.path.basename(path)), flush=True)


async def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--set", default="", help="đặt trước khi đo, vd kp=16,kd=2.8")
    ap.add_argument("--only", action="store_true", help="chỉ đo bộ hiện tại (không dò)")
    args = ap.parse_args()
    async with aiohttp.ClientSession() as s:
        async with s.ws_connect(WS) as ws:
            tu = Tuner(ws)
            rxt = asyncio.create_task(tu.rx())
            await asyncio.sleep(1.0)
            if not tu.safe():
                print("Xe chưa cân bằng:", tu.st)
                return
            start = await tu.esp("GET")
            safe_set = fmt(start)
            print("Bộ lúc bắt đầu (bộ an toàn):", safe_set, "| nguồn:", start.get("src"), flush=True)
            cur = dict(start)
            if args.set:
                cur.update({k: float(v) for k, v in (kv.split("=") for kv in args.set.split(","))})
            try:
                p, r, path = await tu.run_one(fmt(cur), safe_set)
                show("đang dùng", p, r, path)
                best = (r["cost"], dict(p))
                if not args.only:
                    for key, vals in SWEEP:
                        for val in vals:
                            if abs(val - best[1][key]) < 1e-6:
                                continue
                            trial = dict(best[1])
                            trial[key] = val
                            p, r, path = await tu.run_one(fmt(trial), safe_set)
                            show("thử %s=%g" % (key, val), p, r, path)
                            if r["cost"] < best[0] - 0.15:   # phải tốt hơn rõ (đo có nhiễu)
                                best = (r["cost"], dict(p))
                        print("  -> giữ %s=%g" % (key, best[1][key]), flush=True)
                    await tu.esp("SET:" + fmt(best[1]))
                    print("\nTỐT NHẤT: %s (điểm %.2f). Đang chạy bộ này (chưa lưu)." % (fmt(best[1]), best[0]))
                    print("Lưu vào ESP32: gửi SAVE (web / esp) rồi đặt xe nằm; hoặc ghi vào firmware/include/config.h.")
            except RuntimeError as e:
                print("DỪNG:", e)
            finally:
                await ws.send_json({"type": "stop"})
                rxt.cancel()


if __name__ == "__main__":
    asyncio.run(main())
