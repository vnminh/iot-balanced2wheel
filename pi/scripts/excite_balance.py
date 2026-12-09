#!/usr/bin/env python3
"""Nhận dạng cân bằng bằng kích thích: chạy TRÊN PI khi xe đang tự cân bằng, chỗ trống ±10 cm.
    ~/iot-ck/.venv/bin/python pi/scripts/excite_balance.py        # gửi tổng sin nhỏ 34 s + ghi 40 s (logs/rec_*.csv)
    python3 pi/scripts/id_balance.py logs/rec_xxx.csv             # θ/a tại từng tần số -> L, d (xem firmware config.h)
Tự dừng nếu nghiêng > 8° hoặc thoát BALANCING. Xe chỉ dịch ±1 cm."""
import asyncio, json, math, os, subprocess, sys, time
FREQS = [0.9, 1.2, 2.0, 2.5, 3.0]          # Hz, bội của 0,1 Hz -> chu kỳ chung 10 s
PH = [0.3, 2.1, 4.0, 1.2, 5.5]
AMP = [min(0.03, 0.15 / (2 * math.pi * f)) for f in FREQS]   # m/s, gia tốc mỗi thành phần ≤ 0,1 m/s²
DUR, RATE, TILT_MAX = 34.0, 50.0, 8.0
def v_of(t):
    ramp = min(1.0, t / 2.0, max(0.0, (DUR - t) / 1.0))
    return ramp * sum(a * math.sin(2 * math.pi * f * t + p) for a, f, p in zip(AMP, FREQS, PH))
if __name__ == "__main__" and sys.argv[1:] == ["check"]:
    vs = [v_of(i / 200) for i in range(int(DUR * 200))]
    x = 0; xs = []
    for v in vs: x += v / 200; xs.append(x)
    acc = [(vs[i + 1] - vs[i]) * 200 for i in range(len(vs) - 1)]
    print("v max %.1f cm/s, gia tốc lệnh max %.2f m/s², quãng tới lui %.1f..%.1f cm" % (
        max(map(abs, vs)) * 100, max(map(abs, acc)), min(xs) * 100, max(xs) * 100))
    sys.exit()
import aiohttp
async def main():
    pid = subprocess.check_output(["systemctl", "--user", "show", "-p", "MainPID", "--value", "robotd"]).decode().strip()
    async with aiohttp.ClientSession() as s:
        async with s.ws_connect("http://127.0.0.1:8080/ws") as ws:
            st = {"tilt": 0.0, "state": "?"}
            async def rx():
                async for m in ws:
                    try:
                        j = json.loads(m.data)
                    except Exception:
                        continue
                    if j.get("type") == "state":
                        st.update(tilt=j["robot"].get("tilt") or 0.0, state=j["robot"].get("state"))
            rt = asyncio.create_task(rx())
            await asyncio.sleep(1.0)
            if st["state"] != "BALANCING":
                print("HUỶ: xe chưa cân bằng:", st); return
            os.kill(int(pid), 10)                      # SIGUSR1 -> ghi 40 s
            await asyncio.sleep(2.0)                   # 2 s đứng yên đầu bản ghi
            t0 = time.monotonic(); why = "xong"
            while (t := time.monotonic() - t0) < DUR:
                if st["state"] != "BALANCING" or abs(st["tilt"]) > TILT_MAX:
                    why = "HUỶ an toàn: %s" % st; break
                await ws.send_json({"type": "drive", "v": round(v_of(t), 4), "t": 0.0})
                await asyncio.sleep(1 / RATE)
            for _ in range(5):
                await ws.send_json({"type": "stop"}); await asyncio.sleep(0.05)
            print(why, "t_excite_start_offset=2.0")
            rt.cancel()
asyncio.run(main())
