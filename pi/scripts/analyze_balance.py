#!/usr/bin/env python3
"""Phân tích file ghi của robotd (kill -USR1 <pid robotd> -> ~/iot-ck/logs/rec_*.csv) để chỉnh PID cân bằng.

    python3 pi/scripts/analyze_balance.py rec_xxx.csv [--plot out.png]

In ra: góc chúi trung bình / độ lệch chuẩn khi đứng yên, tần số dao động chính, tốc độ bánh, độ trôi vị trí,
thời gian đáp ứng với từng lần đổi lệnh tiến/lùi, và quãng dừng khi siêu âm chặn.
"""
import argparse
import math
import sys

import numpy as np

STEPS_PER_M = 200 * 16 / (math.pi * 0.065)


def load(path):
    imu, sonar, text = [], [], []
    for line in open(path):
        if line.startswith("#"):
            continue
        p = line.rstrip("\n").split(",")
        if p[0] == "I" and len(p) >= 11:
            imu.append([float(x) for x in p[1:11]])
        elif p[0] == "S":
            sonar.append((float(p[1]), int(p[2]), int(p[3])))
        elif p[0] == "T":
            text.append((float(p[1]), ",".join(p[2:])))
    a = np.array(imu)
    return a, sonar, text


def spectrum(x, fs):
    x = x - x.mean()
    n = len(x)
    if n < 64:
        return None
    w = np.hanning(n)
    f = np.fft.rfftfreq(n, 1 / fs)
    s = np.abs(np.fft.rfft(x * w)) ** 2
    s[f < 0.1] = 0
    return f, s


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv")
    ap.add_argument("--plot")
    args = ap.parse_args()
    a, sonar, text = load(args.csv)
    if len(a) < 100:
        sys.exit("quá ít mẫu")
    t = a[:, 0] - a[0, 0]
    pitch, gy = a[:, 1], a[:, 3]
    pos = (a[:, 5] + a[:, 6]) / 2 / STEPS_PER_M             # m, trung bình 2 bánh
    cmd_v = a[:, 8]
    flags = a[:, 7].astype(int)
    dt = np.median(np.diff(t))
    fs = 1 / dt
    # tốc độ bánh: sai phân trên 20 ms cho đỡ lượng tử bước
    k = max(1, int(round(0.02 / dt)))
    vel = np.zeros_like(pos)
    vel[k:] = (pos[k:] - pos[:-k]) / (t[k:] - t[:-k])
    motors = (flags & 2) > 0
    print(f"{len(a)} mẫu, {t[-1]:.1f} s, {fs:.0f} Hz, động cơ bật {motors.mean() * 100:.0f} %, "
          f"bão hoà {(flags & 4 > 0).mean() * 100:.1f} %")

    still = motors & (np.abs(cmd_v) < 1e-4)
    if still.sum() > 200:
        p = pitch[still]
        print(f"ĐỨNG YÊN ({still.sum() / fs:.1f} s): góc chúi TB {p.mean():+.2f}°  độ lệch chuẩn {p.std():.2f}°  "
              f"p2p(5..95%) {np.percentile(p, 95) - np.percentile(p, 5):.2f}°  |gyro| TB {np.abs(gy[still]).mean():.1f}°/s")
        print(f"   tốc độ bánh: độ lệch chuẩn {vel[still].std() * 100:.1f} cm/s, trôi vị trí "
              f"{(pos[still].max() - pos[still].min()) * 100:.1f} cm (min..max)")
        sp = spectrum(p, fs)
        if sp:
            f, s = sp
            idx = np.argsort(s)[::-1][:5]
            tot = s.sum()
            print("   tần số dao động mạnh nhất:", ", ".join(f"{f[i]:.2f} Hz ({s[i] / tot * 100:.0f}%)" for i in idx))
            bands = [(0.1, 0.8), (0.8, 3), (3, 8), (8, 30), (30, 100)]
            print("   năng lượng theo dải:", ", ".join(
                f"{lo}-{hi} Hz {s[(f >= lo) & (f < hi)].sum() / tot * 100:.0f}%" for lo, hi in bands))
            sg = spectrum(gy[still], fs)
            if sg:
                fg, sgg = sg
                hf = (fg >= 8) & (fg < 30)
                g = gy[still] - gy[still].mean()
                rms_hf = math.sqrt(sgg[hf].sum() / sgg.sum()) * g.std()
                print(f"   RUNG gyro 8-30 Hz: {rms_hf:.1f} °/s RMS ở {fg[hf][np.argmax(sgg[hf])]:.1f} Hz "
                      f"({'RUNG MẠNH - giảm ANGLE_KD' if rms_hf > 8 else 'ổn'}; fw 2.2 Kd 2: ~3, fw 2.3 Kd 2,5: 22)")
            sv = spectrum(vel[still], fs)
            if sv:
                fv, ssv = sv
                print(f"   tốc độ bánh dao động mạnh nhất ở {fv[np.argmax(ssv)]:.2f} Hz")

    # đáp ứng với lệnh tiến/lùi
    ch = np.nonzero(np.abs(np.diff(cmd_v)) > 0.02)[0]
    last = -1e9
    for i in ch:
        if t[i] - last < 1.5:
            continue
        last = t[i]
        v1 = cmd_v[i + 1]
        j_end = np.searchsorted(t, t[i] + 3.0)
        seg = slice(i + 1, j_end)
        vv = vel[seg]
        tt = t[seg] - t[i]
        msg = f"t={t[i]:6.2f}s lệnh {cmd_v[i]:+.2f}->{v1:+.2f} m/s: "
        if abs(v1) > 1e-3:
            reach = np.nonzero(np.sign(v1) * vv >= 0.9 * abs(v1))[0]
            msg += f"đạt 90% sau {tt[reach[0]]:.2f} s" if len(reach) else f"chưa đạt 90% trong 3 s (max {vv.max():+.2f})"
        else:
            stop = np.nonzero(np.abs(vv) < 0.01)[0]
            d = (pos[min(j_end, len(pos) - 1)] - pos[i]) * 100
            msg += (f"dừng (<1 cm/s) sau {tt[stop[0]]:.2f} s" if len(stop) else "chưa dừng trong 3 s") + \
                f", đi thêm {d:+.1f} cm"
        pk = pitch[seg]
        msg += f", góc chúi {pk.min():+.1f}..{pk.max():+.1f}°"
        print(msg)

    stops = [(tt, s) for tt, s in text if "SONAR:STOP" in s]
    for ts, s in stops:
        i = np.searchsorted(a[:, 0], ts)
        j = np.searchsorted(a[:, 0], ts + 2.0)
        if i < len(pos) and j <= len(pos):
            print(f"{s} lúc t={ts - a[0, 0]:.2f}s: tốc độ lúc đó {vel[i] * 100:+.1f} cm/s, đi thêm "
                  f"{(pos[j - 1] - pos[i]) * 100:+.1f} cm trong 2 s")

    if args.plot:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(3, 1, figsize=(12, 8), sharex=True)
        ax[0].plot(t, pitch, lw=0.6)
        ax[0].set_ylabel("góc chúi (°)")
        ax[1].plot(t, vel * 100, lw=0.6, label="bánh")
        ax[1].plot(t, cmd_v * 100, lw=1.0, label="lệnh")
        ax[1].set_ylabel("cm/s")
        ax[1].legend()
        ax[2].plot(t, (pos - pos[0]) * 100, lw=0.8)
        ax[2].set_ylabel("vị trí (cm)")
        ax[2].set_xlabel("s")
        for x in ax:
            x.grid(alpha=0.3)
        fig.tight_layout()
        fig.savefig(args.plot, dpi=110)
        print("đồ thị:", args.plot)


if __name__ == "__main__":
    main()
