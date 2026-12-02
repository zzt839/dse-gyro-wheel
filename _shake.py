# -*- coding: utf-8 -*-
"""抗手抖（零速保持）离线验证。

用实机日志的 angle/rate 序列当「引擎输出」，跑输出整形链：
    零速保持门控 -> 一阶低通 -> 归一化
量四件事：
  A. 手扶/静止时输出峰峰（越小越好，理想是完全不动）
  B. 打方向时输出是否跟得上（延迟、幅度损失）
  C. 回中后停稳的位置偏差（不能偏）
  D. 从收到打有没有空档/突跳（段落感）
"""
import csv
import math
import os
import statistics as st

HERE = os.path.dirname(os.path.abspath(__file__))

RATE_TAU = 0.30
OPEN_LO = 10.0
OPEN_HI = 35.0


def ramp(x, lo, hi):
    if x <= lo:
        return 0.0
    if x >= hi:
        return 1.0
    u = (x - lo) / (hi - lo)
    return u * u * (3.0 - 2.0 * u)


def knee(ang, dz, mode):
    """旧的两种「按位置压缩」方案，只用于对照。"""
    if dz <= 1e-6 or abs(ang) >= dz:
        return ang
    u = abs(ang) / dz
    if mode == "smooth22":
        return ang * (u * u * (3.0 - 2.0 * u))
    return ang * (u * u * u * (3.0 - 2.0 * u))


def shape(seq, dz, mode="hold"):
    out = []
    sm = 0.0
    rlp = 0.0
    dlp = 0.0
    prev = None
    for t, ang, rate in seq:
        dt = 0.0 if prev is None else t - prev
        prev = t
        if mode == "hold":
            d = ang - sm
            if dt > 0:
                dlp += (d - dlp) * (1.0 - math.exp(-dt / 0.40))
            if dz <= 1e-6:
                gate = 1.0
            else:
                gate = ramp(abs(rate), OPEN_LO, OPEN_HI)
                gate = max(gate, ramp(abs(dlp), dz * 0.67, dz * 1.67))
            tgt = sm + d * gate
        else:
            tgt = knee(ang, dz, mode)
        ra = abs(rate)
        tau = 0.008 if ra >= 60.0 else 0.025 + (0.008 - 0.025) * min(1.0, ra / 60.0)
        k = (1.0 - math.exp(-dt / tau)) if dt > 0 else 1.0
        if mode == "hold" and gate >= 0.9:
            k = 1.0
        sm += (tgt - sm) * k
        out.append((t, sm))
    return out


def read_log(path):
    rows = []
    with open(path, "r", encoding="utf-8", errors="ignore") as f:
        rd = csv.reader(f)
        next(rd, None)
        for r in rd:
            if len(r) >= 13:
                try:
                    rows.append([float(v) for v in r])
                except ValueError:
                    pass
    return rows


def main():
    # 默认读实机日志；程序在跑时文件正被写入，先复制一份再分析。
    path = os.path.join(HERE, "_snap.csv")
    if not os.path.exists(path):
        path = os.path.join(os.environ.get("LOCALAPPDATA", ""),
                            "DSE-Wheel-Simple", "live.csv")
    rows = read_log(path)
    print("日志 %d 帧 / %.1f s" % (len(rows), rows[-1][0] - rows[0][0]))

    # ---- A. 手扶/静止 ----
    rt = [abs(r[8]) for r in rows]
    W = 3000
    best = min(range(len(rows) - W), key=lambda i: max(rt[i:i + W]))
    seg = [(rows[i][0] - rows[best][0], rows[i][7], rows[i][8])
           for i in range(best, best + W)]
    raw_pp = max(a for _, a, _ in seg) - min(a for _, a, _ in seg)
    print("\nA. 手扶/静止 3 秒（读数原始峰峰 %.3f°）" % raw_pp)
    print("   %-24s %10s %10s" % ("整形方式", "输出峰峰", "相对原始"))
    cases = (("死区 0（无处理）", 0.0, "hold"),
             ("死区2.0 u2(3-2u)", 2.0, "smooth22"),
             ("死区2.0 u3(3-2u)", 2.0, "smooth33"),
             ("零速保持 dz=2.0 新", 2.0, "hold"),
             ("零速保持 dz=2.5", 2.5, "hold"),
             ("零速保持 dz=3.0", 3.0, "hold"))
    for name, dz, mode in cases:
        v = [x for _, x in shape(seg, dz, mode)][500:]
        pp = max(v) - min(v)
        print("   %-24s %8.4f° %9.0f%%" % (name, pp, 100 * pp / raw_pp))

    # ---- B/C/D. 合成动作 ----
    print("\nB/C/D. 合成：静止→打+90°(150°/s)→停(手扶抖)→回中→停(手扶抖)")
    print("   （停车抖动按 0.2 s 滑窗峰峰的中位数算，去掉手压造成的直流偏移）")
    seq = []
    t = 0.0
    ang = 0.0
    rnd = [12345]

    def noise():
        rnd[0] = (rnd[0] * 1103515245 + 12345) & 0x7FFFFFFF
        return (rnd[0] / 0x7FFFFFFF - 0.5) * 2.0

    for _ in range(1000):                      # 静止 1s
        seq.append((t, ang + 0.2 * noise(), 0.2 * noise() * 6))
        t += 0.001
    for _ in range(600):                       # 打 +90°
        ang += 0.150
        seq.append((t, ang + 0.2 * noise(), 150.0))
        t += 0.001
    base = ang
    for i in range(1500):                      # 手扶着停 1.5s
        ph = i * 0.001
        seq.append((t, base + 0.7 + 0.7 * math.sin(2 * math.pi * 1.2 * ph) + 0.3 * noise(),
                    0.7 * 2 * math.pi * 1.2 * math.cos(2 * math.pi * 1.2 * ph)))
        t += 0.001
    st_ang = ang                 # 从当前位置回中
    step = -st_ang / 500
    for _ in range(500):                       # 回中
        ang += step
        seq.append((t, ang + 0.2 * noise(), step / 0.001))
        t += 0.001
    for i in range(1500):                      # 回中后手扶着
        ph = i * 0.001
        seq.append((t, ang + 0.5 * math.sin(2 * math.pi * 1.5 * ph) + 0.3 * noise(),
                    0.5 * 2 * math.pi * 1.5 * math.cos(2 * math.pi * 1.5 * ph)))
        t += 0.001

    print("   %-24s %10s %10s %10s %8s"
          % ("整形方式", "打方向延迟", "停车抖动", "回中偏差", "空档帧"))
    for name, dz, mode in cases:
        o = shape(seq, dz, mode)
        v = [x for _, x in o]
        lag = [seq[i][1] - v[i] for i in range(1000, 1600, 10)]
        park = v[1700:3100]
        win = [max(park[i:i + 200]) - min(park[i:i + 200])
               for i in range(0, len(park) - 200, 200)]
        home = st.fmean(v[-500:])
        zero = 0
        for i in range(1, len(o)):
            dt = o[i][0] - o[i - 1][0]
            sp = abs(o[i][1] - o[i - 1][1]) / dt if dt > 0 else 0
            if sp < 0.2 and abs(seq[i][2]) > 8:
                zero += 1
        print("   %-24s %8.2f° %8.3f° %8.3f° %8d"
              % (name, st.fmean(lag), st.median(win), home, zero))


if __name__ == "__main__":
    main()
