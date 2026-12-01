"""诊断：回放实机日志，看读数与重力角是否分离。

注意：这盘日志是**旧版**跑出来的（scale 列甚至是 −1.0168，说明当时零偏
被污染成 88 LSB）。所以只能当原始 HID 数据用 —— 零偏必须自己估：
全段陀螺模长最低的 300 帧求均值，实测是 (−2.4, −7.5, −1.2) LSB，
而旧版却记成了 88 LSB，这就是「回中偏到家」的根源。
"""
import csv
import importlib.util
import math
import os
import statistics as st
import sys

HERE = os.path.dirname(os.path.abspath(__file__))


def load(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def read_log(path):
    rows = []
    with open(path, "r", encoding="utf-8") as f:
        r = csv.reader(f)
        next(r)
        for x in r:
            if len(x) >= 8:
                rows.append([float(v) for v in x])
    return rows


def est_bias(rows, n=300):
    """陀螺最安静的 n 帧均值 = 零偏。"""
    mag = [math.sqrt(r[1] ** 2 + r[2] ** 2 + r[3] ** 2) for r in rows]
    best = None
    for i in range(0, len(rows) - n):
        m = max(mag[i:i + n])
        if best is None or m < best[1]:
            best = (i, m)
    i = best[0]
    return [st.fmean([rows[k][1 + j] for k in range(i, i + n)]) for j in range(3)]


def main(path):
    m = load(os.path.join(HERE, "app.py"), "m")
    rows = read_log(path)
    bias = est_bias(rows)
    print("日志 %d 帧 / %.1f s，估计零偏 %s LSB"
          % (len(rows), rows[-1][0], [round(x, 1) for x in bias]))

    def fresh():
        e = m.Steering()
        e._bias = list(bias)
        e.calibrated = True
        return e

    # 预热：让 _g_slow / g_ref 有值，再把当前姿态定为 0°
    warm = fresh()
    for r in rows[:400]:
        warm.update(r[1], r[2], r[3], r[4], r[5], r[6], r[0])
    warm.mark_zero()

    # 正式回放：沿用预热出来的重力状态，theta 从 0 开始
    eng = fresh()
    eng._g_slow = warm._g_slow
    eng._g_still = warm._g_still
    eng._g_hist = list(warm._g_hist)
    eng.g_ref = warm.g_ref
    eng._recompute_plane()
    eng.theta = 0.0

    out = []
    for r in rows:
        eng.update(r[1], r[2], r[3], r[4], r[5], r[6], r[0])
        na = math.sqrt(r[4] ** 2 + r[5] ** 2 + r[6] ** 2) / m.ACCEL_SCALE
        out.append((r[0], eng.angle_now, eng.theta_grav, eng.rate, na,
                    eng.still, eng.scale))
    last = out[-1]
    print("结束读数 %.2f° / 重力角 %s / scale %.3f / 转轴 %s"
          % (last[1], "—" if last[2] is None else "%.2f°" % last[2],
             last[6], [round(v, 3) for v in eng.axis]))

    # 只看「加速度干净」的帧：|a| 在 1g 附近时重力角才可信
    dev = [(abs(m.wrap180(o[1] - o[2])), i) for i, o in enumerate(out)
           if o[2] is not None and abs(o[4] - 1.0) <= 0.10]
    dev.sort(reverse=True)
    print("\n|a| 干净时偏差最大的 8 个时刻：")
    print("   t    读数   重力角   差   rate  |a|g")
    for d, i in dev[:8]:
        o = out[i]
        print("%6.2f %7.2f %8.2f %6.2f %6.1f %5.2f"
              % (o[0], o[1], o[2], d, o[3], o[4]))
    n = len(dev)
    if n == 0:
        print("  没有可用的重力角样本（日志太短或手柄没停过）")
        return
    dv = sorted(d for d, _ in dev)
    print("  |a| 干净帧 %d 个，中位偏差 %.2f°，95%% 以内 %.2f°"
          % (n, dv[n // 2], dv[int(n * 0.95)]))

    # 真正要紧的一条：判为静止时，读数必须等于重力角（回中 = 0）
    st_dev = [(o[0], abs(m.wrap180(o[1] - o[2]))) for o in out
              if o[5] and o[2] is not None]
    if st_dev:
        sv = sorted(x for _, x in st_dev)
        print("\n静止帧 %d 个：|读数−重力角| 中位 %.2f° / 95%% 以内 %.2f° / 最大 %.2f°"
              % (len(sv), sv[len(sv) // 2], sv[int(len(sv) * 0.95)], sv[-1]))
    print("零偏学习结果 %s LSB（真实 %s）"
          % ([round(x, 1) for x in eng._bias], [round(x, 1) for x in bias]))

    # 静止平台的读数漂移：只看隔了 0.5 s 的两帧，姿态没变的那种
    print("\n静止平台抽样（每 0.5 s，看读数是否乱动）：")
    print("   t    读数   重力角   差   rate  |a|g still scale")
    nxt = 0.0
    for o in out:
        if o[0] >= nxt:
            print("%6.2f %7.2f %8.2f %6.2f %6.1f %5.2f %3d %6.3f"
                  % (o[0], o[1], o[2], m.wrap180(o[1] - o[2]), o[3], o[4], o[5], o[6]))
            nxt += 1.0


if __name__ == "__main__":
    p = sys.argv[1] if len(sys.argv) > 1 else os.path.join(
        os.environ.get("LOCALAPPDATA", ""), "DSE-Wheel-Simple", "live.csv")
    main(p)
