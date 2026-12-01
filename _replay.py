"""用真实手柄日志对比新旧算法的「静止稳定性」。"""
import csv
import importlib.util
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)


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


def replay(mod, rows):
    eng = mod.Steering()
    # 强制用前 120 帧完成零偏校准（等同「启动时手柄静止」）
    for r in rows[:120]:
        eng.add_calib(r[1], r[2], r[3])
    eng.mark_zero()
    for r in rows[:120]:
        eng.update(r[1], r[2], r[3], r[4], r[5], r[6], r[0])
    out = []
    for r in rows[120:]:
        eng.update(r[1], r[2], r[3], r[4], r[5], r[6], r[0])
        out.append((r[0], eng.angle_now, eng.still, r[4], r[5], r[6]))
    return out


def unit(v):
    m = math.sqrt(sum(c * c for c in v))
    return [c / m for c in v] if m > 0 else None


def stillness_stats(out, win=0.5):
    """用加速度方向锁定「姿态真的没变」的窗口，看角度波动多少。"""
    p2ps = []
    i = 0
    n = len(out)
    while i < n:
        t0 = out[i][0]
        j = i
        while j < n and out[j][0] - t0 <= win:
            j += 1
        if j >= n:
            break
        seg = out[i:j]
        gs = [unit(s[3:6]) for s in seg]
        if gs[0]:
            tot = 0.0
            for k in range(1, len(gs)):
                if gs[k] is None or gs[k - 1] is None:
                    tot = 9e9
                    break
                d = max(-1.0, min(1.0, sum(a * b for a, b in zip(gs[k], gs[k - 1]))))
                tot += math.degrees(math.acos(d))
            if tot < 0.12:            # 0.5 s 内姿态几乎没动
                angs = [s[1] for s in seg]
                p2ps.append((t0, max(angs) - min(angs)))
        i = j
    return p2ps


def summarize(tag, p2ps):
    if not p2ps:
        print("%-8s 没有可判定的静止段" % tag)
        return
    vals = sorted(v for _, v in p2ps)
    n = len(vals)
    print("%-8s 静止窗口 %3d 个 | 中位漂移 %.3f° | 90%%位 %.3f° | 最大 %.3f°"
          % (tag, n, vals[n // 2], vals[int(n * 0.9)], vals[-1]))
    worst = max(p2ps, key=lambda x: x[1])
    print("         最差出现在 t=%.1fs，0.5s 内跳了 %.2f°" % worst)


def still_segments(out, tag_idx, min_dur=0.6):
    """找判定为「静止」的连续段。"""
    segs = []
    start = None
    for i, s in enumerate(out):
        if s[tag_idx]:
            if start is None:
                start = i
        else:
            if start is not None and out[i - 1][0] - out[start][0] >= min_dur:
                segs.append((start, i - 1))
            start = None
    if start is not None and out[-1][0] - out[start][0] >= min_dur:
        segs.append((start, len(out) - 1))
    return segs


def compare_still(out_new, out_old):
    segs = still_segments(out_new, 2)
    print("新版判定为静止的段：%d 段，合计 %.1f s"
          % (len(segs), sum(out_new[b][0] - out_new[a][0] for a, b in segs)))
    rows = []
    for a, b in segs:
        na = [s[1] for s in out_new[a:b + 1]]
        oa = [s[1] for s in out_old[a:b + 1]]
        rows.append((out_new[a][0], max(na) - min(na), max(oa) - min(oa),
                     out_new[b][0] - out_new[a][0]))
    if not rows:
        return
    print("   t起    时长   新版波动   旧版波动")
    for r in sorted(rows, key=lambda x: -x[1])[:10]:
        print("%6.1f %6.1fs   %7.3f°   %7.3f°" % (r[0], r[3], r[1], r[2]))
    dv = [r[1] for r in rows]
    ov = [r[2] for r in rows]
    print("  合计：新版 %.2f°（中位 %.3f） vs 旧版 %.2f°（中位 %.3f）"
          % (sum(dv), sorted(dv)[len(dv) // 2], sum(ov), sorted(ov)[len(ov) // 2]))


def main(path):
    rows = read_log(path)
    print("日志 %s：%d 帧 / %.1f s\n" % (os.path.basename(path), len(rows), rows[-1][0]))
    m2 = load(os.path.join(HERE, "app.py"), "m2")
    o2 = replay(m2, rows)
    old = os.path.join(HERE, "_app_old.py")
    if not os.path.exists(old):
        segs = still_segments(o2, 2)
        print("判定为静止的段：%d 段，合计 %.1f s"
              % (len(segs), sum(o2[b][0] - o2[a][0] for a, b in segs)))
        for a, b in sorted(segs, key=lambda s: -(s[1] - s[0]))[:8]:
            na = [s[1] for s in o2[a:b + 1]]
            print("  t=%6.1f  %5.1fs  波动 %.3f°"
                  % (o2[a][0], o2[b][0] - o2[a][0], max(na) - min(na)))
        return
    m1 = load(old, "m1")
    o1 = replay(m1, rows)
    n = min(len(o1), len(o2))
    diffs = [abs(o1[i][1] - o2[i][1]) for i in range(n)]
    print("新旧整段角度差：中位 %.2f° | 最大 %.2f°\n"
          % (sorted(diffs)[n // 2], max(diffs)))
    compare_still(o2, o1)


if __name__ == "__main__":
    p = sys.argv[1] if len(sys.argv) > 1 else os.path.join(
        os.environ.get("LOCALAPPDATA", ""), "DSE-Wheel-Simple", "live.csv")
    main(p)
