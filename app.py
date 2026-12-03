"""DSE 方向盘 · 陀螺仪映射（精简版）

设计要点（与 README 一致）
------------------------
    raw    += (陀螺仪 · 转轴) / 16.384 × dt     ← 连续、可多圈、无跳变
    显示角  = (raw − 标定0°时的raw) × 量程比例
    量程比例 = 90 / (标定+90° 时的 Δraw)        ← 保留符号

为什么显示角**不用**重力角（旧版两个 bug 的共同根源）：
  * 转轴与真实轴偏差 β 时，重力投影角是**非线性**压缩的（转 90° 只显示
    ~79°），拿它当显示值，标定后读数必然不准；
  * 重力角在 ±180° 处跳变，拿陀螺积分去凑它的圈数，噪声一抖就凭空
    加/减一圈；标定 0° 时 raw 已有累计，圈数还会整体错位 360°。
  而绕**任意固定轴**的陀螺积分与物理转角是严格线性的（只差常数 cosβ），
  量程比例一次性把这个常数除掉 —— 所以三轴权重不需要很准。
  比例必须用 90/Δraw（名义角），不能像旧版那样用重力角/Δraw，
  否则会把重力角的压缩系数一起乘进去。

代价是长时间使用会有极缓慢漂移（零偏约 1 LSB ≈ 0.001°/s），
重新点一次「标定 0°」即可归位。
"""

from __future__ import annotations

import json
import math
import os
import queue
import threading
import time
import tkinter as tk
from tkinter import ttk

import dse_hid
import mouse_out
import vjoy_out

# ---------------------------------------------------------------- 常量
# DualSense 陀螺仪：s16 有符号输出，满量程 ±2000°/s
#   → 32768/2000 = 16.384 LSB 每 °/s。
# 注意：历史上这里写的是 1024（实测差 64 倍）。真实硬件 90° 转动只积分
# 出 1.4°，全靠旧版标定公式「意外补偿」才勉强能用。标定量程仍会吸收
# 残余误差，但 MIN_SPAN_RAW 等门槛要求量级正确。
GYRO_SCALE = 16.384       # LSB per °/s
ACCEL_SCALE = 8192.0      # LSB per g（实测静止时 |g| ≈ 8200 ✓）

# 零偏校准的静止门槛（LSB，约 15°/s）。采样期间陀螺仪任一轴超过它，
# 就认为手柄在动、跳过该帧 —— 否则「程序启动时手柄正在被挥动」会把
# 运动本身记成零偏，之后角度以恒定速率虚涨（实测 +70°/s，
# 表现就是「标定完没有负数、莫名其妙的加圈」）。
STILL_LSB = 80           # 三轴幅值 sqrt(gx²+gy²+gz²) 的上限（≈4.9°/s）
CALIB_FRAMES = 300       # 需要连续这么多帧都静止（1 kHz 下 0.3 s）

# ---- 核心：绝对角来自重力，陀螺只管快 ----
# 血泪教训（实测日志）：纯陀螺积分再聪明也抵不住零偏误差。用户那次启动
# 时手柄正在动，零偏被污染成 88 LSB（5.4°/s），之后所有「压制漂移」的
# 手法都只是把这个错误冻在原地 —— 手柄回到中位，读数还停在 45~78°。
#
# 方向盘是绕固定轴的转动：重力方向随之在圆周上走，用 atan2 就能直接算出
# 「相对标定姿态转了多少度」，误差 ~0.3°，与零偏无关、永不累积。
# 陀螺只在两种情况下接管：转得快（加速度计不可信）、以及重力更新之间。
# 融合时间常数：慢转时重力可信，就把 τ 压到很小 —— 读数几乎等于重力角，
# 没有滞后、没有「被拉着走」的黏滞感（旧版固定 0.15 s，慢转时读数总在
# 后面追，最后几度是靠融合一点点蹭回中位，手感就是一段一段的）。
# 快转时加速度计被平移污染，τ 放大，把主导权交给陀螺。
FUSE_TAU_SLOW = 0.15       # 慢转/静止：重度信任重力（秒）
FUSE_TAU_FAST = 0.20       # 快转：交给陀螺
FUSE_RATE_LO = 30.0        # 角速度低于它按 SLOW 走（°/s）
FUSE_RATE_HI = 90.0        # 高于它按 FAST 走（°/s）
FUSE_MAX_CORR = 240.0      # 融合每秒最多改正多少度，防止读数跳变
# 重力方向有多可信，全看 |a| 离 1g 多近 —— 平移、离心力都会把加速度
# 向量拧歪。真机日志实测：慢转/静止时 |a| 只差 0.008g（方向误差 <1°），
# 快转时中位数就差 0.17g（方向误差二三十度）。所以按偏离量给权重，
# 而不是设一个「超过就全断」的硬门槛（那样会在门槛边缘来回跳）。
TRUST_G_FULL = 0.05        # 偏离不超过它：完全信任重力
TRUST_G_NONE = 0.20        # 偏离超过它：完全不信任，只靠陀螺
TRUST_RATE_FULL = 20.0     # 转速低于它：重力修正全额生效（°/s）
TRUST_RATE_MIN = 90.0      # 高于它：只剩 TRUST_RATE_FLOOR 的力度
TRUST_RATE_FLOOR = 0.25    # 快转时保留的最小修正力度（防止真的跑偏）

GRAV_LP_TAU = 0.03         # 重力方向低通（判角度用，要快）
GRAV_STILL_TAU = 0.20      # 重力方向的慢速平均（判静止用，要稳）

# ---- 静止判定：看重力方向有没有动 ----
# 不能用「角速度小」判静止：零偏一旦错了，静止时角速度读数就是错的
# （实测静止时读数 −5.4°/s，永远判不成静止，零偏也就永远学不回来，
# 而漂移又因为「不是静止」永远不冻结 —— 死锁）。重力不受零偏影响。
STILL_WIN_S = 0.30         # 观察窗口（秒）
STILL_G_TOL = 1.20         # 窗口内重力方向变化小于它 ⇒ 停住（度）
                           # 窗口里放的是原始方向（不低通），才能看穿慢转：
                           # 实测静止 p99=1.16°，8°/s 慢转 p50 就有 2.31°
ZUPT_G_TOL = 1.00          # 更严：只有这么稳才敢去动零偏
                           # 必须 > 静止噪声上限（1.16 的 p99 取整到 1.0），
                           # 设 0.50 时一次都不会触发，零偏被污染后永远修不回来
STILL_HOLD_S = 0.30        # 还要连续稳住这么久，才允许学习零偏（秒）
STILL_RATE_MAX = 30.0      # 再叠一个粗门槛，排除快速挥动（°/s）

# ---- 输出端「零速保持」：抗手抖 ----
# 判据不是「转多快」，而是「是不是真的在转」：
#   手抖是零均值的往复，读数在输出两侧来回摆，持续偏移长不起来；
#   真在转时读数会稳定地朝一个方向走。
# 快动作单独用瞬时转速开门，因为打方向不能有任何延迟。
OPEN_RATE_LO = 10.0        # 瞬时转速超过它：开始跟随（°/s）
                           # 手扶着抖动的瞬时峰值实测 5~7.5°/s（峰峰 2°），
                           # 定 10 留余量；再低就会把手抖当动作放进来。
OPEN_RATE_HI = 35.0        # 到这里完全跟随（°/s）
D_ESCAPE_TAU = 0.30        # 「输出落后读数」的低通，用于判断是不是真的在慢慢转
BIAS_TAU = 1.20            # 静止时零偏收敛的时间常数（秒）
                           # 放慢是为了让偶发误判最多推偏几个 LSB
W_AVG_TAU = 0.40           # 学零偏前先把角速度做 0.4 s 平均（秒）
STILL_NET_DEG = 2.0        # 1 秒净转角小于它 ⇒ 只是来回晃，不是真在转（度）
BIAS_LIMIT = 120.0         # 单轴零偏物理上限（LSB，≈7.3°/s）

# ---- 鼠标灵敏度（触摸板滑动 → 指针位移的倍率）----
MOUSE_GAIN_MIN = 0.2
MOUSE_GAIN_MAX = 5.0

# ---- 自动量程（没标 ±90° 时的兜底）----
# 两个静止姿态之间：重力角差 Δθ 是真实的，积分角差 Δraw 是测的，
# 两者相除就是量程比例。注意必须用「有符号」的 θ（atan2），
# 旧版用 acos（无符号）再按积分符号补，结果学出了负比例。
SPAN_MIN_DEG = 30.0        # 至少转这么多才学（度）
SPAN_MAX_DEG = 160.0       # 超过它可能转了整圈，有 360° 歧义，不学
SPAN_BLEND = 0.15          # 每次学习走多少（越小越稳，反正会反复学）
# 陀螺角速度取模长后，这个比例本该一直 ≈1.0，剩下的偏差只可能来自
# 陀螺本身的刻度误差（规格 ±2%）。窗口开大只会放进坏样本 —— 实测
# 0.882 这种值就是旧版本学歪的，导致每转都少积 12%，再被重力一路补。
SCALE_LO = 0.94            # 允许学到的量程下限
SCALE_HI = 1.06            # 上限
SPAN_STILL_G = 0.06        # 静止学习点要求 |a| 离 1g 多近（g）

FONT = ("Microsoft YaHei UI", 9)
FONT_B = ("Microsoft YaHei UI", 9, "bold")
FONT_MONO = ("Consolas", 9)
FONT_BIG = ("Consolas", 26, "bold")
FONT_MID = ("Consolas", 12, "bold")
FONT_SM = ("Consolas", 8)

BG = "#1b1c22"
PANEL = "#242631"
FG = "#e8e8ee"
DIM = "#8b8fa3"
ACCENT = "#4fc3f7"
OK = "#66bb6a"
WARN = "#ffb74d"
ERR = "#ef5350"
EDGE = "#33364a"


def _jacobi3(A):
    """3×3 实对称矩阵的特征分解（Jacobi 旋转），返回 (特征值, 特征向量列)。

    手写是因为不能依赖 numpy（打包体积 + 冻结环境的坑）。迭代到非对角
    元素足够小为止，3×3 也就十几轮。
    """
    a = [row[:] for row in A]
    V = [[1.0 if i == j else 0.0 for j in range(3)] for i in range(3)]
    for _ in range(30):
        off = abs(a[0][1]) + abs(a[0][2]) + abs(a[1][2])
        if off < 1e-14:
            break
        for p in range(3):
            for q in range(p + 1, 3):
                if abs(a[p][q]) < 1e-16:
                    continue
                th = (a[q][q] - a[p][p]) / (2.0 * a[p][q])
                t = (1.0 if th >= 0 else -1.0) / (abs(th) + math.sqrt(th * th + 1.0))
                c = 1.0 / math.sqrt(t * t + 1.0)
                s2 = t * c
                for k in range(3):
                    akp, akq = a[k][p], a[k][q]
                    a[k][p] = c * akp - s2 * akq
                    a[k][q] = s2 * akp + c * akq
                for k in range(3):
                    apk, aqk = a[p][k], a[q][k]
                    a[p][k] = c * apk - s2 * aqk
                    a[q][k] = s2 * apk + c * aqk
                for k in range(3):
                    vkp, vkq = V[k][p], V[k][q]
                    V[k][p] = c * vkp - s2 * vkq
                    V[k][q] = s2 * vkp + c * vkq
    return [a[i][i] for i in range(3)], V


def wrap180(x: float) -> float:
    """把角度折到 (-180, 180]。"""
    x = (x + 180.0) % 360.0 - 180.0
    return 180.0 if x == -180.0 else x


def _ramp(x: float, lo: float, hi: float) -> float:
    """0 → 1 的平滑过渡（smoothstep）：x≤lo 给 0，x≥hi 给 1。"""
    if x <= lo:
        return 0.0
    if x >= hi:
        return 1.0
    u = (x - lo) / (hi - lo)
    return u * u * (3.0 - 2.0 * u)


def _gate_of(rate, d_lp, sz: float) -> float:
    """抗手抖的跟随系数：0 = 冻结输出，1 = 完全跟随。

    两条判据取较大者：
      · 瞬时转速够大（真在打方向）→ 立刻跟随，不能有延迟；
      · 输出持续偏离读数（真在慢转）→ 放开，不会卡死。
    手抖瞬时转速 5~7.5°/s，够不到 OPEN_RATE_LO；零均值往复也让 d_lp
    长不起来，于是两条都判 0 ⇒ 冻结。sz 是冻结半径（度）。
    """
    if sz <= 1e-6:
        return 1.0
    return max(_ramp(abs(rate or 0.0), OPEN_RATE_LO, OPEN_RATE_HI),
               _ramp(abs(d_lp), sz * 0.67, sz * 1.67))


def _center_dead(ang: float, dz: float, limit: float) -> float:
    """中心死区 + 归一化输出：|ang| ≤ dz 输出 0，超出后线性接满舵。

    去掉 dz 再按 (limit-dz) 归一，满舵仍是 ±1.0；如果改成整体缩放
    ang/limit 再压死区，锁到锁就打不满。
    """
    if dz > 1e-6 and limit > dz:
        if abs(ang) <= dz:
            return 0.0
        v = math.copysign((abs(ang) - dz) / (limit - dz), ang)
        return max(-1.0, min(1.0, v))
    return max(-1.0, min(1.0, ang / max(1e-6, limit)))


def _output_of(ang, smooth, dz, limit):
    """输出整形：返回 (out, smooth, in_dead)。

    死区必须看**读数 ang**，不能看抗手抖之后的 smooth —— 这是关键：
    抗手抖会把 smooth 冻在偏离位置（比如 −7.8°），等手扶回中位时读数
    已经到 −0.7° 了，若死区拿 smooth 去判，永远判不进死区，输出还挂着
    −0.0107（＝−4.8°），表现就是「死区好像没有」。
    进死区时顺手把 smooth 归零，解冻后从 0 开始接，不会从旧值往回爬。
    """
    if dz > 1e-6 and abs(ang) <= dz:
        return 0.0, 0.0, True
    return _center_dead(smooth, dz, limit), smooth, False


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def _angle_about(g0, g1, axis):
    """g0 → g1 绕 axis 转过的角度（度，-180..180）。退化时返回 None。

    重力是刚体上的向量，绕固定轴转动时它在垂直于该轴的平面内旋转，
    转过的角度就是真实转角 —— 与用户凭手感估的 90° 无关。
    """
    def perp(g):
        pr = _dot(g, axis)
        return _norm((g[0] - pr * axis[0], g[1] - pr * axis[1],
                      g[2] - pr * axis[2]))
    a, b = perp(g0), perp(g1)
    if a is None or b is None:
        return None
    return math.degrees(math.atan2(_dot(_cross(axis, a), b), _dot(a, b)))


def _norm(v):
    m = math.sqrt(_dot(v, v))
    if m < 1e-9:
        return None
    return (v[0] / m, v[1] / m, v[2] / m)


def _trust(na) -> float:
    """重力方向的可信度权重（0~1），由加速度模长离 1g 多远决定。"""
    dg = abs(na - 1.0)
    if dg <= TRUST_G_FULL:
        return 1.0
    if dg >= TRUST_G_NONE:
        return 0.0
    return (TRUST_G_NONE - dg) / (TRUST_G_NONE - TRUST_G_FULL)


def _trust_rate(ar) -> float:
    """转得越快，越不该用重力去「修正」积分。

    加速度计本身没错，但它量的是「重力 + 手给的加速度」，转起来以后方向
    就偏了 20~30°。静止时它给的是绝对真值，转起来以后它只是个带噪声的
    参考 —— 还按同样力度去拉，读数速度就会忽快忽慢（实测角速度在 0.6~
    1.3 倍之间摆），手上就是一顿一顿的。所以按转速把修正权重降下来：
    慢转时全信（绝对精度靠它），快转时只留一点点（防止跑偏），
    真正的位置由陀螺积分负责。
    """
    if ar <= TRUST_RATE_FULL:
        return 1.0
    if ar >= TRUST_RATE_MIN:
        return TRUST_RATE_FLOOR
    f = (ar - TRUST_RATE_FULL) / (TRUST_RATE_MIN - TRUST_RATE_FULL)
    return 1.0 + (TRUST_RATE_FLOOR - 1.0) * f


def _rate_along(w, axis) -> float:
    """角速度：取 w 的**模长**，符号由投影给出，单位 °/s。

    为什么不用 dot(w, axis)：那个式子带着 cosβ（β = 配置转轴与真实转轴
    的夹角）。转轴一旦被在线精修、β 变小，同一个物理转速就会算出更大的
    角速度，量程被迫同比缩小 —— 实测出现 scale 从 1.00 一步跳到 0.654，
    紧接着快甩时读数偏 80°。用模长就和转轴估计彻底解耦：转轴再准，
    也只是让符号更可靠，增益始终是 1.0。
    """
    m = math.sqrt(_dot(w, w))
    if m < 1e-9:
        return 0.0
    r = m / GYRO_SCALE
    return -r if _dot(w, axis) < 0.0 else r


# ---------------------------------------------------------------- 配置
def _cfg_dir() -> str:
    base = os.environ.get("LOCALAPPDATA") or os.path.expanduser("~")
    d = os.path.join(base, "DSE-Wheel-Simple")
    os.makedirs(d, exist_ok=True)
    return d


def _cfg_file() -> str:
    return os.path.join(_cfg_dir(), "config.json")


DEFAULTS = {
    "cfg_ver": 6,         # 配置版本：老配置里存着旧默认值，需要迁移
    "limit": 450.0,       # 上限角度（单边）
    "sensitivity": 1.0,
    # 中心死区：真·死区，和抗手抖是两回事。
    # |角度| ≤ 1° 一律输出 0，超出后从 0 线性接到满舵（±limit）。
    # 它只负责「中位附近不输出碎步」，不参与抖动抑制。
    "deadzone": 1.0,
    # 抗手抖：零速保持的冻结半径（度）。输出靠「是不是真的在转」判断
    # 跟不跟；小于这个半径的往复抖动一律不动，实测手扶着时输出峰峰
    # 0.000°（读数本身在抖 0.89°）。2.5° 对应 450° 量程的 0.56%。
    "steady": 2.5,
    "wx": 0.2,            # 转轴权重（X 辅助）
    "wy": 1.0,            # 转轴权重（Y 主）
    "wz": 0.2,            # 转轴权重（Z 辅助）
    "invert": False,
    "vjoy_id": 1,
    # 触摸板 → 系统鼠标：手指滑动移指针，按下触摸板 = 左键。
    # 相对位移（不是绝对映射），1.5 倍意味着滑过整块板，指针走 1.5 屏。
    # 默认开：不碰触摸板时它什么都不做，误操作风险只在「按下」那一下。
    "mouse": True,
    "mouse_gain": 1.5,
    "scale": 1.0,
    "origin": 0.0,
}


def load_cfg() -> dict:
    cfg = dict(DEFAULTS)
    try:
        with open(_cfg_file(), "r", encoding="utf-8") as f:
            got = json.load(f)
        for k in DEFAULTS:
            if k in got:
                cfg[k] = type(DEFAULTS[k])(got[k])
        # 迁移：v3 曾把死区默认值 1.5° 清成 0（当时以为「重力锚定之后
        # 就不抖了」，实测手扶着还有 1° 上下的往复抖动）。
        # v6 起 deadzone 恢复「中心死区」的本义，抗手抖拆到独立的
        # steady。v5 及以前的 deadzone 值其实是冻结半径（2.5 或用户
        # 自己调的 4.0），原样搬到 steady，deadzone 归到新默认 1.0，
        # 否则老配置会把 4.0 当成 ±4° 的中心死区。
        if int(got.get("cfg_ver", 1)) < 6:
            if "steady" not in got:
                # 老配置的 deadzone 就是冻结半径，原值搬到 steady（可以是 0
                # = 用户主动关掉了抗手抖）；没存过 deadzone 就用默认半径。
                cfg["steady"] = (float(got["deadzone"])
                                 if "deadzone" in got
                                 else float(DEFAULTS["steady"]))
            cfg["deadzone"] = float(DEFAULTS["deadzone"])
        # 量程一律校验范围。旧版 _solve 在「手没转到位」时会算出
        # 90/Δraw，实测把 -0.0459 写进了配置 —— 负号（反向）+ 只有
        # 4.6% 的增益，等于陀螺积分彻底失效，全靠融合去拽，读数当然
        # 「怎么标都不对」。凡是超出 0.92~1.08 的值一律归位。
        if not (0.92 <= abs(cfg["scale"]) <= 1.08):
            cfg["scale"] = 1.0
        cfg["cfg_ver"] = 6
    except Exception:
        pass
    return cfg


def save_cfg(cfg: dict) -> None:
    try:
        with open(_cfg_file(), "w", encoding="utf-8") as f:
            json.dump(cfg, f, ensure_ascii=False, indent=2)
    except Exception:
        pass


# ---------------------------------------------------------------- 角度解算
# 标定点最少需要转过的积分角（度）。低于它说明「没真的转过去」。
# 门槛不能太低：手只挪了 20° 就点「标 +90°」，算出来的比例误差是
# 四倍级别的，一旦采纳，之后每帧积分都被放大，读数会疯狂乱跳。
MIN_SPAN_RAW = 40.0
# 标定 ±90° 时积分角的合理上限。超过它多半是手滑多转了整圈：
# 量程比例会照算，但齿轮比就错了（转一整圈不再对应 360° 显示）。
# 程序不拒绝标定，但会在状态栏提醒。
MAX_SPAN_RAW = 270.0
# 坏帧保护：真实方向盘打不到 2000°/s，超大的角速度采样多半是 USB
# 传输毛刺。丢掉这一帧，防止一帧坏数据让角度瞬间跳一圈。
RATE_MAX = 2000.0
# 量程比例的合理范围。角速度取三轴模长后，比例按定义就是 1.0，
# 可学的只剩陀螺本身的刻度误差（规格 ±2%）。窗口开大只会放进坏
# 样本：旧版允许 [0.3, 10]，实测「只转 25° 就标 +90°」被算成 3.60，
# 之后读数彻底失控。这里只放 ±12%。
SCALE_MIN, SCALE_MAX = 0.88, 1.12


class Steering:
    """显示角 = (陀螺积分 − 原点) × 量程比例。

    raw 从程序启动开始积分，永不清零（多圈信息全在它里面）；
    「标定 0°」只是记下当前 raw 作为原点，所以无论标定前转了多少圈，
    标定后读数都从 0 开始 —— 不会再凭空多一圈。
    量程比例由 ±90° 标定点算出，符号保留（转轴反向时比例为负，
    显示角方向自动修正，不需要翻转转轴、也不破坏积分连续性）。
    """

    def __init__(self):
        self.wx = DEFAULTS["wx"]
        self.wy = DEFAULTS["wy"]
        self.wz = DEFAULTS["wz"]
        self.scale = 1.0          # 有符号：显示角 = (raw−origin) × scale
        self.origin = 0.0

        self.raw = 0.0            # 未缩放的陀螺积分（度），只给 ±90° 标定用
        self.theta = 0.0          # 融合后的绝对角（度，相对「标定 0°」）
        self.theta_grav = None    # 重力直接算出的角（度），不可用时为 None
        self.rate = 0.0

        self._axis = _norm((self.wx, self.wy, self.wz)) or (0.0, 1.0, 0.0)
        self._u = None             # 转角平面内指向 g_ref 的单位向量
        self._v = None             # _v = axis × _u，转角正方向

        self._bias = [0.0, 0.0, 0.0]
        self._calib_buf = []
        self.calibrated = False
        self._prev_t = None

        self.still = False             # 当前是否判定为静止（UI 显示）
        self.grav_lock = False         # 当前是否以重力为绝对参考（UI 显示）
        self._tg_prev = None           # 上一帧重力角（做物理可行性检查）
        self.grav_rate = 0.0           # 融合改正速度（°/s，诊断用）
        self.ref_err = 0.0             # 最近一次融合残差（°，诊断用）
        self._unw_t = 0.0              # 残差长期过大（整圈认错支）的计时
        self.ref_fixes = 0             # 累计「回正」次数
        self._ref_flash = 0.0          # 刚回正过的高亮计时（秒）
        self._last_still = False       # 上一帧的静止状态（用于上升沿）
        self._still_t0 = None          # 本轮「持续静止」的起点（秒）
        self._raw_hist = []            # (t, raw) 采样，用于判 1 秒净转角
        self._w_avg = None             # 静止时角速度的慢平均（学零偏用）

        # 自动量程：没做过 ±90° 标定时，用两个静止点之间的重力角差
        # 反推「积分角 → 真实角」的比例。
        self.auto_span = False         # 由 App 在「未标定」时打开
        self._span_ref = None          # 上一个静止点 (theta_grav, raw)
        self._ratio = None             # 学到的比例估计

        # 重力：标定姿态 + 低通方向 + 静止判据窗口
        self.g_ref = None              # 标定 0° 时的重力方向
        self._g_hist = []              # 最近重力样本（取平均抗抖动）
        self._g_slow = None            # 快低通（算角度）
        self._g_still = None           # 慢低通（判静止）
        self._g_win = []               # [(t, g_still)]，判静止用

        # 在线转轴精修：转动帧重力样本的一、二阶矩
        self._gn = 0
        self._gs = [0.0, 0.0, 0.0]
        self._gq = [[0.0] * 3 for _ in range(3)]
        self._g_first = None
        self._g_span = 0.0
        self._g_raw = []
        self._ax_t = -99.0
        self.scale0 = 1.0              # 标定得到的量程（限幅基准）

        # 标定点（raw 读数）
        self.raw_zero = None
        self.raw_plus = None
        self.raw_minus = None
        self.spans_ok = 0             # 已接受并生效的量程点数
        self.span_overshoot = False   # 标定 ±90° 时疑似多转了整圈
        self.span_short = False       # 转得太少（< MIN_SPAN_RAW），不算数
        self.span_unreliable = False  # 重力测不出实际转角，拒绝猜

        # 标定期间的运动统计：用来从重力测出「实际转了多少度」。
        # 用户很难凭手感转过正 90°（实测有人转成了 100°），按名义 90°
        # 去算量程会留下 10% 的比例误差 —— 转几圈后就是几十度。
        self._pca = [[0.0] * 3 for _ in range(3)]   # Σ w·wᵀ
        self._wsum = [0.0, 0.0, 0.0]                # Σ w
        self.g_plus = None
        self.g_minus = None
        self.theta_plus = None        # 重力测出的实际转角
        self.theta_minus = None

        self.turns = 0
        self.angle_now = 0.0

    # -- 参数 ---------------------------------------------------------
    def set_weights(self, wx, wy, wz) -> bool:
        a = _norm((wx, wy, wz))
        if a is None:
            return False
        self.wx, self.wy, self.wz = wx, wy, wz
        # 注意：换转轴会改变每度累计率（cosβ），已完成的量程标定
        # 补偿的是旧轴。调用方在已标定时应提示用户重新标定。
        self._axis = a
        return True

    @property
    def axis(self):
        return self._axis

    # -- 零偏 ---------------------------------------------------------
    def add_calib(self, gx, gy, gz) -> bool:
        self._calib_buf.append((gx, gy, gz))
        if len(self._calib_buf) >= CALIB_FRAMES:
            n = len(self._calib_buf)
            self._bias = [sum(v[i] for v in self._calib_buf) / n
                          for i in range(3)]
            self._calib_buf.clear()
            self.calibrated = True
            return True
        return False

    @property
    def calib_progress(self) -> float:
        return 1.0 if self.calibrated else len(self._calib_buf) / float(CALIB_FRAMES)

    def _g_avg(self, n=120):
        """最近 n 帧的平均重力方向（取点时手柄通常是停住的）。"""
        h = self._g_hist[-n:]
        if not h:
            return None
        return _norm([sum(v[i] for v in h) / len(h) for i in range(3)])

    # -- 重力几何：把姿态翻译成绝对角 -------------------------------
    def _recompute_plane(self):
        """由 g_ref 与转轴重建转角平面：u 指向 g_ref，v = axis × u。

        θ = atan2(g·v, g·u)：手柄处于标定姿态时 g 沿 u，θ=0；
        绕轴转过 θ 后，g 转过同样的角度，θ 就等于物理转角。
        这是精确的几何关系（不是 acos 近似），误差只来自 g 的噪声。
        要求 g_ref 不平行于转轴，否则投影退化，直接放弃。
        """
        self._u = self._v = None
        if self.g_ref is None:
            return
        a = self._axis
        p = _dot(self.g_ref, a)
        per = _norm([self.g_ref[i] - a[i] * p for i in range(3)])
        if per is None or math.sqrt(max(0.0, 1.0 - p * p)) < 0.30:
            return
        self._u = per
        # 注意方向：重力是在**机体坐标系**里测的。机体绕轴转 +θ，重力
        # 在机体系里看起来转的是 −θ。所以取 v = u × axis（而不是
        # axis × u），θ 才和陀螺积分同号 —— 否则量程会学成负的，
        # 读数方向整个反掉（实测过：θ=+106 而 raw=−95）。
        self._v = _norm(_cross(per, a))

    def _grav_angle(self, g):
        """重力给出的绝对角（度）；几何退化时返回 None。"""
        if self._u is None or self._v is None:
            return None
        return math.degrees(math.atan2(_dot(g, self._v), _dot(g, self._u)))

    def _motion_axis(self):
        """标定期间的实际转轴（角速度主轴）。信息不足时返回 None。"""
        m = self._pca
        if m[0][0] + m[1][1] + m[2][2] < 5e7:      # 转得太少，不可信
            return None
        v = _norm(self._wsum) or (0.0, 1.0, 0.0)
        for _ in range(60):
            v = _norm([m[i][0] * v[0] + m[i][1] * v[1] + m[i][2] * v[2]
                       for i in range(3)])
            if v is None:
                return None
        return v

    # -- 标定 ---------------------------------------------------------
    def mark_zero(self):
        """把当前姿态记为 0°。

        记下此刻的重力方向 g_ref，并据此建立转角平面 —— 之后读数就是
        「相对这个姿态转了多少度」，由重力直接解出，不再依赖积分与零偏。
        """
        self.raw_zero = self.raw
        self.theta = 0.0
        self.angle_now = 0.0
        self.turns = 0
        # 取「此刻」的重力方向，不能拿最近一小段历史平均 —— 用户点了
        # 标定但手刚停下时，历史里混着运动帧，g_ref 会偏好几度，之后
        # 每次回中都差这么多（实测 4.3°）。_g_slow 是 30 ms 低通，够稳。
        if self._g_slow is not None:
            self.g_ref = _norm(self._g_slow)
        h = self._g_hist[-60:]
        if self.g_ref is None and h:
            self.g_ref = _norm([sum(v[i] for v in h) / len(h) for i in range(3)])
        self._recompute_plane()
        self.ref_fixes = 0
        self.ref_err = 0.0
        self._ref_flash = 0.0
        self.grav_lock = False
        self.still = False
        self._last_still = False
        self._still_t0 = None
        self._raw_hist = []
        self._w_avg = None
        self.grav_rate = 0.0
        self.theta_grav = None
        self._tg_prev = None
        self._g_win.clear()
        # 自动量程记录从头开始（标定前的位置没有参考价值）
        self._span_ref = None
        self._ratio = None
        # 从这一刻开始累计运动，供 ±90° 标定时反推实际转角
        self._pca = [[0.0] * 3 for _ in range(3)]
        self._wsum = [0.0, 0.0, 0.0]
        self._gn = 0
        self._gs = [0.0, 0.0, 0.0]
        self._gq = [[0.0] * 3 for _ in range(3)]
        self._g_first = None
        self._g_span = 0.0
        self._g_raw = []

    def mark_plus90(self):
        self.raw_plus = self.raw
        self.g_plus = self._g_avg()
        self._solve()

    def mark_minus90(self):
        self.raw_minus = self.raw
        self.g_minus = self._g_avg()
        self._solve()

    def _solve(self):
        """量程比例 = 实际转角 / Δraw，保留符号。

        硬规则：**实际转角必须由重力测出来**，绝不拿用户嘴里的「90°」
        去除以 Δraw。手转多少没人知道 —— 实测只转 40° 就点「标 +90°」，
        旧逻辑会算出 scale=2.25（只转 25° 是 3.60），看着还挺「成功」，
        之后每帧积分放大 2~3 倍，重力融合拼命往回拽，读数乱跳、
        速度忽快忽慢。这就是「标定完更不准」的直接来源。

        测不出来（转轴估计不可信、标定姿态让投影退化）就不标，
        置 span_unreliable 让界面讲清楚，而不是偷偷用名义值凑一个。
        """
        self.spans_ok = 0
        self.span_overshoot = False
        self.span_unreliable = False
        self.span_short = False
        if self.raw_zero is None:
            return
        axis = self._motion_axis()
        ratios = []
        for nominal, mark, gm in ((90.0, self.raw_plus, self.g_plus),
                                  (-90.0, self.raw_minus, self.g_minus)):
            if mark is None:
                continue
            d = mark - self.raw_zero
            if abs(d) > MAX_SPAN_RAW:
                self.span_overshoot = True
                continue
            if abs(d) < MIN_SPAN_RAW:
                self.span_short = True
                continue
            t = None
            if axis is not None and gm is not None and self.g_ref is not None:
                t = _angle_about(self.g_ref, gm, axis)
            if t is None:
                self.span_unreliable = True     # 重力测不出，不猜
                continue
            if t * d < 0:
                t = -t                              # 与积分方向对齐
            if abs(t) < MIN_SPAN_RAW:
                self.span_short = True
                continue
            if nominal > 0:
                self.theta_plus = t
            else:
                self.theta_minus = t
            r = t / d
            if SCALE_MIN <= abs(r) <= SCALE_MAX:
                ratios.append(r)
                self.spans_ok += 1
            else:
                self.span_unreliable = True
        if ratios:
            self.scale = sum(ratios) / len(ratios)
            self.scale0 = self.scale
            # 读数由重力给出（theta），这里只更新积分用的比例，
            # 不覆盖 angle_now —— 否则界面会跳回「纯积分」的值

    @property
    def valid_spans(self) -> int:
        return self.spans_ok

    @property
    def marks_done(self) -> int:
        return sum(1 for v in (self.raw_zero, self.raw_plus, self.raw_minus)
                   if v is not None)

    # -- 主循环 -------------------------------------------------------
    def update(self, gx, gy, gz, ax, ay, az, t) -> None:
        if not self.calibrated:
            # 零偏只在「真的静止」时采样。判据必须严：用户启动时手柄
            # 常常还在动，一旦把运动记成零偏，之后每帧都积出一个恒定
            # 角速度（实测污染成 6.4°/s，30 秒就多出一整圈）。
            # 要求三轴幅值 < 80 LSB 且**连续** 0.3 s，中间一动就重来。
            amp = math.sqrt(gx * gx + gy * gy + gz * gz)
            if amp < STILL_LSB:
                self.add_calib(gx, gy, gz)
            else:
                self._calib_buf.clear()
            self._prev_t = t
            return

        dt = 0.0 if self._prev_t is None else t - self._prev_t
        self._prev_t = t
        if dt <= 0.0 or dt > 0.25:
            dt = 0.0

        w = (gx - self._bias[0], gy - self._bias[1], gz - self._bias[2])
        rate = _rate_along(w, self._axis)
        bad = abs(rate) > RATE_MAX
        if bad:                        # 坏帧：整帧丢弃（角和角速度都不可信）
            rate = 0.0
        self.rate = rate
        if dt > 0.0:
            self.raw += rate * dt                  # 未缩放，只给 ±90° 标定用
            self.theta += rate * self.scale * dt   # 积分角：重力会持续拉正

        # 累计运动（Σw·wᵀ 与 Σw），供 ±90° 标定反推实际转角。
        # 门槛 5°/s：零偏残差只有 0.03°/s 量级，占比 <1%，不影响主轴；
        # 设 12°/s 时「慢慢转」那一类标定会全部失败（实测 12°/s 刚卡线），
        # 用户只会看到「标定不出来」，而不是「转得太快」。
        if abs(rate) > 5.0:
            for i in range(3):
                self._wsum[i] += w[i]
                for j in range(3):
                    self._pca[i][j] += w[i] * w[j]

        # ---- 重力：绝对角 + 静止判据 ----
        gn = _norm((ax, ay, az))
        if gn is None:
            self._update_out()
            return
        if bad:                        # 坏帧：整帧丢弃（角和角速度都不可信）
            self._update_out()
            return
        # 3 帧中值滤波：单帧毛刺被直接剔掉，真实运动只延迟一帧。
        # 不能用「跳变超过 X° 就丢弃」—— 手在平移（不是转动）时加速度
        # 会持续污染方向，那样会把重力方向整整冻住几秒（实测出现过）。
        self._g_raw.append(gn)
        if len(self._g_raw) > 3:
            self._g_raw.pop(0)
        if len(self._g_raw) == 3:
            gn = _norm([sorted(v[i] for v in self._g_raw)[1] for i in range(3)]) or gn
        self._g_hist.append(gn)
        if len(self._g_hist) > 240:
            self._g_hist.pop(0)
        if self._g_slow is None:
            self._g_slow = gn
            self._g_still = gn
        elif dt > 0.0:
            k1 = min(1.0, dt / GRAV_LP_TAU)
            self._g_slow = _norm([self._g_slow[i] + (gn[i] - self._g_slow[i]) * k1
                                  for i in range(3)]) or self._g_slow
            k2 = min(1.0, dt / GRAV_STILL_TAU)
            self._g_still = _norm([self._g_still[i] + (gn[i] - self._g_still[i]) * k2
                                   for i in range(3)]) or self._g_still

        # 静止 = 重力方向在 0.3 s 内几乎没动。
        # 注意不能拿角速度判：零偏一旦偏了，静止时角速度读数就是错的，
        # 会永远判不出静止，零偏也永远修不回来（这正是上一版死锁的原因）。
        # 窗口里存**原始方向**，不能存 _g_still：那是 0.2 s 低通，慢转
        # 25°/s 时它把 0.3 s 内 7.5° 的变化压成 0.2°，判据在起步的
        # 100 ms 内会误报「静止」，ZUPT 随即把这段转动学进零偏 ——
        # 实测 biasY 一次吃掉 36 LSB（1.9°/s），之后每次慢转少积 8%，
        # 标 ±90° 时 Δraw 只有 80° 而不是 90°。
        self._g_win.append((t, gn))
        while len(self._g_win) > 2 and t - self._g_win[0][0] > STILL_WIN_S:
            self._g_win.pop(0)
        dev = 0.0
        for _, g in self._g_win:
            dev = max(dev, math.degrees(math.acos(
                max(-1.0, min(1.0, _dot(g, gn))))))

        # 第二条判据：1 秒内的**净转角**。
        # 「慢慢转」和「手扶着来回晃」在方向变化量上长得一样（都是几度），
        # 区别只在于有没有净位移：慢转 8°/s 一秒净走 8°，晃动来回抵消
        # 只剩零偏那点残余。只靠 dev 时，扶着方向盘的手抖（实测峰峰
        # 4.5°、1.4 Hz）会被判成「一直在动」，零偏永远学不到，积分
        # 持续漂 0.37°/s，读数被融合拽着走，晃动量反而被放大。
        if not self._raw_hist or t - self._raw_hist[-1][0] >= 0.05:
            self._raw_hist.append((t, self.raw))
        while len(self._raw_hist) > 2 and t - self._raw_hist[0][0] > 1.0:
            self._raw_hist.pop(0)
        net = 0.0
        if len(self._raw_hist) >= 15:
            net = abs(self.raw - self._raw_hist[0][1])

        self.still = (len(self._g_win) >= 10
                      and (dev < STILL_G_TOL or net < STILL_NET_DEG))
        # 静止还要**站住一段时间**才算数：判据本身有 0.3 s 的窗口滞后，
        # 刚从静止起步的那一刻窗口里还全是旧样本，会短暂误报。零偏一旦
        # 被这样污染就退不回来（静止时学的是 0，不会自己回正）。
        if self.still:
            if self._still_t0 is None:
                self._still_t0 = t
        else:
            self._still_t0 = None
        held = 0.0 if self._still_t0 is None else t - self._still_t0
        # 零偏只在「稳到几乎没抖动、且已经稳住一会儿」时才动
        quiet = (held >= STILL_HOLD_S and dev < ZUPT_G_TOL)

        # 绝对角：重力投影。不经过零偏、不经过量程，所以永不累积误差。
        tg = self._grav_angle(self._g_slow)
        na = math.sqrt(ax * ax + ay * ay + az * az) / ACCEL_SCALE
        if tg is not None and dt > 0.0:
            # 低通滞后补偿：一阶低通对「匀速变化的角」的群延迟正好是 τ，
            # 200°/s 时就是 6°。不补的话读数会一直落后于真实姿态，
            # 补上之后融合才敢用短时间常数，不会变成「刹车」。
            tg = wrap180(tg + rate * GRAV_LP_TAU)
        self.theta_grav = tg

        # 融合：把积分角持续拉向重力角，但按「加速度有多脏」加权。
        # 实测（真机日志）：快转时 |a| 偏离 1g 的中位数就有 0.17，
        # 方向误差二三十度 —— 这种帧的重力角是纯噪声，一点都不能信；
        # 慢转/静止时偏离只有 0.008，可以完全信。所以不用开关，用权重。
        trust = _trust(na)
        # 物理可行性：重力方向在机体系里最多以「机体转速」反向旋转。
        # 若重力角一帧内走得比陀螺还快一大截，那一定是平移把加速度向量
        # 拧歪了 —— 实测快甩时 |a| 在 1.36↔0.80 之间横跳，重力角 0.2 s
        # 走了 120°，而陀螺同期只积出 52°。这种帧的重力角必须作废，
        # 否则会把读数硬拽过去（那 120° 是假的，最大只能 52°）。
        if tg is not None and dt > 0.0 and self._tg_prev is not None:
            jump = abs(wrap180(tg - self._tg_prev)) / dt
            if jump > abs(rate) * 1.5 + 60.0:
                trust = 0.0
        self._tg_prev = tg
        if tg is not None and trust > 0.0 and dt > 0.0:
            # 注意 theta 是**连续角**（可以超过 ±180），重力角只有主值，
            # 所以残差必须 wrap180 —— 这样融合既能把绝对位置钉住，
            # 又不会在跨 ±180 时把读数拽回另一侧。
            err = wrap180(tg - self.theta)
            # 兜底：残差长期大于 120° 说明整圈认错支了（只在极端情况下
            # 可能发生），直接把 theta 对齐重力，不再一点点拉。
            if trust > 0.6 and abs(err) > 120.0:
                self._unw_t += dt
                if self._unw_t > 0.8:
                    self.theta += err
                    self._unw_t = 0.0
                    err = 0.0
            else:
                self._unw_t = 0.0
            # τ 随转速连续变化：慢转时重度信任重力（读数≈重力角，不会
            # 「追着走」），快转时放开给陀螺。中间线性过渡，不做分段开关，
            # 否则转速穿过阈值时融合强度会突变，手感上就是一顿一顿的。
            ar = abs(rate)
            if ar <= FUSE_RATE_LO:
                tau = FUSE_TAU_SLOW
            elif ar >= FUSE_RATE_HI:
                tau = FUSE_TAU_FAST
            else:
                f = (ar - FUSE_RATE_LO) / (FUSE_RATE_HI - FUSE_RATE_LO)
                tau = FUSE_TAU_SLOW + (FUSE_TAU_FAST - FUSE_TAU_SLOW) * f
            g_rate = _trust_rate(ar)
            corr = err * (1.0 - math.exp(-dt / tau)) * trust * g_rate
            lim = FUSE_MAX_CORR * dt
            corr = min(lim, max(-lim, corr))
            self.theta += corr
            self.grav_rate = corr / dt
            self.grav_lock = True
            self.ref_err = err
            if trust > 0.6 and abs(err) > 3.0 and abs(corr) >= lim * 0.999:
                self._ref_flash = 1.2            # 正在被重力拉回，界面提示
                self.ref_fixes += 1
        else:
            self._unw_t = 0.0
            self.grav_lock = False
            self.grav_rate = 0.0

        # 静止时：零速修正把残差学进零偏；顺便学量程、精修转轴
        if self.still and dt > 0.0:
            # 角速度取 0.4 s 的指数平均：扶着方向盘时手一抖单帧能到
            # 40°/s，逐帧学进去零偏会被顶飞，之后读数匀速爬走。来回
            # 晃动在平均里自己抵消，剩下的才是真零偏。
            if self._w_avg is None:
                self._w_avg = list(w)
            else:
                ka = min(1.0, dt / W_AVG_TAU)
                for i in range(3):
                    self._w_avg[i] += (w[i] - self._w_avg[i]) * ka
            if quiet:
                kb = min(1.0, dt / BIAS_TAU)
                for i in range(3):
                    self._bias[i] += self._w_avg[i] * kb
                self._clamp_bias()
            if abs(na - 1.0) <= SPAN_STILL_G:
                self._settle(tg)
        self._last_still = self.still
        self._axis_refine(gn, rate, t)
        # 转角平面建不起来（标定时的姿态里转轴几乎与重力平行）时，
        # 转轴一旦被精修成真正的转轴，就再试一次 —— 否则整个会话都会
        # 退化成纯积分。
        if self._u is None and self.g_ref is not None and self.still:
            self._recompute_plane()

        if self._ref_flash > 0.0:
            self._ref_flash = max(0.0, self._ref_flash - dt)
        self._update_out()

    def _update_out(self) -> None:
        # theta 保持**连续**：方向盘要能打到 ±450°，钳在 ±180 就打不满
        # 一半。多圈之所以安全，是因为重力每隔几十毫秒就把绝对位置钉住
        # 一次（残差按 wrap180 计算，跨 ±180 不会把读数拽回去），
        # 所以「凭空多一圈」在结构上不可能发生。
        self.angle_now = self.theta
        self.turns = int(math.floor((self.theta + 180.0) / 360.0))

    def _clamp_bias(self) -> None:
        """零偏三轴的物理上限。

        零偏就是陀螺静止时的读数，实测在 ±20 LSB 量级；150 LSB ≈ 9°/s。
        任何学习方法（窗口吸收、漂移学习）都不该把它推出这个范围 ——
        一旦推出，每帧都会积出一个恒定的大角速度，读数匀速爬走，
        而「净转角」判据还会把它当成真转动，永远修不回来。
        """
        for i in range(3):
            if self._bias[i] > BIAS_LIMIT:
                self._bias[i] = BIAS_LIMIT
            elif self._bias[i] < -BIAS_LIMIT:
                self._bias[i] = -BIAS_LIMIT

    def _settle(self, tg) -> None:
        """静止点结算：用两个静止姿态之间的重力角差学量程。

        重力角是有符号的绝对角，积分角 raw 也是同一个转向的有符号量，
        两者相除就是「积分 → 真实」的比例。转轴已经改用模长取角速度，
        不再带 cosβ，所以这个比例本该恒等于 1.0；剩下的只是陀螺刻度误差，
        因此窗口收得很窄、每次只走 15%，绝不允许一步把量程拽走。
        旧版在这里允许 [0.60, 1.60] 并且首个样本直接「快照」，
        实测出现 1.000 → 0.654 的一步跳变，接着快甩就偏 80°。
        """
        if tg is None:
            return
        if self._span_ref is None:
            self._span_ref = (tg, self.raw)
            return
        tg0, raw0 = self._span_ref
        dth = wrap180(tg - tg0)
        dr = self.raw - raw0
        if abs(dth) < SPAN_MIN_DEG or abs(dth) > SPAN_MAX_DEG:
            return                                  # 转得太少/太多，不学
        if abs(dr) < 8.0:
            return
        r = dth / dr
        if not (SCALE_LO <= r <= SCALE_HI):
            return                                  # 离谱的估计直接丢掉
        self.scale += (r - self.scale) * SPAN_BLEND
        self._ratio = self.scale
        self.scale0 = self.scale
        self._span_ref = (tg, self.raw)

    def _axis_refine(self, gn, rate, t) -> None:
        """用重力轨迹把转轴估准。

        物理事实：绕固定轴转动时，重力方向在机体坐标系里画一个圆，
        圆的平面法向就是转轴。对「转动帧」的重力样本做协方差分解，
        最小特征向量就是转轴 —— 比配置里手写的权重轴准得多（实测差
        17°，会让 90° 读成 79°），也比用陀螺 PCA 稳（陀螺含零偏手抖）。

        必须检查特征值分离，否则会学到垃圾：只转过一小段弧时，样本
        几乎排成一条线，三个特征值里两个都很小，「最小特征向量」在
        垂直于那条线的整个平面里任意摆动 —— 这种情况必须直接放弃。
        """
        if abs(rate) > 8.0:
            if self._g_first is None:
                self._g_first = gn
                self._g_span = 0.0
            else:
                self._g_span = max(self._g_span, math.degrees(math.acos(
                    max(-1.0, min(1.0, _dot(gn, self._g_first))))))
            self._gn += 1
            for i in range(3):
                self._gs[i] += gn[i]
                for j in range(3):
                    self._gq[i][j] += gn[i] * gn[j]
        if self._gn < 400 or abs(rate) > 60.0 or t - self._ax_t < 1.0:
            return
        n = float(self._gn)
        mean = [self._gs[i] / n for i in range(3)]
        C = [[self._gq[i][j] / n - mean[i] * mean[j] for j in range(3)]
             for i in range(3)]
        if self._g_span < 60.0:
            return                      # 这段只转过一小段弧，平面的法向定不下来
        ev, V = _jacobi3(C)
        order = sorted(range(3), key=lambda i: ev[i])
        l3, l2, l1 = ev[order[0]], ev[order[1]], ev[order[2]]
        # 判据用「共面度」而不是「各向同性」：转过 90° 时样本在平面内
        # 已经明显偏向一个方向（λ2/λ1 ≈ 0.04），但平面本身极干净
        # （λ3/λ2 ≈ 0.003），法向照样可靠。要求 λ2 远高于噪声、λ3 远低于 λ2。
        if l1 <= 1e-12 or l2 < 0.02 * l1 or l3 > 0.10 * l2:
            return                      # 弧太短或样本散乱，不可信
        v3 = _norm([V[i][order[0]] for i in range(3)])
        if v3 is None:
            return
        if _dot(v3, self._axis) < 0.0:
            v3 = (-v3[0], -v3[1], -v3[2])
        if _dot(v3, self._axis) < math.cos(math.radians(60.0)):
            return
        self._gn = 0
        self._gs = [0.0, 0.0, 0.0]
        self._gq = [[0.0] * 3 for _ in range(3)]
        self._g_first = None
        self._g_span = 0.0
        # 拟合干净就直接采纳，否则小步靠拢（防止手抖样本把轴带偏）
        w_new = 1.0 if l3 < 0.02 * l2 else 0.5
        new = _norm([self._axis[i] * (1.0 - w_new) + v3[i] * w_new
                     for i in range(3)])
        if new is None:
            return
        self._axis = new
        self._recompute_plane()

    @property
    def ref_recent(self) -> bool:
        """最近 2 秒内刚做过参考校正（UI 提示用）。"""
        return self._ref_flash > 0.0

    # -- 对外 ---------------------------------------------------------
    @property
    def effective_scale(self) -> float:
        return self.scale

    def angle(self, invert: bool = False) -> float:
        a = self.angle_now
        return -a if invert else a

    def turns_f(self, invert: bool = False) -> float:
        return self.angle(invert) / 360.0


# ---------------------------------------------------------------- 采集线程
class Reader:
    def __init__(self, steering: Steering):
        self.eng = steering
        self.snap = {
            "status": "未连接", "status_color": DIM,
            "device": None, "hz": 0.0, "battery": 0,
            "raw": 0.0, "angle": 0.0, "turns": 0.0, "out": 0.0,
            "calib": 0.0, "calibrated": False, "still": False, "ref": False,
            "plane": True,
            "gyro": (0.0, 0.0, 0.0), "accel": (0.0, 0.0, 0.0),
            "touch": False, "touch_down": False, "touch_xy": (0, 0),
            "mouse": True, "mouse_ok": True,
            "scale": 1.0, "origin": 0.0, "vjoy_ok": False,
            "vjoy_msg": "—",
        }
        self._lock = threading.Lock()
        self._q = queue.Queue()
        # 输出整形：抗手抖冻结 + 中心死区 + 一阶低通
        self._smooth = 0.0
        self._prev_now = None
        self._d_lp = 0.0               # 输出落后读数的低通（判断真慢转）
        self._mouse = mouse_out.MouseOut()
        self._log = None
        self._log_n = 0
        self._run = False
        self._thread = None
        self.cfg = load_cfg()
        self._vjoy = None

    # -- 生命周期 -----------------------------------------------------
    def start(self) -> None:
        if self._thread and self._thread.is_alive():
            return
        self._run = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._run = False
        if self._thread:
            self._thread.join(timeout=1.5)
        # 必须先松左键：程序退出时如果鼠标还按着，之后桌面上点哪儿都是拖拽
        try:
            self._mouse.release()
        except Exception:
            pass
        if self._vjoy:
            try:
                self._vjoy.center_all()
                self._vjoy.close()
            except Exception:
                pass
            self._vjoy = None
        if self._log:
            try:
                self._log.close()
            except Exception:
                pass
            self._log = None
        self._set(status="已停止", status_color=DIM)

    def mouse_release(self) -> None:
        """界面上关掉鼠标映射时立刻调用：松左键、清累计位移。"""
        try:
            self._mouse.release()
            self._mouse.reset()
        except Exception:
            pass

    def command(self, name: str) -> None:
        self._q.put(name)

    def get(self) -> dict:
        with self._lock:
            return dict(self.snap)

    def _set(self, **kw) -> None:
        with self._lock:
            self.snap.update(kw)

    # -- 主循环 -------------------------------------------------------
    def _loop(self) -> None:
        ds = None
        try:
            self._open_vjoy()
            info = dse_hid.list_dualsense()
            if not info:
                self._set(status="未找到手柄（请用 USB 连接）",
                          status_color=ERR)
                return
            pick = None
            for d in info:
                if d.connected_via == "usb":
                    pick = d
                    break
            pick = pick or info[0]
            ds = dse_hid.DualSense(pick, enable_sensors=True)
            ds.try_enable_sensors()
            self._set(device=pick, status="已连接 · %s" %
                      ("USB 有线" if pick.connected_via == "usb" else "蓝牙"),
                      status_color=OK)

            self._open_log()
            t0 = time.perf_counter()
            frames = 0
            last_hz = 0.0          # 相对 t0 的秒数（与 now 同一基准）
            battery = 0
            prev_t = None
            vjoy_next = 0.0
            while self._run:
                self._drain()
                st = ds.read(timeout=0.02)
                if st is None:
                    continue
                frames += 1
                now = time.perf_counter() - t0

                # vJoy 未就绪时每 2 秒重试一次：用户关掉占用进程后自动接上，
                # 不必重启本程序。
                if self._vjoy is None and now >= vjoy_next:
                    vjoy_next = now + 2.0
                    self._open_vjoy()
                if prev_t is None:
                    prev_t = now

                self.eng.update(st.gyro_x, st.gyro_y, st.gyro_z,
                                st.accel_x, st.accel_y, st.accel_z, now)

                # 零偏校准完、手柄第一次停稳时自动置零。
                # 不这么做的话，只要用户忘了点「标定 0°」，转角平面就没建立，
                # 重力角恒为 None ⇒ 融合整段不工作，退化成纯积分（漂移照旧）。
                # 自动置零只确立参考方向，读数在点「标定 0°」前后都是 0，
                # 所以不会误导；用户摆正后再点一次即可覆盖。
                if self.eng.calibrated and self.eng.g_ref is None and self.eng.still:
                    self.eng.mark_zero()

                cfg = self.cfg
                ang = self.eng.angle(cfg["invert"])

                # ---- 零速保持：抗手抖（和死区是两件事）----
                # 死区只管「中位附近不输出碎步」，幅度压在死区内的抖动靠
                # 位置压缩是压不住的：压缩曲线本身在边界附近增益会 >1
                # （u³(3-2u) 在 u=0.75 处 1.69，u²(3-2u) 在 u=0.67 处 1.33）。
                # 实测手扶着方向盘时读数在 1.1~1.9° 之间游走，正好压在
                # 边界上，于是 dz=2.0 的输出峰峰 1.46° —— 比不开死区的
                # 0.85° 还大。用户的感觉就是「抗手抖没用了」，其实是被
                # 死区放大了。所以抗手抖单独用 steady（冻结半径）。
                #
                # 改成按「是不是真的在转」决定跟不跟，两级判据：
                #   1) 瞬时转速大（>20°/s）→ 立刻跟随。打方向绝不能有延迟，
                #      所以这一条必须看瞬时值，不能看平均值。
                #   2) 读数**持续**偏离输出（d 的低通超过冻结半径）→ 放开。
                #      手抖是零均值往复，d 的低通长不起来；真在慢慢转时
                #      d 会稳定地同向增长。这一条负责低速/慢转，不会卡死。
                # 两条都不满足就冻结输出 —— 是「一动不动」，不是「变小」，
                # 所以静止噪声被 100% 拒绝。
                # 手抖的瞬时转速也能到 5~6°/s，但 10°/s 的开门线足够把它
                # 挡外面；而打完方向松手时转速会立刻掉下来，输出当场冻结，
                # 不会像「平均转速」那样还要拖 1 秒多。
                dz = max(0.0, float(cfg["deadzone"]))
                sz = max(0.0, float(cfg.get("steady", DEFAULTS["steady"])))
                dt = 0.0 if self._prev_now is None else now - self._prev_now
                self._prev_now = now
                d = ang - self._smooth
                if dt > 0.0:
                    self._d_lp += (d - self._d_lp) * (
                        1.0 - math.exp(-dt / D_ESCAPE_TAU))
                if sz <= 1e-6:
                    gate = 1.0                      # 抗手抖关掉 = 完全跟随
                else:
                    gate = _gate_of(self.eng.rate, self._d_lp, sz)
                target = self._smooth + d * gate
                # 滤波只用来去毛刺，不做「慢速强滤」。
                # 旧版慢转时 τ 会拉到 60 ms：回到中位的最后几度被滤得又软
                # 又黏，快慢一交替就像分成好几段。现在 8~25 ms，几乎无感。
                rate_abs = abs(self.eng.rate)
                if rate_abs >= 60.0:
                    tau = 0.008
                else:
                    f = min(1.0, rate_abs / 60.0)
                    tau = 0.025 + (0.008 - 0.025) * f
                k = (1.0 - math.exp(-dt / tau)) if dt > 0.0 else 1.0
                # 跟随程度越高，滤波越弱，gate=1 时完全直通、不留滞后：
                # 一阶低通的稳态滞后是 v·τ，181°/s 下有 1.45°。这个滞后
                # 在停手瞬间会变成「回中差 1.45°」，而且因为差值小于冻结
                # 半径，之后再也补不回来。直通之后停手时 d≈0，冻结的就是
                # 准确位置。
                # 用 max 而不是「gate≥0.9 就硬切 1」：硬切会在 gate 0.89→
                # 0.91 那一步把平滑系数从 0.04 直接拽到 1，读数偏离大时会
                # 跳几十度（启动时 0 → −46° 的收敛段实测跳了 26°）。
                k = max(k, gate)
                self._smooth += (target - self._smooth) * k

                limit = max(1.0, cfg["limit"] / max(0.05, cfg["sensitivity"]))
                # 死区看读数 ang（不是 smooth，见 _output_of 的说明）
                out, self._smooth, in_dead = _output_of(
                    ang, self._smooth, dz, limit)
                if in_dead:
                    self._d_lp = 0.0
                if self._vjoy:
                    self._vjoy.set_steering(out)

                # ---- 触摸板 → 系统鼠标 ----
                use_mouse = bool(cfg.get("mouse", True))
                self._mouse_step(st, dt, cfg, use_mouse)

                if st.battery:
                    battery = st.battery
                span = now - last_hz
                if span >= 0.5:
                    self._set(hz=frames / span, battery=battery)
                    frames = 0
                    last_hz = now

                # 显示与日志用 ang（重力解出的真实角，精度 0.01°），
                # 只有送 vJoy 的 out 才走抗手抖冻结 + 中心死区 + 低通。
                # 分开之后：界面读数永远是准确的，手扶着时你会看到它
                # 在 1.3~1.5° 之间微动，但方向盘并不跟着抖 —— 这才是
                # 「抗手抖」该有的样子。
                self._log_line(now, st, ang, out)
                self._set(raw=self.eng.raw, angle=ang,
                          turns=self.eng.turns_f(cfg["invert"]),
                          out=out, calib=self.eng.calib_progress,
                          calibrated=self.eng.calibrated,
                          still=self.eng.still,
                          grav=self.eng.grav_lock,
                          grav_rate=self.eng.grav_rate,
                          ref=self.eng.ref_recent,
                          plane=self.eng.g_ref is None or self.eng._u is not None,
                          gyro=(st.gyro_x, st.gyro_y, st.gyro_z),
                          accel=(st.accel_x, st.accel_y, st.accel_z),
                          touch=st.touch_active, touch_down=st.touchpad_click,
                          touch_xy=(st.touch_x, st.touch_y),
                          mouse=use_mouse, mouse_ok=self._mouse.ok,
                          scale=self.eng.scale, origin=self.eng.origin)
        except Exception as e:
            self._set(status="出错：%s: %s" % (type(e).__name__, e),
                      status_color=ERR)
        finally:
            if ds:
                try:
                    ds.close()
                except Exception:
                    pass

    def _pick_vjoy(self):
        """优先用配置的 ID；不可用时扫描 1..16 找一个已启用且空闲的。"""
        want = int(self.cfg["vjoy_id"])
        ok, msg = vjoy_out.probe(want)
        if ok:
            return want, True, "就绪 · ID=%d" % want
        for i in range(1, 17):
            if i == want:
                continue
            o2, m2 = vjoy_out.probe(i)
            if o2:
                return i, True, "就绪 · ID=%d（自动切换）" % i
        return want, False, msg

    def _open_log(self) -> None:
        """自动记录原始数据，便于事后定位。5 MB 后滚动重写。"""
        try:
            p = os.path.join(_cfg_dir(), "live.csv")
            # 上一次的日志留一份，方便事后对比（否则每次启动都被覆盖）
            try:
                if os.path.exists(p) and os.path.getsize(p) > 2048:
                    os.replace(p, os.path.join(_cfg_dir(), "live_prev.csv"))
            except Exception:
                pass
            f = open(p, "w", encoding="utf-8", newline="")
            # rate/still/grav/scale 是诊断关键：出问题时能直接看出「积分在
            # 走但姿态没动」「零偏学到哪了」，不必再靠猜
            f.write("t,gx,gy,gz,ax,ay,az,angle,rate,still,grav,"
                    "scale,bias_proj,out\n")
            self._log = f
            self._log_n = 0
        except Exception:
            self._log = None

    def _log_line(self, now, st, ang, out) -> None:
        f = self._log
        if f is None:
            return
        try:
            e = self.eng
            bp = (e._bias[0] * e._axis[0] + e._bias[1] * e._axis[1]
                  + e._bias[2] * e._axis[2])
            # 末列 out 是送进 vJoy 的归一化值（已经过抗手抖冻结、中心死区
            # 与低通）。和 angle 分开记，才能事后区分「读数在抖」和
            # 「方向盘在抖」。
            f.write("%.4f,%d,%d,%d,%d,%d,%d,%.3f,%.3f,%d,%d,%.4f,%.1f,%.5f\n" % (
                now, st.gyro_x, st.gyro_y, st.gyro_z,
                st.accel_x, st.accel_y, st.accel_z, ang,
                e.rate, 1 if e.still else 0, 1 if e.grav_lock else 0,
                e.scale, bp, out))
            self._log_n += 1
            if self._log_n >= 80000:      # 约 80 秒后重写文件
                f.close()
                self._open_log()
        except Exception:
            self._log = None

    def _open_vjoy(self) -> bool:
        did, ok, msg = self._pick_vjoy()
        if ok:
            self.cfg["vjoy_id"] = did
            save_cfg(self.cfg)
        if not ok:
            self._set(status="vJoy 未就绪：%s" % msg, status_color=WARN,
                      vjoy_ok=False, vjoy_msg=msg)
            return False
        try:
            self._vjoy = vjoy_out.VJoyOutput(did)
            self._vjoy.center_all()
            self._set(vjoy_ok=True, vjoy_msg="就绪 · ID=%d" % did)
            return True
        except Exception as e:
            self._set(status="vJoy 打开失败：%s" % e, status_color=WARN,
                      vjoy_ok=False, vjoy_msg=str(e))
            return False

    def _mouse_step(self, st, dt: float, cfg: dict, use_mouse: bool) -> None:
        """触摸板 → 系统鼠标。

        关掉开关时必须松左键并清掉累计位移，否则再打开的那一下会把
        「关掉期间挪动的手指」当成一次大位移，指针直接飞到屏幕角上。
        """
        mo = self._mouse
        if not use_mouse or not mo.ok:
            if mo.down:
                mo.release()
            if not use_mouse:
                mo.reset()
            return
        mo.feed(st, dt, float(cfg.get("mouse_gain", 1.5)))

    def _drain(self) -> None:
        while True:
            try:
                c = self._q.get_nowait()
            except queue.Empty:
                return
            if c == "recal":
                self.eng.calibrated = False
                self.eng._calib_buf.clear()
            elif c == "rebase":
                self.eng.mark_zero()
                self._save_calib()
            elif c == "vjoy":
                if self._vjoy:
                    try:
                        self._vjoy.close()
                    except Exception:
                        pass
                    self._vjoy = None
                self._open_vjoy()

    def _save_calib(self) -> None:
        self.cfg["scale"] = self.eng.scale
        save_cfg(self.cfg)


# ---------------------------------------------------------------- 界面
class _Tick(tk.Frame):
    """自绘开关：方框 + 绿色对勾。

    为什么不用 ttk.Checkbutton：clam 主题的勾选框在深色背景上几乎看不见，
    选中是一小块更深的灰、未选中是一小块稍浅的灰，肉眼分不出来。

    为什么不用「有勾 / 没勾」的纯文字：那样关着的时候整行只剩一个字，
    看不出这里是个能点的开关。所以画一个**始终可见的方框**（关 = 空框，
    开 = 绿框 + 绿勾），一眼就知道是复选框；对勾和文字都能点。
    """

    SIZE = 18

    def __init__(self, parent, text: str, var: tk.BooleanVar,
                 command=None) -> None:
        tk.Frame.__init__(self, parent, bg=PANEL)
        self.var = var
        self._command = command
        self._hover = False
        self.cv = tk.Canvas(self, width=self.SIZE, height=self.SIZE,
                            bg=PANEL, bd=0, highlightthickness=0,
                            cursor="hand2")
        self.cv.pack(side="left")
        self.text = tk.Label(self, text=text, bg=PANEL, fg=FG, font=FONT,
                             cursor="hand2")
        self.text.pack(side="left", padx=(6, 0))
        for w in (self.cv, self.text):
            w.bind("<Button-1>", self._click)
            w.bind("<Enter>", self._enter)
            w.bind("<Leave>", self._leave)
        # 外部直接改 var（例如加载配置）时也能同步显示
        self.var.trace_add("write", lambda *_a: self.sync())
        self.sync()

    def _click(self, _evt=None) -> None:
        self.var.set(not bool(self.var.get()))
        if self._command:
            self._command()

    def _enter(self, _evt=None) -> None:
        self._hover = True
        self.sync()

    def _leave(self, _evt=None) -> None:
        # 从方框移到文字会被判成 Leave，指针仍在本控件内就不取消高亮
        x, y = self.winfo_pointerxy()
        inside = (self.winfo_rootx() <= x <= self.winfo_rootx() + self.winfo_width()
                  and self.winfo_rooty() <= y <= self.winfo_rooty() + self.winfo_height())
        self._hover = inside
        self.sync()

    def sync(self) -> None:
        on = bool(self.var.get())
        c = self.cv
        c.delete("all")
        if on:
            edge = OK
        elif self._hover:
            edge = "#a5abc2"
        else:
            edge = "#7c8299"
        c.create_rectangle(1, 1, self.SIZE - 1, self.SIZE - 1,
                           outline=edge, width=2 if on else 1,
                           fill="#31343f")
        if on:
            c.create_line(4, 9, 7, 13, 14, 5, fill=OK, width=2,
                          capstyle="round", joinstyle="round")
        self.text.configure(fg=FG if on else DIM)


class App(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("DSE 方向盘 · 陀螺仪映射")
        self.configure(bg=BG)
        self.geometry("880x820")
        self.minsize(820, 760)

        self.cfg = load_cfg()
        self.eng = Steering()
        self.eng.set_weights(self.cfg["wx"], self.cfg["wy"], self.cfg["wz"])
        # 量程比例：标定算的是**陀螺刻度误差**（硬件属性），跨会话有效，
        # 所以上次标定成功的结果要接着用。但只接受 0.92~1.08：旧版本曾
        # 把 0.882 这类学歪的值写进配置，那是「积分少走 12%、再让融合
        # 一路补」，读数速度忽快忽慢的根源，必须挡在门外。
        sc = float(self.cfg.get("scale") or 1.0)
        self.eng.scale = sc if 0.92 <= abs(sc) <= 1.08 else 1.0
        self.eng.scale0 = self.eng.scale
        # 标记只决定界面提示「还没标过」，不影响读数（绝对角由重力给）。
        self.eng.auto_span = abs(self.eng.scale - 1.0) < 5e-3
        # 注意：raw 每次启动都从 0 开始积分，所以 origin 也必须是 0。
        # 若沿用上次保存的 origin，一开机就会显示一个很大的角度
        # （实测出现 -428°）。origin 只在本次会话的「标定 0°」时确定。
        self.eng.origin = 0.0
        self.reader = Reader(self.eng)
        self.reader.cfg = self.cfg

        self._build_style()
        self._build_ui()
        self.after(150, self._tick)

    # -- 样式 ---------------------------------------------------------
    def _build_style(self) -> None:
        s = ttk.Style(self)
        try:
            s.theme_use("clam")
        except tk.TclError:
            pass
        s.configure("TFrame", background=BG)
        s.configure("Card.TFrame", background=PANEL)
        s.configure("TLabel", background=BG, foreground=FG, font=FONT)
        s.configure("Card.TLabel", background=PANEL, foreground=FG, font=FONT)
        s.configure("Dim.TLabel", background=PANEL, foreground=DIM, font=FONT)
        s.configure("Key.TLabel", background=PANEL, foreground=DIM,
                    font=("Microsoft YaHei UI", 8))
        s.configure("Head.TLabel", background=PANEL, foreground=ACCENT,
                    font=("Microsoft YaHei UI", 10, "bold"))
        s.configure("Val.TLabel", background=PANEL, foreground=FG,
                    font=FONT_MONO)
        s.configure("TButton", font=FONT)
        s.configure("Go.TButton", font=FONT_B)
        s.configure("TCheckbutton", background=PANEL, foreground=FG, font=FONT)
        s.configure("TSpinbox", font=FONT_MONO)
        s.configure("TScale", background=PANEL)
        # clam 的默认把手又细又暗，深色底上几乎看不到；
        # 加长把手并给槽/边一点对比度。
        s.configure("Horizontal.TScale", background=PANEL,
                    troughcolor="#33363f", bordercolor="#4a4e5c",
                    lightcolor="#4a4e5c", darkcolor="#4a4e5c",
                    sliderlength=22, gripcount=0)
        s.configure("TCombobox", font=FONT_MONO)

    # -- 布局 ---------------------------------------------------------
    def _build_ui(self) -> None:
        self.status = tk.StringVar(value="就绪")
        tk.Label(self, textvariable=self.status, bg="#12131a", fg=DIM,
                 font=FONT, anchor="w", padx=12, pady=5).pack(
            fill="x", side="bottom")

        root = ttk.Frame(self, padding=(12, 10, 12, 8))
        root.pack(fill="both", expand=True)
        root.columnconfigure(0, weight=1)

        top = ttk.Frame(root)
        top.grid(row=0, column=0, sticky="ew")
        top.columnconfigure(0, weight=1)
        top.columnconfigure(1, weight=1)

        self._build_status(top)
        self._build_live(top)
        self._build_calib(root)
        self._build_params(root)

    def _card(self, parent, title, row, col=0, **grid):
        f = ttk.Frame(parent, style="Card.TFrame", padding=10)
        f.grid(row=row, column=col, sticky="ew", **grid)
        ttk.Label(f, text=title, style="Head.TLabel").pack(anchor="w",
                                                           pady=(0, 8))
        return f

    def _kv(self, parent, key, width=8):
        r = ttk.Frame(parent, style="Card.TFrame")
        r.pack(fill="x", pady=1)
        ttk.Label(r, text=key, style="Key.TLabel", width=width,
                  anchor="w").pack(side="left")
        v = ttk.Label(r, text="—", style="Val.TLabel", anchor="w")
        v.pack(side="left", fill="x", expand=True)
        return v

    def _build_status(self, parent) -> None:
        f = self._card(parent, "连接", 0, 0, padx=(0, 5))
        self.v_name = self._kv(f, "设备")
        self.v_via = self._kv(f, "连接")
        self.v_hz = self._kv(f, "报告率")
        self.v_bat = self._kv(f, "电池")
        self.v_vj = self._kv(f, "vJoy")
        # 鼠标：能看到触点坐标才能判断「触摸板到底读没读到」
        self.v_mouse = self._kv(f, "鼠标")

    def _build_live(self, parent) -> None:
        f = self._card(parent, "实时", 0, 1, padx=(5, 0))

        self.gauge = tk.Canvas(f, height=54, bg=PANEL,
                               highlightthickness=0)
        self.gauge.pack(fill="x", pady=(0, 8))
        self.gauge.bind("<Configure>", lambda e: self._draw_gauge(0, 0))

        big = ttk.Frame(f, style="Card.TFrame")
        big.pack(fill="x")
        ttk.Label(big, text="角度", style="Dim.TLabel").pack(side="left")
        self.l_ang = tk.Label(big, text="+0.0°", bg=PANEL, fg=ACCENT,
                              font=FONT_BIG)
        self.l_ang.pack(side="left", padx=(8, 16))
        ttk.Label(big, text="输出", style="Dim.TLabel").pack(side="left")
        self.l_out = tk.Label(big, text="+0.000", bg=PANEL, fg=OK,
                              font=FONT_MID)
        self.l_out.pack(side="left", padx=(8, 0))

        row = ttk.Frame(f, style="Card.TFrame")
        row.pack(fill="x", pady=(8, 0))
        self.l_turn = ttk.Label(row, text="圈数 +0.00", style="Val.TLabel")
        self.l_turn.pack(side="left", padx=(0, 14))
        self.l_state = ttk.Label(row, text="校准中", style="Val.TLabel")
        self.l_state.pack(side="left")
        # 静止锁：真静止时角度被冻结，用来解释「为什么读数不动了」
        self.l_still = ttk.Label(row, text="", style="Val.TLabel")
        self.l_still.pack(side="left", padx=(12, 0))

        # 陀螺仪原始读数：转动时这里必须变化，否则说明根本没读到 IMU
        g2 = ttk.Frame(f, style="Card.TFrame")
        g2.pack(fill="x", pady=(6, 0))
        ttk.Label(g2, text="陀螺仪", style="Key.TLabel",
                  width=8).pack(side="left")
        self.l_gyro = ttk.Label(g2, text="X      0   Y      0   Z      0",
                                style="Val.TLabel")
        self.l_gyro.pack(side="left")

    def _build_calib(self, parent) -> None:
        f = self._card(parent, "标定（先转到位，再点对应按钮）", 1,
                       pady=(8, 0))

        row = ttk.Frame(f, style="Card.TFrame")
        row.pack(fill="x")
        for text, key in (("标定 0°", "p0"), ("标定 -90°", "m90"),
                          ("标定 +90°", "p90")):
            ttk.Button(row, text=text, width=12,
                       command=lambda k=key: self._mark(k)).pack(
                side="left", padx=(0, 8))

        self.l_cal = ttk.Label(row, text="原点 —   量程 —", style="Val.TLabel")
        self.l_cal.pack(side="left", padx=(8, 0))

    def _build_params(self, parent) -> None:
        f = self._card(parent, "参数（数值改完点确认；开关、滑杆即时生效）", 2,
                       pady=(8, 0))

        grid = ttk.Frame(f, style="Card.TFrame")
        grid.pack(fill="x")
        # 两列等宽：否则列宽只按内容撑开，灵敏度滑杆会被挤成一小截
        grid.columnconfigure(0, weight=1)
        grid.columnconfigure(1, weight=1)

        self.var = {}
        specs = [
            ("上限角度(°)", "limit", 90.0, 1440.0, 15.0, "%.0f",
             "单边最大角度，450 = 900° 锁到锁"),
            ("灵敏度", "sensitivity", 0.2, 5.0, 0.1, "%.2f",
             "大于 1 更灵敏"),
            ("死区(°)", "deadzone", 0.0, 20.0, 0.5, "%.1f",
             "中心死区，±N° 内输出 0"),
            ("抗手抖(°)", "steady", 0.0, 20.0, 0.5, "%.1f",
             "冻结半径，越大越稳"),
            ("X 轴权重", "wx", 0.0, 2.0, 0.05, "%.2f", "辅助"),
            ("Y 轴权重", "wy", 0.0, 2.0, 0.05, "%.2f", "主轴"),
            ("Z 轴权重", "wz", 0.0, 2.0, 0.05, "%.2f", "辅助"),
            ("vJoy ID", "vjoy_id", 1, 16, 1, "%d", "虚拟设备号"),
        ]

        for i, (label, key, lo, hi, inc, fmt, hint) in enumerate(specs):
            r, c = divmod(i, 2)
            box = ttk.Frame(grid, style="Card.TFrame")
            box.grid(row=r, column=c, sticky="w", padx=(0, 24), pady=4)

            head = ttk.Frame(box, style="Card.TFrame")
            head.pack(anchor="w")
            ttk.Label(head, text=label, style="Key.TLabel",
                      width=11).pack(side="left")

            line = ttk.Frame(box, style="Card.TFrame")
            line.pack(anchor="w")
            v = tk.DoubleVar(value=self.cfg[key])
            self.var[key] = v
            ttk.Spinbox(line, from_=lo, to=hi, increment=inc, width=8,
                        textvariable=v, font=FONT_MONO).pack(side="left")
            ttk.Button(line, text="确认", width=5,
                       command=lambda k=key, ff=fmt: self._apply_one(k, ff)
                       ).pack(side="left", padx=(4, 0))
            if hint:
                ttk.Label(box, text=hint, style="Dim.TLabel",
                          font=FONT_SM).pack(anchor="w")

        # 反向单独一行（布尔参数 + 确认）
        r, c = divmod(len(specs), 2)
        box = ttk.Frame(grid, style="Card.TFrame")
        box.grid(row=r, column=c, sticky="w", padx=(0, 24), pady=4)
        ttk.Label(box, text="方向", style="Key.TLabel",
                  width=11).pack(anchor="w")
        line = ttk.Frame(box, style="Card.TFrame")
        line.pack(anchor="w")
        self.var["invert"] = tk.BooleanVar(value=self.cfg["invert"])
        # 点击即生效：一个布尔开关没必要「勾一下再点确认」
        self.chk_invert = _Tick(line, "反向", self.var["invert"],
                                command=self._apply_invert)
        self.chk_invert.pack(side="left")

        # 触摸板 → 鼠标：开关，点一下立即生效，不需要确认
        r, c = divmod(len(specs) + 1, 2)
        box = ttk.Frame(grid, style="Card.TFrame")
        box.grid(row=r, column=c, sticky="w", padx=(0, 24), pady=4)
        ttk.Label(box, text="触摸板", style="Key.TLabel",
                  width=11).pack(anchor="w")
        line = ttk.Frame(box, style="Card.TFrame")
        line.pack(anchor="w")
        self.var["mouse"] = tk.BooleanVar(
            value=bool(self.cfg.get("mouse", True)))
        self.chk_mouse = _Tick(line, "触摸板 → 鼠标", self.var["mouse"],
                               command=self._toggle_mouse)
        self.chk_mouse.pack(side="left")
        ttk.Label(box, text="滑动移指针，按下触摸板 = 鼠标左键",
                  style="Dim.TLabel", font=FONT_SM).pack(anchor="w")

        # 鼠标灵敏度：滑杆，拖着就生效（不用点确认），因为调手感时
        # 必须是「一边滑一边试」，点确认会打断手感判断。
        # 放在同一行的右侧空格里，不额外占高度（窗口 820 已经到底了）。
        gain = ttk.Frame(grid, style="Card.TFrame")
        gain.grid(row=r, column=1 - c, sticky="ew", padx=(0, 24), pady=4)
        head = ttk.Frame(gain, style="Card.TFrame")
        head.pack(fill="x")
        ttk.Label(head, text="鼠标灵敏度", style="Key.TLabel").pack(side="left")
        self.l_gain = ttk.Label(head, text="%.2f×" % self.cfg["mouse_gain"],
                                style="Val.TLabel")
        self.l_gain.pack(side="right", padx=(0, 4))

        row2 = ttk.Frame(gain, style="Card.TFrame")
        row2.pack(fill="x")
        ttk.Scale(row2, from_=MOUSE_GAIN_MIN, to=MOUSE_GAIN_MAX,
                  variable=self.var.setdefault(
                      "mouse_gain", tk.DoubleVar(value=self.cfg["mouse_gain"]))
                  ).pack(side="left", fill="x", expand=True)
        ttk.Button(row2, text="1.0", width=4,
                   command=lambda: self._set_gain(1.0)
                   ).pack(side="left", padx=(6, 0))
        ttk.Button(row2, text="2.0", width=4,
                   command=lambda: self._set_gain(2.0)
                   ).pack(side="left", padx=(4, 0))
        self.l_gain_hint = ttk.Label(
            gain, text=self._gain_hint(self.cfg["mouse_gain"]),
            style="Dim.TLabel", font=FONT_SM)
        self.l_gain_hint.pack(anchor="w")
        # 拖动滑杆会不断写文件，攒 0.4 s 再落盘；cfg 是共享的，
        # 采集线程下一帧就已经按新倍率走了。
        self._gain_job = None
        self.var["mouse_gain"].trace_add("write", self._gain_moved)

    def _gain_hint(self, g: float) -> str:
        return "滑过整块触摸板 ≈ 指针走 %.1f 屏；越大越灵敏" % g

    def _gain_moved(self, *_a) -> None:
        try:
            g = float(self.var["mouse_gain"].get())
        except Exception:
            return
        g = max(MOUSE_GAIN_MIN, min(MOUSE_GAIN_MAX, round(g, 2)))
        self.cfg["mouse_gain"] = g
        self.l_gain.configure(text="%.2f×" % g)
        self.l_gain_hint.configure(text=self._gain_hint(g))
        if self._gain_job:
            try:
                self.after_cancel(self._gain_job)
            except Exception:
                pass
        self._gain_job = self.after(400, self._save_gain)

    def _set_gain(self, g: float) -> None:
        self.var["mouse_gain"].set(g)

    def _save_gain(self) -> None:
        self._gain_job = None
        save_cfg(self.cfg)

    # -- 动作 ---------------------------------------------------------
    def _start(self) -> None:
        self.reader.start()

    def _mark(self, key: str) -> None:
        eng = self.eng
        if key == "p0":
            eng.mark_zero()
        elif key == "p90":
            eng.mark_plus90()
        else:
            eng.mark_minus90()

        self.cfg["scale"] = eng.scale
        save_cfg(self.cfg)
        if eng.valid_spans >= 1:
            self.eng.auto_span = False     # 用户标了，就听标定的

        parts = []
        if eng.raw_zero is not None:
            parts.append("原点已取")
        if eng.raw_plus is not None:
            parts.append("+90° 已取")
        if eng.raw_minus is not None:
            parts.append("-90° 已取")
        if eng.valid_spans >= 1:
            parts.append("量程 ×%.4f" % eng.scale)

        done = eng.valid_spans >= 1
        self.l_cal.configure(
            text="   ".join(parts) if parts else "尚未标定",
            foreground=OK if done else WARN)

        if eng.raw_zero is None:
            self._status("请先把方向盘摆正，再点「标定 0°」", WARN)
        elif eng.valid_spans == 0:
            if eng.span_overshoot:
                self._status("标定点距 0° 超过一圈，量程未更新；"
                             "请确认只转了 90° 再重新标定", ERR)
            elif eng.span_unreliable:
                self._status("测不出这次转了多少度（多半是转轴与重力几乎"
                             "平行）。请换个摆放角度重新标定", ERR)
            elif eng.span_short:
                self._status("位移不到 40°，不算数。请先标 0°，"
                             "真的把方向盘转 90° 再点「标 +90°」", ERR)
            elif eng.marks_done == 1:
                self._status("再转到 +90° 或 -90° 点对应按钮", WARN)
            else:
                self._status("与 0° 的位移太小，请确认真的转到了 ±90°", ERR)
        else:
            msg = "标定完成：实测转了 %.1f°，量程 ×%.4f" % (eng.theta_plus, eng.scale)
            if abs(eng.theta_plus - 90.0) > 8.0:
                msg += "（不是标准 90°，已按实际角度折算）"
            if eng.span_overshoot:
                self._status(msg + "；但位移超过一圈，确认真的只转了 90°？", WARN)
            else:
                self._status(msg, OK)

    def _apply_one(self, key: str, fmt) -> None:
        try:
            raw = self.var[key].get()
        except Exception:
            return
        if key == "vjoy_id":
            self.cfg["vjoy_id"] = int(raw)
            self.reader.command("vjoy")
        elif key in ("wx", "wy", "wz"):
            wx = float(self.var["wx"].get())
            wy = float(self.var["wy"].get())
            wz = float(self.var["wz"].get())
            if not self.eng.set_weights(wx, wy, wz):
                self._status("权重不能全为 0", ERR)
                return
            self.cfg.update(wx=wx, wy=wy, wz=wz)
            # 换转轴会改变每度累计率（cosβ），已标定的量程补偿的是旧轴
            if self.eng.valid_spans >= 1:
                save_cfg(self.cfg)
                self._status("已应用权重；转轴已变，请重新标定 0°/±90°", WARN)
                return
        else:
            self.cfg[key] = float(raw)
        save_cfg(self.cfg)
        self._status("已应用：%s = %s" % (key, fmt % raw if fmt else raw), OK)

    def _apply_invert(self) -> None:
        """方向反向：勾上/取消当场生效，不需要再点确认。"""
        self.cfg["invert"] = bool(self.var["invert"].get())
        save_cfg(self.cfg)
        self._status("方向：" + ("已反向" if self.cfg["invert"] else "正常"),
                     OK if self.cfg["invert"] else DIM)

    def _status(self, text: str, color: str = FG) -> None:
        self.status.set(text)

    def _toggle_mouse(self) -> None:
        on = bool(self.var["mouse"].get())
        self.cfg["mouse"] = on
        save_cfg(self.cfg)
        try:
            self.chk_mouse.sync()
        except Exception:
            pass
        if not on:
            # 关掉时立刻松左键，不等采集线程下一帧：万一这一下正按着，
            # 用户去点桌面就会变成拖拽。
            self.reader.mouse_release()
        self._status("触摸板 → 鼠标：" +
                     ("开（滑动移指针，按下 = 左键）" if on else "关"),
                     OK if on else DIM)

    # -- 刷新 ---------------------------------------------------------
    def _tick(self) -> None:
        try:
            self._render()
        except Exception as e:
            self.status.set("界面刷新出错：%s: %s" % (type(e).__name__, e))
        self.after(40, self._tick)

    def _render(self) -> None:
        s = self.reader.get()
        dev = s.get("device")
        if dev is not None:
            self.v_name.configure(text=dev.product)
            self.v_via.configure(
                text="USB 有线" if dev.connected_via == "usb" else "蓝牙")
        self.v_hz.configure(text="%.0f Hz" % s["hz"])
        b = s["battery"]
        self.v_bat.configure(text=("%d%%" % b) if b else "—",
                             foreground=OK if b > 30 else WARN)
        self.v_vj.configure(
            text=str(s.get("vjoy_msg") or "—")[:40],
            foreground=OK if s.get("vjoy_ok") else WARN)
        # 鼠标：这里要能看到坐标，否则「触摸板没反应」时分不清是没读到触点
        # 还是映射没生效。开关看 cfg（与采集线程共用，点了立刻一致），
        # 不用等下一帧 snap。
        if not self.cfg.get("mouse", True):
            self.v_mouse.configure(text="已关闭", foreground=DIM)
        elif not s.get("mouse_ok", True):
            self.v_mouse.configure(text="不可用（SendInput 失败）",
                                   foreground=ERR)
        elif s.get("touch_down"):
            self.v_mouse.configure(text="按下 · 左键", foreground=ACCENT)
        elif s.get("touch"):
            tx, ty = s.get("touch_xy", (0, 0))
            self.v_mouse.configure(text="滑动 X %d  Y %d" % (tx, ty),
                                   foreground=OK)
        else:
            self.v_mouse.configure(text="待机（手指离开触摸板）", foreground=FG)
        # vJoy 未就绪时把完整原因显示到状态栏（行内会被截断）；
        # 恢复正常后要把残留的提示清掉，否则会一直停在「未就绪」。
        if not s.get("vjoy_ok"):
            self.status.set("vJoy 未就绪：" + str(s.get("vjoy_msg") or ""))
        elif self.status.get().startswith("vJoy 未就绪"):
            self.status.set("就绪")

        self.l_ang.configure(text="%+.1f°" % s["angle"])
        self.l_out.configure(text="%+.3f" % s["out"])
        self.l_turn.configure(text="圈数 %+.2f" % s["turns"])
        gx, gy, gz = s.get("gyro", (0.0, 0.0, 0.0))
        self.l_gyro.configure(
            text="X %+6.0f   Y %+6.0f   Z %+6.0f" % (gx, gy, gz))
        if s["calibrated"]:
            self.l_state.configure(text="陀螺零偏 完成", foreground=OK)
        else:
            self.l_state.configure(
                text="陀螺零偏 %.0f%%（请拿稳手柄别动）" % (s["calib"] * 100),
                foreground=WARN)
        if s.get("still"):
            self.l_still.configure(text="静止 · 读数已由重力锁定", foreground=OK)
        elif s.get("grav"):
            self.l_still.configure(
                text="重力融合中 · 改正 %.2f°/s" % s.get("grav_rate", 0.0),
                foreground=OK)
        elif s.get("ref"):
            self.l_still.configure(text="正在被重力拉回", foreground=ACCENT)
        elif not s.get("plane", True):
            # 转轴与重力几乎平行（手柄平放在桌上那种姿态）时，绕轴转动
            # 不改变重力方向，绝对角在数学上就测不出来，只能退回纯积分。
            self.l_still.configure(
                text="手柄朝向不对：转轴几乎与重力平行，测不出角度（请像握方向盘那样立起来）",
                foreground=ERR)
        else:
            self.l_still.configure(text="", foreground=DIM)

        # 量程提示：角度本身由重力给出，量程只影响「快转那零点几秒」的
        # 积分精度。所以没标过也不再是错误 —— 只是快甩时略钝一点。
        sc = abs(float(s.get("scale") or 1.0))
        if self.eng.auto_span and sc < 1.02:
            self.l_cal.configure(
                text="量程自动学习中 · 手标 ±90° 可让快甩更准",
                foreground=DIM)
        elif self.eng.auto_span:
            self.l_cal.configure(
                text="自动量程 ×%.3f（持续自学习）" % sc, foreground=ACCENT)

        self._draw_gauge(s["out"], s["angle"])

    def _draw_gauge(self, norm: float, angle: float) -> None:
        c = self.gauge
        c.delete("all")
        w = c.winfo_width()
        if w < 60:
            return
        h = int(c["height"])
        pad = 14
        x0, x1 = pad, w - pad
        cy = h // 2 + 2

        c.create_rectangle(x0, cy - 8, x1, cy + 8, fill="#15161c",
                           outline=EDGE)
        c.create_line((x0 + x1) / 2, cy - 15, (x0 + x1) / 2, cy + 15,
                      fill=DIM)
        for f in (0.25, 0.75):
            x = x0 + (x1 - x0) * f
            c.create_line(x, cy - 6, x, cy + 6, fill=EDGE)

        frac = (max(-1.0, min(1.0, norm)) + 1.0) / 2.0
        cx = x0 + (x1 - x0) * frac
        c.create_rectangle(cx - 5, cy - 13, cx + 5, cy + 13,
                           fill=ACCENT, outline="")
        c.create_text(cx, cy - 24, text="%+.0f°" % angle, fill=ACCENT,
                      font=("Consolas", 9, "bold"))
        lim = int(self.cfg["limit"])
        c.create_text(x0, h - 5, text="-%d°" % lim, fill=DIM,
                      font=FONT_SM, anchor="w")
        c.create_text(x1, h - 5, text="+%d°" % lim, fill=DIM,
                      font=FONT_SM, anchor="e")


def main() -> None:
    app = App()
    app.after(300, app._start)      # 启动即自动连接，无需点按钮
    try:
        app.mainloop()
    finally:
        try:
            app.reader.stop()
        except Exception:
            pass


if __name__ == "__main__":
    main()
