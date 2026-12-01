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
STILL_LSB = 250

# ---- 静止处理：窗口净转角判据 ----
# 陀螺零偏会随温度漂移，手扶着方向盘时还有持续的手抖。只要还在积分，
# 这些残差就会被一帧不漏地累加，表现为「不动的时候读数一直在变」。
#
# 旧版用「瞬时角速度 < 阈值就冻结」，实测不行：手扶时单轴抖动能到
# 十几 °/s，瞬时门槛频繁被打断，永远冻结不上 —— 松开手后仍会再漂
# 1~3°才停住。真正的判据应该是「这一段到底有没有转出去」：
#   · 窗口内净转角（Σω·dt）很小 ⇒ 是在抖，不是在转 ⇒ 撤销这段积分
#   · 同时把窗口内的平均残差吸收进零偏，下一次残差自然归零
# 撤销量按时间常数 REWIND_TAU 平滑扣除，避免读数突然跳一下。
LOCK_WIN_S = 0.60          # 观察窗口（秒）
NET_LOCK_DEG = 4.0         # 窗口净转角小于它 ⇒ 视为没动（≈5°/s 以下）
NET_TINY_DEG = 1.2         # 净转角小到这个程度，无论方向都算静止
NET_PATH_RATIO = 0.45      # 净转角 / 总路程 低于它 ⇒ 来回抖，不是单向转
LOCK_PEAK_RATE = 40.0      # 窗口内峰值角速度上限（°/s），超过说明真在打
LOCK_EVAL_S = 0.10         # 评估间隔（秒）
REWIND_TAU = 0.03          # 撤销积分的平滑时间常数（秒）

# ---- 零偏的安全阀 ----
# 零偏只在「重力窗口」里学（见 GRAV_* 一节），任何地方都不许大跳：
# 零偏就是陀螺静止时的读数，实测在 ±20 LSB 量级。
BIAS_LIMIT = 120.0         # 单轴零偏物理上限（LSB，≈7.3°/s），超出即截断

# ---- 重力锚定：用绝对参考压住「姿态没变却在积分」的慢性漂移 ----
# 「窗口净转角」判据有个天生的盲区：3°/s 的零偏残差在 0.6 s 窗口里
# 就是 1.8°，和「3°/s 的真慢转」在数值上完全一样，判据没有能力区分，
# 于是漂移永远不冻结 —— 反过来也让零偏永远学不到，死锁。
# 唯一能区分两者的是重力：真转会改变重力方向，漂移不会。
# 转轴与重力实测夹角 41°，sin41°≈0.66，所以真 3°/s 转动会让重力方向
# 每秒变 2°/s 左右；而漂移时重力方向纹丝不动（<0.1°/s）。判据裕量 20 倍。
GRAV_LP_TAU = 0.18         # 重力方向低通时间常数（秒）
GRAV_WIN_S = 0.40          # 重力观测窗口长度（秒）
GRAV_EVAL_S = 0.08         # 观测窗口的评估间隔（秒）
GRAV_LEARN_S = 0.30        # 零偏学习的取样间隔（秒）
GRAV_DRIFT_TOL = 1.0       # 重力变化率低于它（°/s）⇒ 姿态没动，是漂移
GRAV_DEADBAND = 0.15       # 漂移率低于它就不管（°/s）
GRAV_PULL_TAU = 0.12       # 把积分拉回窗口起点的平滑时间常数（秒）
GRAV_LEARN_RATE = 1.00     # 漂移学进零偏的步长（按 0.3 s 的学习间隔，一步到位）
GRAV_QUIET_RATE = 15.0     # 窗口内峰值角速度低于它才「学零偏」（°/s）
GRAV_LEARN_MAX = 25.0      # 用来学零偏的漂移率上限（°/s）
GRAV_LEARN_STEP = 8.0      # 单次零偏增量上限（LSB）
GRAV_PULL_MAX = 12.0       # 漂移率超过它就不拉回（可能是真转被误判）

# ---- 重力参考校正 ----
# 纯陀螺积分有两个天生的累积误差：零偏漂移和「转动轴不可能每次都一样」
# 带来的滞回。实测同一次会话里，转 2.85 圈后回到同一姿态，读数能差 3~6°，
# 多转几圈就变成用户说的「误差很大」。
# 解法是拿重力当绝对参考：标定 0° 时记下重力方向 g_ref，之后每当手柄又
# 回到这个姿态（重力吻合），真实角度必然是 360 的整数倍 —— 这时的残差
# 就是累积误差，直接抹掉。方向盘使用中会频繁回正，收敛很快。
REF_TOL_DEG = 3.5          # 重力与 g_ref 的夹角容差（度）
REF_RATE_LSB = 25.0        # 判定「已停稳」的残差门槛（≈1.5°/s）
REF_PARK_S = 0.60          # 需要在参考姿态停稳多久（秒）
REF_STEP_S = 0.15          # 每隔多久修正一步（秒）
REF_GAIN = 0.50            # 每步抹掉残差的比例
REF_MAX_ERR = 60.0         # 残差超过它就认为不是同一个整圈，不动
REF_SCALE_LIMIT = 0.30     # 量程微调累计上限（±30%）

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


def wrap180(x: float) -> float:
    """把角度折到 (-180, 180]。"""
    x = (x + 180.0) % 360.0 - 180.0
    return 180.0 if x == -180.0 else x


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


# ---------------------------------------------------------------- 配置
def _cfg_dir() -> str:
    base = os.environ.get("LOCALAPPDATA") or os.path.expanduser("~")
    d = os.path.join(base, "DSE-Wheel-Simple")
    os.makedirs(d, exist_ok=True)
    return d


def _cfg_file() -> str:
    return os.path.join(_cfg_dir(), "config.json")


DEFAULTS = {
    "limit": 450.0,       # 上限角度（单边）
    "sensitivity": 1.0,
    "deadzone": 1.5,
    "wx": 0.2,            # 转轴权重（X 辅助）
    "wy": 1.0,            # 转轴权重（Y 主）
    "wz": 0.2,            # 转轴权重（Z 辅助）
    "invert": False,
    "vjoy_id": 1,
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
# 标定点最少需要转过的积分角（度）。低于它说明「没真的转到 ±90°」
# 或转轴权重与真实轴差太远（>75°），量程比例不可信。
MIN_SPAN_RAW = 20.0
# 标定 ±90° 时积分角的合理上限。超过它多半是手滑多转了整圈：
# 量程比例会照算，但齿轮比就错了（转一整圈不再对应 360° 显示）。
# 程序不拒绝标定，但会在状态栏提醒。
MAX_SPAN_RAW = 270.0
# 坏帧保护：真实方向盘打不到 2000°/s，超大的角速度采样多半是 USB
# 传输毛刺。丢掉这一帧，防止一帧坏数据让角度瞬间跳一圈。
RATE_MAX = 2000.0
# 量程比例的合理范围。理论上比例 = 1/cosβ ∈ [1, ~5]（β 为权重轴与真实
# 轴夹角）；标 ±90° 时若多转了整圈，|Δraw| 最大 270 → 比例最小 90/270
# ≈ 0.33。取 [0.3, 10] —— 尤其要拦下旧版本（陀螺标度错误时代）写进
# 配置的 ~64 / −68 这种脏值，否则角度会被放大几十倍。
SCALE_MIN, SCALE_MAX = 0.3, 10.0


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

        self.raw = 0.0            # 陀螺积分（度，从启动累计）
        self.rate = 0.0

        self._axis = _norm((self.wx, self.wy, self.wz)) or (0.0, 1.0, 0.0)

        self._bias = [0.0, 0.0, 0.0]
        self._calib_buf = []
        self.calibrated = False
        self._prev_t = None

        self._win = []                 # 观察窗口：[(t, rate, dt, w), ...]
        self._last_eval = 0.0          # 上次窗口评估的时间
        self._rewind = 0.0             # 待平滑撤销的积分角（度）
        self.still = False             # 当前是否判定为静止（UI 显示）

        # 自动量程：没做过 ±90° 标定时，用两个静止平台之间的重力夹角
        # 反推「积分角 → 真实角」的比例。真实转轴与配置权重轴常差几十度，
        # 只靠积分会把 90° 算成 40~60°，转几圈就偏出几十度。
        self.auto_span = False         # 由 App 在「未标定」时打开
        self._park_g = None            # 当前静止平台的平均重力方向
        self._park_n = 0
        self._prev_park = None         # 上一个静止平台 (g, raw)
        self._ratio = None             # 学到的比例估计

        # 重力参考校正
        self.g_ref = None              # 标定 0° 时的重力方向
        self._g_hist = []              # 最近重力样本（取平均抗抖动）
        self._g_slow = None            # 重力方向的慢速平均（判「姿态变没变」）
        self._g_anchor = None          # 锚点 (重力, t, raw, raw_acc)
        self._raw_acc = 0.0            # 纯积分累计：不含抖动撤销、不含漂移拉回
        self._last_grav_eval = -1.0    # 上次评估锚点的时间
        self._learn_t = 0.0            # 零偏学习基准时间
        self._learn_acc = 0.0          # 零偏学习基准（纯积分累计）
        self.grav_lock = False         # 当前是否被重力锚定（UI 显示）
        self.grav_rate = 0.0           # 最近测到的积分漂移率（°/s，诊断用）
        self._ref_dwell = 0.0          # 在参考姿态停稳的时长
        self._ref_step = 0.0           # 距上次修正的时长
        self.ref_err = 0.0             # 最近一次算出的残差（诊断用）
        self.ref_fixes = 0             # 累计修正次数
        self._ref_flash = 0.0          # 刚校正过的高亮计时（秒）
        self.scale0 = 1.0              # 标定得到的量程（限幅基准）

        # 标定点（raw 读数）
        self.raw_zero = None
        self.raw_plus = None
        self.raw_minus = None
        self.spans_ok = 0             # 已接受并生效的量程点数
        self.span_overshoot = False   # 标定 ±90° 时疑似多转了整圈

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
        if len(self._calib_buf) >= 120:
            n = len(self._calib_buf)
            self._bias = [sum(v[i] for v in self._calib_buf) / n
                          for i in range(3)]
            self._calib_buf.clear()
            self.calibrated = True
            return True
        return False

    @property
    def calib_progress(self) -> float:
        return 1.0 if self.calibrated else len(self._calib_buf) / 120.0

    def _g_avg(self, n=120):
        """最近 n 帧的平均重力方向（取点时手柄通常是停住的）。"""
        h = self._g_hist[-n:]
        if not h:
            return None
        return _norm([sum(v[i] for v in h) / len(h) for i in range(3)])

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
        """把当前姿态记为 0°：只记 raw，不清 raw。

        同时记下此刻的重力方向 —— 之后每当手柄回到这个姿态，真实角度
        必然是 360 的整数倍，用它当绝对参考来抹掉累积误差。
        """
        self.raw_zero = self.raw
        self.angle_now = 0.0
        self.turns = 0
        h = self._g_hist
        if h:
            m = [sum(v[i] for v in h) / len(h) for i in range(3)]
            self.g_ref = _norm(m)
        self._ref_dwell = 0.0
        self._ref_step = 0.0
        self.ref_fixes = 0
        # 标定这一刻视为「静止」：清空观察窗口，别把标定前的移动算成抖动
        self._win.clear()
        self._rewind = 0.0
        self._last_eval = 0.0
        # 重力锚点从这一刻重新建立：标定前那段历史不该拿来判「姿态变没变」
        self._g_anchor = None
        self._g_slow = None
        self._raw_acc = self.raw
        self._last_grav_eval = -1.0
        self._learn_t = 0.0
        self._learn_acc = self.raw
        self.grav_lock = False
        self.still = False
        self.grav_rate = 0.0
        # 自动量程的平台记录也从头开始（标定前的位置没有参考价值）
        self._park_g = None
        self._park_n = 0
        self._prev_park = None
        self._ratio = None
        # 从这一刻开始累计运动，供 ±90° 标定时反推实际转角
        self._pca = [[0.0] * 3 for _ in range(3)]
        self._wsum = [0.0, 0.0, 0.0]

    def mark_plus90(self):
        self.raw_plus = self.raw
        self.g_plus = self._g_avg()
        self._solve()

    def mark_minus90(self):
        self.raw_minus = self.raw
        self.g_minus = self._g_avg()
        self._solve()

    def _solve(self):
        """量程比例 = 名义角 / Δraw，保留符号。

        用名义 90°（而不是旧版的重力角）：绕固定轴的积分与物理转角
        严格线性，比例把转轴偏差的 cosβ 一次性除掉，标定点处显示值
        必然精确等于 90°（或 −90°）。
        标 ±90° 时若手滑多转了整圈（|Δraw| > MAX_SPAN_RAW），算出的
        比例超出合理范围 —— 拒绝该点（不更新量程）并置 span_overshoot
        提醒用户，避免静默产生错误齿轮比。
        """
        self.spans_ok = 0
        self.span_overshoot = False
        if self.raw_zero is None:
            return
        axis = self._motion_axis()
        ratios = []
        for nominal, mark, gm in ((90.0, self.raw_plus, self.g_plus),
                                  (-90.0, self.raw_minus, self.g_minus)):
            if mark is None:
                continue
            d = mark - self.raw_zero
            if abs(d) < MIN_SPAN_RAW:
                continue
            if abs(d) > MAX_SPAN_RAW:
                self.span_overshoot = True
            # 优先用重力测出的「实际转了多少度」：用户手转 90° 很难准，
            # 按名义值算会留下成比例的系统误差，转几圈后就是几十度。
            theta = None
            if axis is not None and gm is not None and self.g_ref is not None:
                t = _angle_about(self.g_ref, gm, axis)
                if t is not None:
                    if t * d < 0:
                        t = -t                  # 与积分方向对齐
                    # 与名义值只差 2° 以内就用名义值：重力读数有 ~0.03°
                    # 噪声，不必为一个本就接近 90° 的标定引入偏差
                    if 45.0 <= abs(t) <= 135.0 \
                            and abs(abs(t) - abs(nominal)) > 2.0:
                        theta = t
            if theta is None:
                theta = nominal                 # 重力不可信时退回名义值
            if nominal > 0:
                self.theta_plus = theta
            else:
                self.theta_minus = theta
            r = theta / d
            if SCALE_MIN <= abs(r) <= SCALE_MAX:
                ratios.append(r)
                self.spans_ok += 1
        if ratios:
            self.scale = sum(ratios) / len(ratios)
            self.scale0 = self.scale
            # 立即用新量程刷新读数，否则界面会停在标定前的值
            if self.raw_zero is not None:
                self.angle_now = (self.raw - self.raw_zero) * self.scale
                self.turns = int(self.angle_now / 360.0)      # 限幅基准；之后只允许小幅微调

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
            # 零偏只在「静止」时采样：任一轴超过 STILL_LSB 视为在动，
            # 跳过本帧。凑满 120 个静止帧才完成校准。
            if max(abs(gx), abs(gy), abs(gz)) < STILL_LSB:
                self.add_calib(gx, gy, gz)
            self._prev_t = t
            return

        dt = 0.0 if self._prev_t is None else t - self._prev_t
        self._prev_t = t
        if dt <= 0.0 or dt > 0.25:
            dt = 0.0

        w = (gx - self._bias[0], gy - self._bias[1], gz - self._bias[2])
        rate = _dot(w, self._axis) / GYRO_SCALE
        if abs(rate) > RATE_MAX:      # 坏帧：丢弃，不积分
            rate = 0.0

        # 先把上一轮判成「只是抖动」的积分平滑扣掉（视觉上不跳）
        if dt > 0.0 and self._rewind != 0.0:
            step = self._rewind * min(1.0, dt / REWIND_TAU)
            self.raw -= step
            self._rewind -= step
            if abs(self._rewind) < 1e-4:
                self._rewind = 0.0

        self.raw += rate * dt
        self._raw_acc += rate * dt     # 纯积分：重力锚定用它量漂移率
        self.rate = rate
        # 立刻起转就取消「静止」标志，不必等下一个评估周期（UI 不误导）
        if abs(rate) > 15.0:
            self.still = False

        # 累计运动（Σw·wᵀ 与 Σw），供 ±90° 标定反推实际转角
        if abs(rate) > 12.0:
            for i in range(3):
                self._wsum[i] += w[i]
                for j in range(3):
                    self._pca[i][j] += w[i] * w[j]

        # ---- 静止判据：观察窗口内的净转角 ----
        # 手扶着方向盘时单帧角速度能抖到十几 °/s，任何瞬时门槛都会被打断。
        # 换成「这一整段到底有没有转出去」：净转角小 ⇒ 是抖动，撤销它。
        if dt > 0.0:
            self._win.append((t, rate, dt, w))
            while self._win and t - self._win[0][0] > LOCK_WIN_S:
                self._win.pop(0)
            if (self._win and t - self._win[0][0] >= LOCK_WIN_S * 0.75
                    and t - self._last_eval >= LOCK_EVAL_S):
                self._last_eval = t
                net = 0.0
                path = 0.0
                peak = 0.0
                for e in self._win:
                    step = e[1] * e[2]
                    net += step
                    path += abs(step)
                    if abs(e[1]) > peak:
                        peak = abs(e[1])
                # 静止 = 净转角几乎为零，或者「来回抖」（净转角只占总路程
                # 一小部分）。后者能把「手扶着方向盘持续微抖」和「3°/s 的
                # 单向慢转」区分开 —— 慢转的净转角 ≈ 总路程。
                shaky = (abs(net) < NET_LOCK_DEG and path > 1e-6
                         and abs(net) / path < NET_PATH_RATIO)
                if peak < LOCK_PEAK_RATE and (abs(net) < NET_TINY_DEG or shaky):
                    self.still = True
                    self._rewind += net      # 稍后平滑撤销这段积分
                    # 注意：这里不学零偏。窗口平均残差看起来很像零偏，但
                    # 只要窗口里混进一段真实运动，它就成了「运动 + 零偏」，
                    # 吸收进去就把零偏带飞（实测 190 LSB ≈ 11.6°/s，之后
                    # 读数 3°/s 匀速爬 26 秒）。零偏只由重力窗口学。
                    self._win.clear()
                else:
                    self.still = False


        # ---- 重力参考校正 ----
        gn = _norm((ax, ay, az))
        if gn is not None:
            self._g_hist.append(gn)
            if len(self._g_hist) > 200:
                self._g_hist.pop(0)
            self._grav_check(gn, dt, t)
            # 静止平台：停住时把重力方向平均下来，离开时结算一次
            if self.still:
                if self._park_g is None:
                    self._park_g = gn
                    self._park_n = 1
                else:
                    self._park_n += 1
                    k = 1.0 / min(400, self._park_n)
                    self._park_g = _norm([self._park_g[i] + (gn[i] - self._park_g[i]) * k
                                          for i in range(3)]) or self._park_g
            elif self._park_n >= 150:
                self._close_park()
        if self._ref_flash > 0.0:
            self._ref_flash = max(0.0, self._ref_flash - dt)
        if (self.g_ref is not None and len(self._g_hist) >= 5
                and self.still):
            h = self._g_hist[-20:]
            gm = _norm(tuple(sum(v[i] for v in h) / len(h)
                             for i in range(3)))
            dg = 999.0
            if gm is not None:
                dg = math.degrees(math.acos(
                    max(-1.0, min(1.0, _dot(gm, self.g_ref)))))
            if dg <= REF_TOL_DEG:
                self._ref_dwell += dt
                if self._ref_dwell >= REF_PARK_S:
                    self._ref_step += dt
                    if self._ref_step >= REF_STEP_S:
                        self._ref_step = 0.0
                        self._apply_ref()
            else:
                self._ref_dwell = 0.0
                self._ref_step = 0.0
        else:
            self._ref_dwell = 0.0
            self._ref_step = 0.0

        base = self.raw_zero if self.raw_zero is not None else 0.0
        self.angle_now = (self.raw - base) * self.scale
        self.turns = int(self.angle_now / 360.0)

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

    def _grav_check(self, gn, dt, t) -> None:
        """重力锚定：姿态没变而积分在走 ⇒ 那是漂移，不是转动。

        「窗口净转角」判据分不清 3°/s 的漂移和 3°/s 的慢转（数值上完全
        相同），所以它只能撤销抖动，不能学零偏。唯一可靠的监督信号是
        重力：真转会带着重力一起转，漂移不会。实测转轴与重力夹角 41°，
        真 3°/s 转动 ⇒ 重力每秒变 2°/s；而漂移时重力 < 0.1°/s，裕量 20 倍。

        两个细节很关键：
        · 漂移率用「纯积分累计」_raw_acc 算，不能用 raw —— raw 会被这里的
          拉回、以及抖动撤销改动，用它算会把拉回当成「没漂」而学不动。
        · 锚点是固定的 (重力, raw)。真转时锚点跟着前进；确认姿态不动时
          锚点不动，raw 被拉向它 —— 这样读数才真的停住。
        """
        if self._g_slow is None:
            self._g_slow = gn
        elif dt > 0.0:
            kg = min(1.0, dt / GRAV_LP_TAU)
            self._g_slow = _norm([self._g_slow[i] + (gn[i] - self._g_slow[i]) * kg
                                  for i in range(3)]) or self._g_slow
        gs = self._g_slow
        if self._g_anchor is None:
            self._g_anchor = (gs, t, self.raw)
            self._learn_t, self._learn_acc = t, self._raw_acc
            return
        ga, ta, ra = self._g_anchor
        el = t - ta
        if el >= GRAV_WIN_S and t - self._last_grav_eval >= GRAV_EVAL_S:
            self._last_grav_eval = t
            dgc = math.degrees(math.acos(max(-1.0, min(1.0, _dot(gs, ga)))))
            g_rate = dgc / el
            if g_rate > GRAV_DRIFT_TOL:
                # 姿态在变 ⇒ 真的在转。锚点跟着前进，别碰 raw
                self._g_anchor = (gs, t, self.raw)
                ga, ta, ra = self._g_anchor
                self._learn_t, self._learn_acc = t, self._raw_acc
                self.grav_lock = False
                self.grav_rate = 0.0
            else:
                # 姿态一点没变，可积分却走了这么些 ⇒ 这段全是漂移。
                #
                # 学习基准 _learn_acc 必须跟着「每次学习」前进，不能一直用
                # 锚点：锚点含着「零偏改正之前」已经多积的那部分，不前进
                # 就会一直被算成漂移，学到过头（实测学到 59 LSB 时真值 49）。
                el2 = t - self._learn_t
                if el2 >= GRAV_LEARN_S:
                    drift = (self._raw_acc - self._learn_acc) * self.scale / el2
                    self.grav_rate = drift
                    self.grav_lock = abs(drift) >= GRAV_DEADBAND
                    if self.grav_lock:
                        peak = max((abs(v[1]) for v in self._win), default=0.0)
                        # 峰值门槛要跟着漂移率走：零偏本身就偏 10°/s 时，
                        # 每帧读数自然在 10°/s 上下跳，用固定的 15°/s 门槛
                        # 会被当成「在大动作」，永远学不到
                        lim = max(GRAV_QUIET_RATE, abs(drift) * 2.0 + 5.0)
                        # 还要窗口净转角判据也同意「静止」：重力只能证明
                        # 「姿态没变」，证明不了「刚才没在动」（比如转动中途
                        # 刚好停一下、或绕轴来回摆），两个条件都满足才学
                        if self.still and peak < lim and abs(drift) < GRAV_LEARN_MAX:
                            # 沿轴一次性缩放，不能各轴独立截断 —— 独立截断会
                            # 破坏方向（y 轴权重 1.0 被截、x 轴 0.15 不截），
                            # 学出来的零偏偏离转轴，越学越歪
                            mag = drift * GYRO_SCALE * GRAV_LEARN_RATE
                            mag = max(-GRAV_LEARN_STEP, min(GRAV_LEARN_STEP, mag))
                            for i in range(3):
                                self._bias[i] += self._axis[i] * mag
                            self._clamp_bias()
                    self._learn_t, self._learn_acc = t, self._raw_acc
        # 拉回要每帧做（平滑），不能跟着 0.1 s 的评估节流走，否则读数会抖
        if self.grav_lock and dt > 0.0 and abs(self.grav_rate) < GRAV_PULL_MAX:
            self.raw += (ra - self.raw) * min(1.0, dt / GRAV_PULL_TAU)

    def _close_park(self):
        """一个静止平台结束：用与上一个平台的重力夹角学量程比例。

        重力是绝对的：两个静止姿态之间的重力夹角就是真实转过的角度。
        与这段时间的积分角一除，就得到「积分 → 真实」的比例 —— 它同时
        吸收了转轴与配置权重轴的偏差（cosβ），不需要用户标 ±90°。
        只在没做过量程标定时启用（auto_span），避免覆盖手动标定。
        """
        g = self._park_g
        self._park_g = None
        self._park_n = 0
        if g is None or not self.auto_span:
            return
        prev = self._prev_park
        self._prev_park = (g, self.raw)
        if prev is None:
            return
        g0, raw0 = prev
        dth = math.degrees(math.acos(
            max(-1.0, min(1.0, _dot(g0, g)))))     # 0..180
        dr = self.raw - raw0
        if dr < 0:
            dth = -dth
        if abs(dth) < 25.0 or abs(dr) < 8.0 or abs(dth) > 165.0:
            return                                  # 转得太少/太多，不学
        ratio = dth / dr
        if ratio <= 0 or not (0.3 <= ratio <= 3.2):
            return                                  # 离谱的估计直接丢掉
        self._ratio = (ratio if self._ratio is None
                       else self._ratio + (ratio - self._ratio) * 0.3)
        r = self._ratio
        if abs(r - self.scale) <= 0.04 * abs(self.scale):
            return
        # 换比例时把原点一起换算，读数保持连续（不会突然跳一下）
        cur = self.angle_now
        self.scale = r
        self.scale0 = r
        if self.raw_zero is not None:
            self.raw_zero = self.raw - cur / r

    def _apply_ref(self):
        """在参考姿态抹掉累积误差：k=0 修零位，k≠0 微量修量程比例。

        重力与 g_ref 吻合说明转回了标定 0° 的那个姿态，真实角度必然是
        360 的整数倍。此时显示的残差 = 累积误差（漂移+滞回+量程偏差），
        直接按比例抹掉即可，不需要知道转轴、也不需要用户再标定。
        """
        if self.raw_zero is None or abs(self.scale) < 1e-9:
            return
        ang = (self.raw - self.raw_zero) * self.scale
        k = int(round(ang / 360.0))
        err = ang - 360.0 * k
        self.ref_err = err
        if abs(err) > REF_MAX_ERR or abs(err) < 0.05:
            return
        if k == 0:
            # 零位残差：移动原点（角度 = (raw−raw_zero)×scale）
            self.raw_zero += (err / self.scale) * REF_GAIN
        else:
            # 整圈残差：说明量程比例有偏差，按 1/圈数 的比例微调
            self.scale *= 1.0 - REF_GAIN * err / (360.0 * k)
            mag0 = abs(self.scale0) or 1.0
            sgn = 1.0 if self.scale0 >= 0 else -1.0
            mag = min(mag0 * (1 + REF_SCALE_LIMIT),
                      max(mag0 * (1 - REF_SCALE_LIMIT), abs(self.scale)))
            self.scale = sgn * mag
        self.ref_fixes += 1
        self._ref_flash = 2.0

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
            "gyro": (0.0, 0.0, 0.0), "accel": (0.0, 0.0, 0.0),
            "scale": 1.0, "origin": 0.0, "vjoy_ok": False,
            "vjoy_msg": "—",
        }
        self._lock = threading.Lock()
        self._q = queue.Queue()
        # 抗手抖：迟滞死区 + 一阶低通
        self._inside = True
        self._smooth = 0.0
        self._prev_now = None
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

                cfg = self.cfg
                ang = self.eng.angle(cfg["invert"])

                # ---- 抗手抖 ----
                # 迟滞死区：进 0 的门限是 dz，离开 0 需要超过 dz，
                # 回到 0 要低于 0.6×dz，避免在门限附近来回抖。
                # 一阶低通：把剩余的高频抖动滤掉，死区越大时间常数越大。
                dz = max(0.0, float(cfg["deadzone"]))
                if self._inside:
                    if abs(ang) > dz:
                        self._inside = False
                else:
                    if abs(ang) < dz * 0.6:
                        self._inside = True
                target = 0.0 if self._inside else ang

                dt = 0.0 if self._prev_now is None else now - self._prev_now
                self._prev_now = now
                # 时间常数随转速自适应：
                #   静止/慢速 -> 用较大的 tau（强滤波，压住手抖）
                #   快速打方向 -> tau 降到 10ms（几乎不滤，避免滞后）
                # 固定 tau 会顾此失彼：死区 5° 时 360°/s 会滞后 60°。
                rate_abs = abs(self.eng.rate)
                tau_slow = min(0.15, max(0.02, dz / 25.0))
                tau_fast = 0.010
                if rate_abs <= 10.0:
                    tau = tau_slow
                elif rate_abs >= 60.0:
                    tau = tau_fast
                else:
                    f = (rate_abs - 10.0) / 50.0
                    tau = tau_slow + (tau_fast - tau_slow) * f
                k = (1.0 - math.exp(-dt / tau)) if dt > 0.0 else 1.0
                self._smooth += (target - self._smooth) * k
                ang_out = self._smooth

                limit = max(1.0, cfg["limit"] / max(0.05, cfg["sensitivity"]))
                out = max(-1.0, min(1.0, ang_out / limit))
                if self._vjoy:
                    self._vjoy.set_steering(out)

                if st.battery:
                    battery = st.battery
                span = now - last_hz
                if span >= 0.5:
                    self._set(hz=frames / span, battery=battery)
                    frames = 0
                    last_hz = now

                self._log_line(now, st, ang_out)
                self._set(raw=self.eng.raw, angle=ang_out,
                          turns=self.eng.turns_f(cfg["invert"]),
                          out=out, calib=self.eng.calib_progress,
                          calibrated=self.eng.calibrated,
                          still=self.eng.still,
                          grav=self.eng.grav_lock,
                          grav_rate=self.eng.grav_rate,
                          ref=self.eng.ref_recent,
                          gyro=(st.gyro_x, st.gyro_y, st.gyro_z),
                          accel=(st.accel_x, st.accel_y, st.accel_z),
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
            f.write("t,gx,gy,gz,ax,ay,az,angle,rate,still,grav,scale,bias_proj\n")
            self._log = f
            self._log_n = 0
        except Exception:
            self._log = None

    def _log_line(self, now, st, ang) -> None:
        f = self._log
        if f is None:
            return
        try:
            e = self.eng
            bp = (e._bias[0] * e._axis[0] + e._bias[1] * e._axis[1]
                  + e._bias[2] * e._axis[2])
            f.write("%.4f,%d,%d,%d,%d,%d,%d,%.3f,%.3f,%d,%d,%.4f,%.1f\n" % (
                now, st.gyro_x, st.gyro_y, st.gyro_z,
                st.accel_x, st.accel_y, st.accel_z, ang,
                e.rate, 1 if e.still else 0, 1 if e.grav_lock else 0,
                e.scale, bp))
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
class App(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("DSE 方向盘 · 陀螺仪映射")
        self.configure(bg=BG)
        self.geometry("880x700")
        self.minsize(820, 660)

        self.cfg = load_cfg()
        self.eng = Steering()
        self.eng.set_weights(self.cfg["wx"], self.cfg["wy"], self.cfg["wz"])
        # 量程比例带符号，合理范围 [0.3, 10]（见 _solve）。旧版本曾把
        # ~64 / −68 这类脏值写进配置（陀螺标度错误时代的「补偿值」），
        # 一旦加载会把角度放大几十倍，表现就是「没动却一直在动」。
        sc = float(self.cfg["scale"])
        self.eng.scale = sc if SCALE_MIN <= abs(sc) <= SCALE_MAX else 1.0
        self.eng.scale0 = self.eng.scale      # 参考校正的限幅基准
        # 配置里没有有效量程（≈1.0）⇒ 用户还没标过 ±90°。这时让引擎自己
        # 用「两个静止姿态之间的重力夹角」学比例，否则积分角只有真实角的
        # 一半左右（配置权重轴与真实转轴常差 40~60°），转几圈就全乱了。
        self.eng.auto_span = abs(self.eng.scale - 1.0) < 0.02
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
        f = self._card(parent, "参数（改完点右侧确认）", 2, pady=(8, 0))

        grid = ttk.Frame(f, style="Card.TFrame")
        grid.pack(fill="x")

        self.var = {}
        specs = [
            ("上限角度(°)", "limit", 90.0, 1440.0, 15.0, "%.0f",
             "单边最大角度，450 = 900° 锁到锁"),
            ("灵敏度", "sensitivity", 0.2, 5.0, 0.1, "%.2f",
             "大于 1 更灵敏"),
            ("死区(°)", "deadzone", 0.0, 20.0, 0.5, "%.1f",
             "越大越稳，滤掉手抖"),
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
        ttk.Checkbutton(line, text="反向", variable=self.var["invert"]
                        ).pack(side="left")
        ttk.Button(line, text="确认", width=5,
                   command=lambda: self._apply_one("invert", None)
                   ).pack(side="left", padx=(4, 0))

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
            elif eng.marks_done == 1:
                self._status("再转到 +90° 或 -90° 点对应按钮", WARN)
            else:
                self._status("与 0° 的位移太小，请确认真的转到了 ±90°", ERR)
        else:
            if eng.span_overshoot:
                self._status("标定完成，量程 ×%.4f；但位移超过一圈，"
                             "确认真的只转了 90°？" % eng.scale, WARN)
            else:
                self._status("标定完成，量程 ×%.4f" % eng.scale, OK)

    def _apply_one(self, key: str, fmt) -> None:
        try:
            raw = self.var[key].get()
        except Exception:
            return
        if key == "invert":
            self.cfg["invert"] = bool(raw)
        elif key == "vjoy_id":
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

    def _status(self, text: str, color: str = FG) -> None:
        self.status.set(text)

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
            self.l_still.configure(text="静止锁 · 角度已冻结", foreground=OK)
        elif s.get("grav"):
            self.l_still.configure(
                text="重力锚定 · 已压制漂移 %.2f°/s" % s.get("grav_rate", 0.0),
                foreground=OK)
        elif s.get("ref"):
            self.l_still.configure(text="已按重力参考校正零点", foreground=ACCENT)
        else:
            self.l_still.configure(text="")

        # 量程提示：没标 ±90° 时角度只有真实角的一半左右（转轴与配置
        # 权重轴常差 40~60°），转几圈就偏出几十度 —— 这是「用一会误差
        # 很大」的主因，必须在界面上说清楚。
        if self.eng.auto_span:
            sc = abs(float(s.get("scale") or 1.0))
            if sc < 1.02:
                self.l_cal.configure(
                    text="量程未标定 · 请标 0° 后再标 +90°（不标会越用越偏）",
                    foreground=ERR)
            else:
                self.l_cal.configure(
                    text="自动量程 ×%.3f（已自动学习；标 ±90° 更准）" % sc,
                    foreground=ACCENT)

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
