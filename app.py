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

# ---- 静止零速修正（ZUPT）----
# 陀螺零偏会随温度缓慢漂移，启动时标一次并不够：静置时残差哪怕只剩
# 5 LSB（≈0.3°/s），也会被一帧不漏地积分下去，角度就以每秒零点几度
# 单向爬升 —— 表现正是「不动的时候度数一直在变」（实测 0.12~0.15°/s，
# 36 秒漂 5.9°）。所以运行时持续做两件事：
#   1) 判定真静止后停止积分 → 角度绝对冻结，杜绝可见漂移
#   2) 同时用低通把零偏往实测残差上跟 → 下次转动起点是准的
# 静止判据取自 50 ms 低通后的三轴残差，单帧手抖不会误判。
STILL_TRACK_LSB = 25.0     # 残差门槛（≈1.5°/s）
STILL_LP_TAU = 0.05        # 判据低通时间常数（秒）
STILL_HOLD_S = 0.12        # 连续静止多久才判定真静止（秒）
STILL_TRACK_TAU = 0.40     # 零偏收敛时间常数（秒）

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

        self._w_lp = [0.0, 0.0, 0.0]   # 去零偏后残差的低通（静止判据）
        self._still_t = 0.0            # 已连续静止的时长（秒）
        self.still = False             # 当前是否判定为静止

        # 标定点（raw 读数）
        self.raw_zero = None
        self.raw_plus = None
        self.raw_minus = None
        self.spans_ok = 0             # 已接受并生效的量程点数
        self.span_overshoot = False   # 标定 ±90° 时疑似多转了整圈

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

    # -- 标定 ---------------------------------------------------------
    def mark_zero(self):
        """把当前姿态记为 0°：只记 raw，不清 raw。"""
        self.raw_zero = self.raw
        self.angle_now = 0.0
        self.turns = 0

    def mark_plus90(self):
        self.raw_plus = self.raw
        self._solve()

    def mark_minus90(self):
        self.raw_minus = self.raw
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
        ratios = []
        for nominal, mark in ((90.0, self.raw_plus), (-90.0, self.raw_minus)):
            if mark is None:
                continue
            d = mark - self.raw_zero
            if abs(d) < MIN_SPAN_RAW:
                continue
            if abs(d) > MAX_SPAN_RAW:
                self.span_overshoot = True
            r = nominal / d
            if SCALE_MIN <= abs(r) <= SCALE_MAX:
                ratios.append(r)
                self.spans_ok += 1
        if ratios:
            self.scale = sum(ratios) / len(ratios)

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

        # ---- 静止检测（三轴残差都小，且持续 STILL_HOLD_S）----
        if dt > 0.0:
            kf = min(1.0, dt / STILL_LP_TAU)
            for i in range(3):
                self._w_lp[i] += (w[i] - self._w_lp[i]) * kf
        if max(abs(v) for v in self._w_lp) < STILL_TRACK_LSB:
            self._still_t += dt
        else:
            self._still_t = 0.0
        # 快速退出：只看低通会把「起步」的头几十毫秒一起冻结，这段丢角
        # 还会被写进量程标定（实测每次换向少 0.6°，往返几次就到 4°）。
        # 瞬时残差一旦明显超过噪声水平就立刻解锁，丢失降到 0.03° 量级。
        if max(abs(v) for v in w) > 2.0 * STILL_TRACK_LSB:
            self._still_t = 0.0
            self._w_lp[0], self._w_lp[1], self._w_lp[2] = w
        self.still = self._still_t >= STILL_HOLD_S

        rate = _dot(w, self._axis) / GYRO_SCALE
        if abs(rate) > RATE_MAX:      # 坏帧：丢弃，不积分
            rate = 0.0

        if self.still:
            # 真静止：零偏跟住实测残差，同时停止积分。
            # 只跟踪零偏不够 —— 残差收敛前的几秒里角度照样在爬；
            # 停止积分才是「不动就不变」的硬保证。
            if dt > 0.0:
                kb = min(1.0, dt / STILL_TRACK_TAU)
                for i in range(3):
                    self._bias[i] += w[i] * kb
                    self._w_lp[i] -= w[i] * kb   # 残差随零偏同步收敛
            rate = 0.0

        self.rate = rate
        self.raw += rate * dt

        base = self.raw_zero if self.raw_zero is not None else 0.0
        self.angle_now = (self.raw - base) * self.scale
        self.turns = int(self.angle_now / 360.0)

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
            "calib": 0.0, "calibrated": False, "still": False,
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
            f = open(p, "w", encoding="utf-8", newline="")
            f.write("t,gx,gy,gz,ax,ay,az,angle\n")
            self._log = f
            self._log_n = 0
        except Exception:
            self._log = None

    def _log_line(self, now, st, ang) -> None:
        f = self._log
        if f is None:
            return
        try:
            f.write("%.4f,%d,%d,%d,%d,%d,%d,%.3f\n" % (
                now, st.gyro_x, st.gyro_y, st.gyro_z,
                st.accel_x, st.accel_y, st.accel_z, ang))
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
        else:
            self.l_still.configure(text="")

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
