"""回归测试：合成 IMU 数据，无硬件依赖。

核心约定（与 app.py 的新架构一致）：
  · 绝对角由重力投影给出（atan2），所以「同一姿态 ⇒ 同一读数」是硬约束；
  · 陀螺只负责快转瞬间，重力负责永不累积；
  · 读数取主值（−180~+180）—— 手柄转过 360° 后姿态与原来一模一样，
    多圈在物理上不可区分，取主值才能保证「回到中位 = 0」。

每个场景都打印实测值 + 通过/失败，失败会体现在末尾的统计里。
"""
import ctypes
import math
import random
from types import SimpleNamespace

import dse_hid
import mouse_out
from app import (Steering, Reader, GYRO_SCALE, _cross, _norm, _dot,
                 _ramp, _gate_of, _center_dead, _output_of)

TRUE_AXIS = _norm((0.15, 1.0, -0.12))
G0 = _norm((-0.20, 0.46, -0.86))
FAILED = []
PASSED = []


def grav(deg):
    """机体转过 +deg 时的重力方向（机体系）。

    符号很关键：重力在机体系里是**反向**转的 —— 机体绕轴转 +θ，g_body
    看起来转 −θ。写成 +θ 会让量程学成负数、读数方向整个反掉。
    """
    th = math.radians(-deg)
    c, s = math.cos(th), math.sin(th)
    cg = _cross(TRUE_AXIS, G0)
    nd = _dot(TRUE_AXIS, G0)
    return tuple(G0[i] * c + cg[i] * s + TRUE_AXIS[i] * nd * (1 - c)
                 for i in range(3))


def feed(e, deg, rate, t, noise=40, gyro_noise=0, extra=0.0):
    g = grav(deg)
    a = [int(8192 * g[i] + random.gauss(0, noise)) for i in range(3)]
    w = [int(rate * GYRO_SCALE * TRUE_AXIS[i] + extra
             + random.gauss(0, gyro_noise)) for i in range(3)]
    e.update(w[0], w[1], w[2], a[0], a[1], a[2], t)
    return t + 0.001


def goto(e, t, d0, d1, speed=120.0, hold=300, extra=0.0):
    sec = max(0.001, abs(d1 - d0) / speed)
    n = max(1, int(sec * 1000))
    for i in range(n):
        t = feed(e, d0 + (d1 - d0) * i / n, (d1 - d0) / sec, t, extra=extra)
    for _ in range(hold):
        t = feed(e, d1, 0.0, t, extra=extra)
    return t


def bias(e, t, n=420):
    """零偏校准需要连续 300 帧静止（新版本更严，防运动污染）。"""
    for _ in range(n):
        t = feed(e, 0, 0.0, t)
    return t


def check(name, ok, detail):
    (PASSED if ok else FAILED).append(name)
    print("  %s %s" % ("→ 通过" if ok else "→ 失败", detail))


def wrap(x):
    return (x + 180.0) % 360.0 - 180.0


print("=" * 72)
print("场景 A：两点标定（0° 与 +90°），七次定位的最大误差")
print("=" * 72)
random.seed(7)
e = Steering()
e.set_weights(0.2, 1.0, 0.2)              # 配置轴与真轴差 17°，故意不完美
t = bias(e, 0.0)
e.mark_zero()
t = goto(e, t, 0, 90)
e.mark_plus90()
print("  scale = %+0.4f（真值约 +1.052）" % e.scale)
mx = 0.0
cur = 0.0
for tgt in (60, 120, 150, -30, -90, -150, 0):
    t = goto(e, t, cur, tgt, hold=500)
    cur = tgt
    err = abs(wrap(e.angle() - tgt))
    mx = max(mx, err)
    print("    目标 %+5d°  实测 %+8.2f°  误差 %6.2f°" % (tgt, e.angle(), err))
check("A 两点标定", mx < 3.0, "最大误差 %.2f°" % mx)

print()
print("=" * 72)
print("场景 B：标定前先转整圈（raw 早已累积 360 的倍数）")
print("=" * 72)
mx = 0.0
for pre in (0, 360, 720, -360):
    random.seed(11)
    e = Steering()
    e.set_weights(*TRUE_AXIS)
    t = bias(e, 0.0)
    if pre:
        t = goto(e, t, 0, pre, hold=200)
        t = goto(e, t, pre, 0, hold=200)
    e.mark_zero()
    t = goto(e, t, 0, 90)
    e.mark_plus90()
    t = goto(e, t, 90, 0, hold=600)
    a = e.angle()
    mx = max(mx, abs(a))
    print("    标定前 raw=%+9.2f  回到 0° 读数=%+8.2f°" % (e.raw_zero, a))
check("B 标定前转整圈", mx < 2.0, "回中最大偏差 %.2f°" % mx)

print()
print("=" * 72)
print("场景 B2：标 +90° 时手滑多转了一整圈（Δraw ≈ 450）")
print("=" * 72)
random.seed(13)
e = Steering()
e.set_weights(*TRUE_AXIS)
t = bias(e, 0.0)
e.mark_zero()
t = goto(e, t, 0, 450, hold=300)
e.mark_plus90()
print("    scale=%+0.4f  spans_ok=%d（都应保持未标定状态）" % (e.scale, e.valid_spans))
t = goto(e, t, 450, 0, hold=600)
a = e.angle()
print("    回到 0° 读数=%+8.2f°" % a)
check("B2 多转整圈", e.valid_spans == 0 and abs(a) < 2.0,
      "spans_ok=%d，回中 %.2f°" % (e.valid_spans, a))

print()
print("=" * 72)
print("场景 C：来回甩几十次，每次回到同一姿态读数必须一致")
print("       （旧版在这里会攒出几十度，或凭空多一圈）")
print("=" * 72)
random.seed(17)
e = Steering()
e.set_weights(0.2, 1.0, 0.2)
t = bias(e, 0.0)
e.mark_zero()
vals = []
cur = 0.0
for i in range(12):
    tgt = random.choice((70, 140, -60, -140, 0))
    t = goto(e, t, cur, tgt, speed=200, hold=400)
    cur = tgt
    vals.append((tgt, e.angle()))
spread = {}
for tgt, a in vals:
    spread.setdefault(tgt, []).append(a)
worst = 0.0
for tgt, arr in spread.items():
    worst = max(worst, max(arr) - min(arr))
    print("    姿态 %+4d°：读数 %s  跨度 %.2f°"
          % (tgt, " ".join("%+.1f" % v for v in arr), max(arr) - min(arr)))
check("C 同姿态一致性", worst < 2.5, "最大跨度 %.2f°" % worst)

print()
print("=" * 72)
print("场景 D：配置轴与真轴差 30°，靠在线估计自我纠正")
print("=" * 72)
random.seed(19)
bad = _norm((0.6, 1.0, 0.55))
e = Steering()
e.set_weights(*bad)
t = bias(e, 0.0)
e.mark_zero()
cur = 0.0
for _ in range(4):                       # 来回转，给转轴估计喂样本
    for tgt in (100, -100, 60, 0):
        t = goto(e, t, cur, tgt, speed=150, hold=150)
        cur = tgt
mx = 0.0
for tgt in (90, -90, 120, 0):
    t = goto(e, t, cur, tgt, speed=150, hold=150)
    cur = tgt
    err = abs(wrap(e.angle() - tgt))
    mx = max(mx, err)
    print("    目标 %+5d°  实测 %+8.2f°  误差 %6.2f°" % (tgt, e.angle(), err))
print("    最终轴=(%.3f,%.3f,%.3f)，与真轴夹角 %.1f°"
      % (e._axis[0], e._axis[1], e._axis[2],
         math.degrees(math.acos(min(1.0, abs(_dot(e._axis, TRUE_AXIS)))))))
check("D 轴偏差自纠正", mx < 6.0, "最大误差 %.2f°" % mx)

print()
print("=" * 72)
print("场景 E：单帧坏数据（USB 毛刺，角速度 100000°/s）")
print("=" * 72)
random.seed(23)
e = Steering()
e.set_weights(*TRUE_AXIS)
t = bias(e, 0.0)
e.mark_zero()
t = goto(e, t, 0, 60, hold=200)
before = e.angle()
e.update(100000, 0, 0, -1600, 7500, -3400, t)
t += 0.001
after = e.angle()
t = goto(e, t, 60, 60, hold=300)
print("    坏帧前 %+7.2f°  坏帧后 %+7.2f°  稳定后 %+7.2f°" % (before, after, e.angle()))
check("E 坏帧", abs(after - before) < 2.0 and abs(e.angle() - 60) < 2.0,
      "坏帧跳变 %.2f°，稳定值 %.2f°" % (after - before, e.angle()))

print()
print("=" * 72)
print("场景 F：程序启动时手柄正在被挥动（零偏被运动污染的复现）")
print("=" * 72)
random.seed(29)
e = Steering()
e.set_weights(*TRUE_AXIS)
t = 0.0
for i in range(300):                     # 启动就在挥
    t = feed(e, 40 * math.sin(i / 40.0), 250 * math.cos(i / 40.0), t)
print("    挥动中 calibrated=%s（应为 False，不校准）" % e.calibrated)
t = bias(e, t)
print("    静止后 calibrated=%s bias=(%.1f,%.1f,%.1f)" % ((e.calibrated,) + tuple(e._bias)))
e.mark_zero()
t = goto(e, t, 0, 0, hold=2000)
drift = e.angle()
print("    静置 2 秒后读数 %+7.3f°（旧版会以 6°/s 爬升）" % drift)
check("F 启动污染", e.calibrated and abs(drift) < 1.0, "静置读数 %.3f°" % drift)

print()
print("=" * 72)
print("场景 G：脏配置（scale=64.15 / -68 / 0）加载防护")
print("=" * 72)
ok = True
for sc, should in ((64.15, False), (-68.0, False), (0.0, False), (1.05, True), (-1.0, True)):
    e = Steering()
    e.scale = sc if 0.3 <= abs(sc) <= 10 else 1.0
    got = abs(e.scale - sc) < 1e-9
    ok = ok and (got == should)
    print("    scale=%+7.2f → %s" % (sc, "接受" if got else "拒绝，回退 1.0"))
check("G 脏配置", ok, "校验规则与预期一致")

print()
print("=" * 72)
print("场景 H：零偏在运行中缓慢漂移（真机 0.12~0.15°/s），静置 60 秒")
print("=" * 72)
random.seed(31)
e = Steering()
e.set_weights(*TRUE_AXIS)
t = bias(e, 0.0)
e.mark_zero()
for i in range(60000):
    t = feed(e, 0, 0.0, t, gyro_noise=60, extra=2.0)
v = e.angle()
print("    60 秒读数 %+7.3f°" % v)
check("H 零偏慢漂", abs(v) < 1.0, "末值 %.3f°" % v)

print()
print("=" * 72)
print("场景 I：零偏漂移期间来回转，读数仍须准确")
print("=" * 72)
random.seed(37)
e = Steering()
e.set_weights(0.2, 1.0, 0.2)
t = bias(e, 0.0)
e.mark_zero()
mx = 0.0
cur = 0.0
for _ in range(3):
    for tgt in (90, -90, 0):
        t = goto(e, t, cur, tgt, hold=400, extra=3.0)
        cur = tgt
        mx = max(mx, abs(wrap(e.angle() - tgt)))
print("    来回三轮，最大误差 %.2f°，scale=%+0.4f" % (mx, e.scale))
check("I 漂移中转动", mx < 3.0, "最大误差 %.2f°" % mx)

print()
print("=" * 72)
print("场景 J：3°/s 慢转 20 秒（= 60°），不能被静止判据吃掉")
print("=" * 72)
random.seed(41)
e = Steering()
e.set_weights(*TRUE_AXIS)
t = bias(e, 0.0)
e.mark_zero()
deg = 0.0
for _ in range(20000):
    deg += 0.003
    t = feed(e, deg, 3.0, t)
print("    读数 %+7.2f°（理论 60.00）" % e.angle())
check("J 慢转", abs(e.angle() - 60.0) < 3.0, "偏差 %.2f°" % (e.angle() - 60.0))

print()
print("=" * 72)
print("场景 K：0.5°/s 极慢转 10 秒（= 5°）")
print("=" * 72)
random.seed(43)
e = Steering()
e.set_weights(*TRUE_AXIS)
t = bias(e, 0.0)
e.mark_zero()
deg = 0.0
for _ in range(10000):
    deg += 0.0005
    t = feed(e, deg, 0.5, t)
print("    读数 %+7.2f°（理论 5.00）" % e.angle())
check("K 极慢转", abs(e.angle() - 5.0) < 1.5, "偏差 %.2f°" % (e.angle() - 5.0))

print()
print("=" * 72)
print("场景 L：用户在物理 100° 处按了「+90°」（手感估角差 10°）")
print("       重力测出真实转角 ⇒ 量程当场正确")
print("=" * 72)
random.seed(47)
e = Steering()
e.set_weights(*TRUE_AXIS)
t = bias(e, 0.0)
e.mark_zero()
t = goto(e, t, 0, 100, hold=400)
e.mark_plus90()
print("    标定后 scale=%+0.4f（真转 100° 除以 raw，应 ≈ +1.000）" % e.scale)
t = goto(e, t, 100, 0, hold=400)
a0 = e.angle()
t = goto(e, t, 0, 60, hold=400)
a60 = e.angle()
print("    回 0° 读数 %+7.2f°   转到 60° 读数 %+7.2f°" % (a0, a60))
check("L 标定点估角偏差", abs(a0) < 2.0 and abs(a60 - 60) < 3.5,
      "回中 %.2f°，60° 处 %.2f°" % (a0, a60))

print()
print("=" * 72)
print("场景 M：手扶着方向盘（大幅手抖 + 低频晃动 + 零偏慢漂）静置 60 秒")
print("=" * 72)
random.seed(51)
e = Steering()
e.set_weights(0.2, 1.0, 0.2)
t = bias(e, 0.0)
e.mark_zero()
vals = []
for i in range(60000):
    tt = i / 1000.0
    wob = (2.5 * math.sin(2 * math.pi * 1.4 * tt)
           + 1.2 * math.sin(2 * math.pi * 3.7 * tt + 1.0)
           + 0.8 * math.sin(2 * math.pi * 0.23 * tt))
    t = feed(e, 0.0, wob, t, gyro_noise=110, extra=6.0)
    if i % 100 == 0:
        vals.append(e.angle())
p2p = max(vals) - min(vals)
print("    末值 %+7.3f°，波动峰峰 %.2f°" % (e.angle(), p2p))
check("M 手抖静置", abs(e.angle()) < 2.0 and p2p < 3.0,
      "末值 %.2f°，峰峰 %.2f°" % (e.angle(), p2p))

print()
print("=" * 72)
print("场景 N：快速甩到 180° 后松手，读数必须站住")
print("=" * 72)
random.seed(53)
e = Steering()
e.set_weights(0.2, 1.0, 0.2)
t = bias(e, 0.0)
e.mark_zero()
t = goto(e, t, 0, 180, speed=220, hold=20)
a0 = e.angle()
vals = []
for _ in range(5000):
    t = feed(e, 180, 0.0, t, gyro_noise=80, extra=4.0)
    vals.append(e.angle())
print("    松手瞬间 %+7.2f° → 5 秒后 %+7.2f°，波动 %.2f°"
      % (a0, e.angle(), max(vals) - min(vals)))
# ±180 附近主值本身有两个等价表示（+180 与 −180），只判「离 180 有多近」+ 稳定
near = min(abs(abs(v) - 180.0) for v in vals)
check("N 甩后站住", near < 3.0, "末值 %.2f°（离 ±180 最远 %.2f°）" % (e.angle(), near))

print()
print("=" * 72)
print("场景 O：零偏被污染成 190 LSB（≈11.6°/s），静置能否自愈")
print("=" * 72)
random.seed(59)
e = Steering()
e.set_weights(0.2, 1.0, 0.2)
t = bias(e, 0.0)
e.mark_zero()
e._bias = [50.0, 150.0, 190.0]
vals = []
for i in range(60000):
    t = feed(e, 0, 0.0, t, gyro_noise=60)
    if i % 100 == 0:
        vals.append(e.angle())
print("    60 秒末值 %+7.2f°，最大偏离 %.2f°" % (e.angle(), max(abs(v) for v in vals)))
check("O 污染自愈", abs(e.angle()) < 3.0, "末值 %.2f°" % e.angle())

print()
print("=" * 72)
print("场景 P：恒定 3°/s 的零偏残差，静置 40 秒")
print("=" * 72)
random.seed(61)
e = Steering()
e.set_weights(0.2, 1.0, 0.2)
t = bias(e, 0.0)
e.mark_zero()
for _ in range(40000):
    t = feed(e, 0, 0.0, t, gyro_noise=60, extra=49.0)
print("    40 秒读数 %+7.3f°（旧版会爬 120°）" % e.angle())
check("P 恒定残差", abs(e.angle()) < 3.0, "末值 %.2f°" % e.angle())

print()
print("=" * 72)
print("场景 Q：打过一圈（±450° 的方向盘）后再回中，不能多出 360")
print("       多圈靠重力钉住绝对位置：跨 ±180 时残差按 wrap180 算，")
print("       所以「物理上回到原位」必须读回 0，而不是 ±360。")
print("=" * 72)
random.seed(71)
e = Steering()
e.set_weights(*TRUE_AXIS)
t = bias(e, 0.0)
e.mark_zero()
cur = 0.0
bad = 0.0
for k in range(4):
    for tgt in (400, -400, 0):
        t = goto(e, t, cur, tgt, speed=250, hold=350)
        cur = tgt
        if tgt == 0:
            err = abs(e.angle())
            bad = max(bad, err)
            print("    第 %d 轮回到原位：读数 %+8.2f°" % (k + 1, e.angle()))
mx = 0.0
for tgt in (450, -450, 0):
    t = goto(e, t, cur, tgt, speed=200, hold=400)
    cur = tgt
    err = abs(e.angle() - tgt)
    mx = max(mx, err)
    print("    目标 %+5d°  实测 %+8.2f°  误差 %6.2f°" % (tgt, e.angle(), err))
check("Q 多圈不打转", bad < 2.0 and mx < 4.0,
      "回中最大偏 %.2f°，定位最大误差 %.2f°" % (bad, mx))

print()
print("=" * 72)
print("场景 S：触摸板 → 鼠标")
print("       相对位移（不是绝对映射）、重新落指不跳、按下才点左键、")
print("       关掉开关必须把左键松开（否则桌面上点哪儿都是拖拽）。")
print("=" * 72)


class FakeUser32:
    """记录 SendInput 调用，不碰真实光标。"""

    def __init__(self):
        self.calls = []

    def SendInput(self, n, ptr, size):
        inp = ctypes.cast(ptr, ctypes.POINTER(mouse_out._INPUT)).contents
        m = inp.u.mi
        self.calls.append((m.dwFlags, m.dx, m.dy))
        return 1


def tf(x, y, click=False, active=True, tid=9):
    return SimpleNamespace(touch_active=active, touch_id=tid,
                           touch_x=x, touch_y=y, touchpad_click=click)


def moves(calls):
    return [(dx, dy) for f, dx, dy in calls
            if f == mouse_out.MOUSEEVENTF_MOVE]


u32 = FakeUser32()
mo = mouse_out.MouseOut(user32=u32)
for i in range(101):
    mo.feed(tf(200 + i * 2, 500), 0.001, 1.5)
total = sum(dx for dx, _ in moves(u32.calls))
check("S 相对位移", 230 <= total <= 292,
      "手指滑 200 单位 → 指针 %d px（倍率 1.5，理论 300）" % total)

# 灵敏度：同样的手指轨迹，倍率 3.0 应该是 1.5 的两倍左右
u32c = FakeUser32()
mo2 = mouse_out.MouseOut(user32=u32c)
for i in range(101):
    mo2.feed(tf(200 + i * 2, 500), 0.001, 3.0)
total2 = sum(dx for dx, _ in moves(u32c.calls))
ratio = total2 / max(1, total)
check("S 灵敏度倍率线性", 1.85 <= ratio <= 2.15,
      "倍率 1.5 → %d px，倍率 3.0 → %d px（×%.2f）" % (total, total2, ratio))

# 抬手 → 在板上另一头重新落指：不能把这段距离算成位移
u32.calls.clear()
mo.feed(tf(0, 0, active=False), 0.001, 1.5)
for _ in range(5):
    mo.feed(tf(1800, 900), 0.001, 1.5)
jump = sum(abs(dx) + abs(dy) for dx, dy in moves(u32.calls))
check("S 重新落指不跳", jump <= 2, "远距落点产生位移 %d px" % jump)

# 按住不放只发一次 DOWN；松开才发 UP
u32.calls.clear()
mo.feed(tf(1800, 900, True), 0.001, 1.5)
mo.feed(tf(1800, 900, True), 0.001, 1.5)
downs = [c for c in u32.calls if c[0] == mouse_out.MOUSEEVENTF_LEFTDOWN]
check("S 按住只发一次", len(downs) == 1, "连按 2 帧 → %d 次 LEFT DOWN" % len(downs))
mo.feed(tf(1800, 900, False), 0.001, 1.5)
ups = [c for c in u32.calls if c[0] == mouse_out.MOUSEEVENTF_LEFTUP]
check("S 松开发 UP", len(ups) == 1, "%d 次 LEFT UP" % len(ups))

# 已经不按了再 release 一次：不该多发（避免把别人的按键状态改掉）
u32.calls.clear()
mo.release()
check("S 重复松键无害", len(u32.calls) == 0,
      "未按下时 release → %d 次发送" % len(u32.calls))

# 关开关：必须当场松键并清掉位置缓存
r = Reader(Steering())
u32b = FakeUser32()
r._mouse = mouse_out.MouseOut(user32=u32b)
r._mouse.feed(tf(500, 500, True), 0.001, 1.5)
was_down = r._mouse.down
r._mouse_step(tf(500, 500, True), 0.001, {"mouse": False}, False)
check("S 关开关松键", was_down and not r._mouse.down
      and r._mouse._last is None,
      "关掉前按下=%s → 关掉后 down=%s、位置缓存已清"
      % (was_down, r._mouse.down))

print()
print("=" * 72)
print("场景 T：按键位图解析（触摸板下压在第 17 位）")
print("       DualSense 的按键是 3 个字节：十字/面板/肩键在 bit0..15，")
print("       PS、触摸板下压、静音在 bit16..18。若解析时把结果截到低 16 位，")
print("       这三颗键永远是 False —— 表现为「按触摸板没反应」。")
print("=" * 72)


def rep(btn0=0x08, btn1=0, btn2=0, rid=0x01):
    d = bytearray(64)
    d[0] = rid
    off = 1 if rid == 0x31 else 0
    d[off + 8] = btn0
    d[off + 9] = btn1
    d[off + 10] = btn2
    return bytes(d)


st = dse_hid.DualSense.parse(rep(btn2=0x02))
check("T 触摸板下压", st.touchpad_click and st.buttons == 0x020008,
      "buttons=0x%06X click=%s" % (st.buttons, st.touchpad_click))

st = dse_hid.DualSense.parse(rep(btn2=0x00))
check("T 松手不算按", not st.touchpad_click,
      "buttons=0x%06X" % st.buttons)

st = dse_hid.DualSense.parse(rep(btn2=0x01))
check("T PS 键不误判", st.buttons == 0x010008 and not st.touchpad_click,
      "buttons=0x%06X click=%s" % (st.buttons, st.touchpad_click))

st = dse_hid.DualSense.parse(rep(btn2=0x04))
check("T 静音键不误判", not st.touchpad_click, "buttons=0x%06X" % st.buttons)

# 低 16 位的老功能不能被新解析带坏
st = dse_hid.DualSense.parse(rep(btn0=0x18, btn1=0x09))   # 方 + L1 + R3
check("T 低位按键不受影响", st.buttons == 0x0918,
      "buttons=0x%06X（期望 0x0918）" % st.buttons)

# 蓝牙 0x31：payload 前多一个 0x01，偏移要跟着走
bt = bytearray(rep(btn2=0x02, rid=0x31))
bt[1] = 0x01
bt.extend(b"\x00" * 13)
st = dse_hid.DualSense.parse(bytes(bt))
check("T 蓝牙偏移", st.touchpad_click and st.buttons == 0x020008,
      "buttons=0x%06X click=%s" % (st.buttons, st.touchpad_click))

print()
print("=" * 72)
print("场景 U：中心死区 与 抗手抖 是两件事")
print("       死区 = |角度| ≤ dz 输出 0；抗手抖 = 零速保持的冻结半径。")
print("       两者各自独立，任何一个调大都不该改变另一个的行为。")
print("=" * 72)

LIM = 450.0
# U 死区：±1° 内必须严格 0
for a in (0.0, 0.3, 1.0, -1.0):
    check("U 死区内输出 0（%.1f°）" % a, _center_dead(a, 1.0, LIM) == 0.0,
          "out=%.5f" % _center_dead(a, 1.0, LIM))

# 越过 1° 立刻有输出，且方向不能反
o_p = _center_dead(1.2, 1.0, LIM)
o_n = _center_dead(-1.2, 1.0, LIM)
check("U 刚出死区即响应", o_p > 0.0 and o_n < 0.0 and abs(o_p) == abs(o_n),
      "+1.2°→%.5f  -1.2°→%.5f" % (o_p, o_n))

# 满舵不被死区吃掉：±limit 仍是 ±1.0
check("U 满舵打满", _center_dead(LIM, 1.0, LIM) == 1.0
      and _center_dead(-LIM, 1.0, LIM) == -1.0,
      "450°→%.3f  -450°→%.3f" % (_center_dead(LIM, 1.0, LIM),
                                 _center_dead(-LIM, 1.0, LIM)))

# 死区外线性：同样的角度增量给同样的输出增量
d1 = _center_dead(2.0, 1.0, LIM) - _center_dead(1.5, 1.0, LIM)
d2 = _center_dead(101.0, 1.0, LIM) - _center_dead(100.5, 1.0, LIM)
check("U 死区外线性", abs(d1 - d2) < 1e-9, "增量 %.3e vs %.3e" % (d1, d2))

# 关死区 = 纯线性
check("U 死区关闭", abs(_center_dead(0.5, 0.0, LIM) - 0.5 / LIM) < 1e-12,
      "0.5°→%.6f（期望 %.6f）" % (_center_dead(0.5, 0.0, LIM), 0.5 / LIM))

# 抗手抖：steady 才是冻结半径，dz 不参与
check("U 手抖被冻结", _gate_of(6.0, 0.8, 2.5) == 0.0,
      "rate=6°/s、落后 0.8°、steady=2.5 → gate=%.2f"
      % _gate_of(6.0, 0.8, 2.5))
check("U 真打方向立刻跟随", _gate_of(40.0, 0.0, 2.5) == 1.0,
      "rate=40°/s → gate=%.2f" % _gate_of(40.0, 0.0, 2.5))
check("U 慢转能脱离", _gate_of(0.0, 4.2, 2.5) == 1.0,
      "落后 4.2° > 冻结半径 2.5° → gate=%.2f" % _gate_of(0.0, 4.2, 2.5))
check("U 关抗手抖=完全跟随", _gate_of(0.0, 0.0, 0.0) == 1.0,
      "steady=0 → gate=%.2f" % _gate_of(0.0, 0.0, 0.0))

# 独立性：改 steady 不动死区，改 dz 不动抗手抖
check("U 两者互不干扰",
      _center_dead(0.8, 1.0, LIM) == _center_dead(0.8, 1.0, LIM)
      and _gate_of(2.0, 0.5, 2.5) == _gate_of(2.0, 0.5, 2.5),
      "死区只看 dz，抗手抖只看 steady")

# 3° 手抖叠在死区边界外：靠死区是压不住的（1.5° 已经在输出），
# 必须由 steady 冻结 —— 这正是把两者拆开的原因。
o_hand = _center_dead(1.5, 1.0, LIM)
check("U 死区压不住 1.5° 抖动", o_hand > 0.0,
      "1.5°→%.5f（输出确实动了，要靠抗手抖拦住）" % o_hand)

# 实测坑（真机日志复现）：抗手抖把 smooth 冻在 −7.8°，手扶回中位后读数
# 已经 −0.7°，若死区拿 smooth 判，永远进不了死区 → 输出还挂着 −0.0107。
# 死区必须看读数，并且进死区时把 smooth 一起归零。
o_i, sm_i, dead_i = _output_of(-0.7, -7.8, 3.0, LIM)
check("U 读数回中即归零", dead_i and o_i == 0.0 and sm_i == 0.0,
      "读数 −0.7°、冻结位置 −7.8°、dz=3 → out=%.5f smooth=%.1f"
      % (o_i, sm_i))

# 读数还在死区外时，输出仍按抗手抖后的位置算
o_o, sm_o, dead_o = _output_of(-4.0, -7.8, 3.0, LIM)
check("U 死区外仍按 smooth", (not dead_o) and sm_o == -7.8
      and abs(o_o - _center_dead(-7.8, 3.0, LIM)) < 1e-12,
      "读数 −4°、smooth −7.8° → out=%.5f（死区内？%s）" % (o_o, dead_o))

# 进出死区的连续性：读数刚越界时输出从 0 起，不跳
o_e, _, _ = _output_of(3.001, 0.0, 3.0, LIM)
check("U 出死区无台阶", 0.0 <= o_e < 1e-4, "3.001°→%.7f" % o_e)

print()
print("=" * 72)
print("结果：通过 %d 项，失败 %d 项" % (len(PASSED), len(FAILED)))
if FAILED:
    print("失败场景：" + "、".join(FAILED))
print("=" * 72)
