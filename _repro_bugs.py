"""复现用户报告的 bug（修复后回归验证）：
  1) 标定后读数不对（只标 0° + +90° 两点，README 说应能正常工作）
  2) 莫名其妙加一圈（标定零位前 raw 已累积 / 标 +90 时多转了整圈 /
     ±180 重力角跳变 / 坏帧尖峰）
用合成数据，无硬件依赖。

修复后的正确行为：
  显示角 = (raw − raw_zero) × (90/Δraw)，纯积分、带符号、无重力角参与。
"""
import math
import random

from app import Steering, GYRO_SCALE, _cross, _norm, _dot

TRUE_AXIS = _norm((0.15, 1.0, -0.12))
G0 = _norm((-0.20, 0.46, -0.86))


def grav(deg):
    th = math.radians(deg)
    c, s = math.cos(th), math.sin(th)
    cg = _cross(TRUE_AXIS, G0)
    nd = _dot(TRUE_AXIS, G0)
    return tuple(G0[i] * c + cg[i] * s + TRUE_AXIS[i] * nd * (1 - c)
                 for i in range(3))


def feed(e, deg, rate, t, noise=40, gyro_noise=0, extra=0.0):
    g = grav(deg)
    a = [int(8192 * g[i] + random.gauss(0, noise)) for i in range(3)]
    w = [int(rate * GYRO_SCALE * TRUE_AXIS[i] + extra
             + random.gauss(0, gyro_noise))
         for i in range(3)]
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


def bias(e, t, n=140):
    for _ in range(n):
        t = feed(e, 0, 0.0, t)
    return t


print("=" * 70)
print("场景 A：只标 0° + +90° 两点（README 第 16 行声称可正常工作）")
print("=" * 70)
random.seed(7)
e = Steering()
e.set_weights(0.2, 1.0, 0.2)          # 默认权重，与真轴略有偏差
t = bias(e, 0.0)
e.mark_zero()
t = goto(e, t, 0, 90)
e.mark_plus90()
print("  scale       = %+0.4f（带符号）" % e.scale)
t = goto(e, t, 90, 0)
mx = 0.0
cur = 0.0
for tgt in (90, 180, 270, 0, -90, -180, 0):
    t = goto(e, t, cur, tgt)
    cur = tgt
    err = abs(e.angle() - tgt)
    mx = max(mx, err)
    print("  目标 %+4d°  实测 %+9.2f°  误差 %7.2f°  turns=%d"
          % (tgt, e.angle(), err, e.turns))
print("  >>> 场景 A 最大误差: %.2f°\n" % mx)


print("=" * 70)
print("场景 B：标定 0° 前先转整圈（raw 已累积 360 的倍数）")
print("       旧版此处 turns 被顶成 ±1，读数凭空 +360°")
print("=" * 70)
for pre in (0, 360, 720, -360):
    random.seed(11)
    e = Steering()
    e.set_weights(*TRUE_AXIS)
    t = bias(e, 0.0)
    if pre:
        t = goto(e, t, 0, pre, hold=50)
        t = goto(e, t, pre, 0, hold=50)   # 回到 0° 物理位置再标零
    e.mark_zero()
    t = goto(e, t, 0, 90)
    e.mark_plus90()
    t = goto(e, t, 90, 0, hold=400)
    print("  标定前累计 raw=%+8.2f  回到 0° 后读数=%+9.2f°  turns=%+d"
          % (e.raw_zero, e.angle(), e.turns))

print()
print("=" * 70)
print("场景 B2：标 +90° 时手滑多转了一整圈（Δraw = 450 而不是 90）")
print("       新行为：量程比例被拒绝（防错误齿轮比），span_overshoot 提醒")
print("=" * 70)
random.seed(13)
e = Steering()
e.set_weights(0.2, 1.0, 0.2)
t = bias(e, 0.0)
e.mark_zero()
t = goto(e, t, 0, 450)                 # 一圈 + 90°
e.mark_plus90()
print("  scale = %+0.4f（应保持 1.0 未更新）  spans_ok = %d（应 0）"
      % (e.scale, e.valid_spans))
print("  span_overshoot = %s（应 True）" % e.span_overshoot)
t = goto(e, t, 450, 450, hold=300)
print("  停在标记点读数 = %+.2f°（≈ 物理角 428，未产生 4.7× 错误齿轮比）"
      % e.angle())
t = goto(e, t, 450, 0, hold=300)
print("  回到 0° 读数 = %+.2f°（应 ≈ 0）\n" % e.angle())


print("=" * 70)
print("场景 C：多圈往返，看圈数是否稳定（真轴 + 三点标定）")
print("=" * 70)
random.seed(3)
e = Steering()
e.set_weights(*TRUE_AXIS)
t = bias(e, 0.0)
e.mark_zero()
t = goto(e, t, 0, 90)
e.mark_plus90()
t = goto(e, t, 90, 0)
t = goto(e, t, 0, -90)
e.mark_minus90()
t = goto(e, t, -90, 0)
mx = 0.0
cur = 0.0
for tgt in (90, 270, 450, 720, 450, 0, -270, -450, 0):
    t = goto(e, t, cur, tgt)
    cur = tgt
    err = abs(e.angle() - tgt)
    mx = max(mx, err)
    print("  目标 %+5d°  实测 %+9.2f°  误差 %6.2f°  turns=%+d"
          % (tgt, e.angle(), err, e.turns))
print("  >>> 场景 C 最大误差: %.2f°\n" % mx)


print("=" * 70)
print("场景 D：转轴权重与真实轴反向（旧版 abs(scale) 丢符号导致发散）")
print("=" * 70)
random.seed(5)
e = Steering()
e.set_weights(*(-TRUE_AXIS[0], -TRUE_AXIS[1], -TRUE_AXIS[2]))
t = bias(e, 0.0)
e.mark_zero()
t = goto(e, t, 0, 90)
e.mark_plus90()
t = goto(e, t, 90, 0)                  # 先回 0°，再开始扫描
print("  scale = %+0.4f（应为负）" % e.scale)
mx = 0.0
cur = 0.0
for tgt in (90, 270, 0, -90, -270, 0):
    t = goto(e, t, cur, tgt)
    cur = tgt
    err = abs(e.angle() - tgt)
    mx = max(mx, err)
    print("  目标 %+5d°  实测 %+9.2f°  误差 %6.2f°  turns=%+d"
          % (tgt, e.angle(), err, e.turns))
print("  >>> 场景 D 最大误差: %.2f°\n" % mx)


print("=" * 70)
print("场景 E：单帧坏数据（USB 毛刺，角速度 100000°/s 一帧）")
print("=" * 70)
random.seed(9)
e = Steering()
e.set_weights(*TRUE_AXIS)
t = bias(e, 0.0)
e.mark_zero()
t = goto(e, t, 0, 90)
e.mark_plus90()
t = goto(e, t, 90, 0, hold=100)
before = e.angle()
# 注入一帧角速度 100000°/s（约 102400000 LSB）
t = feed(e, 0, 100000.0, t)
t = feed(e, 0, 0.0, t)
for _ in range(100):
    t = feed(e, 0, 0.0, t)
after = e.angle()
print("  注入前 %+.2f°  注入后 %+.2f°  跳变 %+.2f°（应 ≈ 0）"
      % (before, after, after - before))


print("=" * 70)
print("场景 F：程序启动时手柄正在被挥动（零偏被运动污染的复现）")
print("       旧版把运动记成零偏 → 之后角度恒速虚涨（实测 +70°/s）")
print("=" * 70)
random.seed(21)
e = Steering()
e.set_weights(*TRUE_AXIS)
t = 0.0
# 前 200 帧持续运动 300°/s（旧版会在第 120 帧完成「污染校准」）
for i in range(200):
    t = feed(e, 30.0 * math.sin(i * 0.05), 300.0, t)
print("  运动中完成校准? %s（应为 False —— 运动帧被跳过）" % e.calibrated)
# 拿稳 0.5 秒 → 应完成校准
for _ in range(500):
    t = feed(e, 0, 0.0, t)
print("  静止后完成校准? %s（应为 True）" % e.calibrated)
# 静止 2 秒，角度必须保持 ≈ 0（旧版此处会虚涨）
e.mark_zero()
for _ in range(2000):
    t = feed(e, 0, 0.0, t)
print("  静止 2 秒后角度 = %+.4f°（应 ≈ 0；旧版约 +140°）" % e.angle())
print("  rate = %+.4f°/s（应 ≈ 0）" % e.rate)

print()
print("=" * 70)
print("场景 G：旧配置脏 scale（64.15 / -68）加载防护")
print("=" * 70)
from app import SCALE_MIN, SCALE_MAX
for bad in (64.15, -68.0, 0.0, 1.05, -1.0):
    ok = SCALE_MIN <= abs(bad) <= SCALE_MAX
    print("  scale=%+7.2f → %s" % (bad, "接受" if ok else "拒绝，回退 1.0"))


print("=" * 70)
print("场景 H：零偏在运行中漂移（真机实测 0.12~0.15°/s，36 秒漂 5.9°）")
print("       标定后陀螺零偏变化 +10 LSB（≈0.6°/s），静置 60 秒")
print("=" * 70)
random.seed(31)
e = Steering()
e.set_weights(0.2, 1.0, 0.2)
t = bias(e, 0.0)                       # 校准期间零偏正常
e.mark_zero()
d0 = e.angle()
t_end = t + 60.0
still_seen = 0
while t < t_end:
    t = feed(e, 0, 0.0, t, extra=10.0)  # 静置，但零偏已漂 +10 LSB
    if e.still:
        still_seen += 1
drift = e.angle() - d0
print("  静置 60 秒漂移 = %+.3f°（旧版约 %+.1f°，应 ≈ 0）"
      % (drift, -60 * 10 / GYRO_SCALE * abs(e.scale)))
print("  判定静止的帧数 = %d / %d" % (still_seen, int(60 / 0.001)))
print("  零偏估计 = (%+.2f, %+.2f, %+.2f) LSB（应接近 +10）"
      % tuple(e._bias))
print("  → %s" % ("通过" if abs(drift) < 0.3 else "失败"))

print()
print("=" * 70)
print("场景 I：零偏漂移期间转动，读数仍须准确（零偏跟踪是否跟上）")
print("=" * 70)
# 先走一遍正常标定：scale 会把转轴夹角 cosβ(≈0.9475) 吸收掉，
# 否则拿未标定的 raw 去比物理角，天然少 5%（那是压缩，不是 bug）
t = goto(e, t, 0, 90, hold=400, extra=10.0)
e.mark_plus90()
print("  标定 +90° 后 scale = %+.4f（≈1/cosβ）" % e.scale)
t = goto(e, t, 90, 0, hold=400, extra=10.0)
print("  回到 0° 读数 = %+.2f°（应 ≈ 0）" % e.angle())
t = goto(e, t, 0, 90, hold=400, extra=10.0)
print("  再转到 +90° 读数 = %+.2f°（应 ≈ 90）" % e.angle())
t = goto(e, t, 90, -90, hold=400, extra=10.0)
a_neg = e.angle()
print("  转到 -90° 读数 = %+.2f°（应 ≈ -90）" % a_neg)
print("  → %s" % ("通过" if abs(a_neg + 90.0) < 0.5 else "失败"))

print()
print("=" * 70)
print("场景 J：慢速真转动不能被静止判据吃掉（3°/s 转 20 秒 = 60°）")
print("=" * 70)
random.seed(33)
e2 = Steering()
e2.set_weights(0.2, 1.0, 0.2)
t2 = bias(e2, 0.0)
e2.mark_zero()
t2 = goto(e2, t2, 0, 90)               # 同样先标定量程
e2.mark_plus90()
t2 = goto(e2, t2, 90, 0, hold=200)
deg2 = 0.0
for _ in range(20000):
    deg2 += 0.003                     # 3°/s × 1 ms；姿态要跟着转，否则
    t2 = feed(e2, deg2, 3.0, t2)      # 重力不变，会被当成漂移
print("  3°/s 持续 20 秒读数 = %+.2f°（理论 60，且不能被冻结）" % e2.angle())
print("  still = %s（应为 False）" % e2.still)
print("  → %s" % ("通过" if abs(e2.angle() - 60.0) < 1.0 and not e2.still
                  else "失败"))

print()
print("=" * 70)
print("场景 K：低于判据的极慢转动（0.5°/s）行为 —— 会被静止锁冻结")
print("       这是设计取舍：判据 25 LSB ≈ 1.5°/s，比死区还慢，不影响驾驶")
print("=" * 70)
random.seed(35)
e3 = Steering()
e3.set_weights(0.2, 1.0, 0.2)
t3 = bias(e3, 0.0)
e3.mark_zero()
deg3 = 0.0
for _ in range(10000):
    deg3 += 0.0005
    t3 = feed(e3, deg3, 0.5, t3)
print("  0.5°/s 持续 10 秒读数 = %+.2f°（理论 5；被冻结则 ≈ 0）"
      % e3.angle())
print("  still = %s（应为 True）" % e3.still)


print()
print("=" * 70)
print("场景 L：用户在物理 100° 处按了「+90°」（手感估角偏差 10°）")
print("       重力测实际转角 → 量程当场就正确，不必再靠后续校正")
print("=" * 70)
random.seed(41)
e4 = Steering()
e4.set_weights(0.2, 1.0, 0.2)
t4 = bias(e4, 0.0)
e4.mark_zero()
t4 = goto(e4, t4, 0, 100, hold=600)      # 用户以为转了 90°，其实 100°
e4.mark_plus90()
print("  标定后 scale = %+.4f（正确值应 ≈ %+.4f）" % (e4.scale, 1 / 0.9506))
print("  重力测得实际转角 = %+.2f°（应 ≈ 100）" % (e4.theta_plus or 0.0))
print("  物理 100° 处读数 = %+.2f°（应 ≈ 100）" % e4.angle())
ok_cal = abs(e4.angle() - 100.0) < 3.0
t4 = goto(e4, t4, 100, 360, hold=5000)   # 转到 360° 停 5 秒 → 触发校正
s_mid = e4.angle()
print("  物理 360° 处读数 = %+.2f°（校正后应 ≈ 360），scale=%+.4f"
      % (s_mid, e4.scale))
print("  校正次数 = %d，最近残差 %.2f°" % (e4.ref_fixes, e4.ref_err))
t4 = goto(e4, t4, 360, 0, hold=800)
a0 = e4.angle()
print("  回到 0° 读数 = %+.2f°（应 ≈ 0）" % a0)
print("  → %s" % ("通过" if ok_cal and abs(s_mid - 360) < 3
                  and abs(a0) < 2 else "失败"))

print()
print("=" * 70)
print("场景 M：会话中零偏漂 8 LSB，来回转后回正 —— 参考校正应把零点拉回")
print("=" * 70)
random.seed(43)
e5 = Steering()
e5.set_weights(0.2, 1.0, 0.2)
t5 = bias(e5, 0.0)
e5.mark_zero()
for _ in range(2000):                    # 漂移出现后静置 2 秒
    t5 = feed(e5, 0, 0.0, t5, extra=8.0)
print("  静置 2 秒读数 = %+.2f°（旧版会一路爬升）" % e5.angle())
t5 = goto(e5, t5, 0, 180, hold=300, extra=8.0)
t5 = goto(e5, t5, 180, 0, hold=5000, extra=8.0)
print("  回正停稳后读数 = %+.2f°，校正次数 = %d"
      % (e5.angle(), e5.ref_fixes))
print("  → %s" % ("通过" if abs(e5.angle()) < 0.6 else "失败"))

print()
print("=" * 70)
print("场景 N：手扶着方向盘（大幅手抖 + 低频晃动 + 零偏慢漂）静置 60 秒")
print("       真实转角始终是 0°，读数不该慢慢爬走")
print("=" * 70)
random.seed(51)
e6 = Steering()
e6.set_weights(0.2, 1.0, 0.2)
t6 = bias(e6, 0.0)
e6.mark_zero()
vals = []
for i in range(60000):
    tt = i / 1000.0
    wob = (2.5 * math.sin(2 * math.pi * 1.4 * tt)
           + 1.2 * math.sin(2 * math.pi * 3.7 * tt + 1.0)
           + 0.8 * math.sin(2 * math.pi * 0.23 * tt))
    t6 = feed(e6, 0.0, wob, t6, gyro_noise=110, extra=6.0)
    if i % 100 == 0:
        vals.append(e6.angle())
p2p6 = max(vals) - min(vals)
print("  60 秒读数：末值 %+.2f°，波动峰峰值 %.2f°，still=%s"
      % (e6.angle(), p2p6, e6.still))
print("  → %s" % ("通过" if abs(e6.angle()) < 2.0 and p2p6 < 3.0 else "失败"))

print()
print("=" * 70)
print("场景 O：快速打到 180° 后松手，5 秒内读数必须站住")
print("=" * 70)
random.seed(57)
e7 = Steering()
e7.set_weights(0.2, 1.0, 0.2)
t7 = bias(e7, 0.0)
e7.mark_zero()
t7 = goto(e7, t7, 0, 180, speed=200, hold=20)
a_start = e7.angle()
vals7 = []
for _ in range(5000):
    t7 = feed(e7, 180, 0.0, t7, gyro_noise=80, extra=4.0)
    vals7.append(e7.angle())
a_end = e7.angle()
p2p7 = max(vals7) - min(vals7)
print("  松手瞬间 %+.2f° → 5 秒后 %+.2f°（漂移 %+.2f°），波动 %.2f°"
      % (a_start, a_end, a_end - a_start, p2p7))
print("  → %s" % ("通过" if abs(a_end - a_start) < 0.6 and p2p7 < 1.2 else "失败"))

print()
print("=" * 70)
print("场景 P：零偏被一次误学习打飞（实测 190 LSB ≈ 11.6°/s），静置能否自愈")
print("       旧版此后读数 3°/s 匀速爬 26 秒（84°），再也不收敛")
print("=" * 70)
random.seed(61)
e8 = Steering()
e8.set_weights(0.2, 1.0, 0.2)
t8 = bias(e8, 0.0)
e8.mark_zero()
e8._bias = [50.0, 150.0, 190.0]        # 复刻实测被污染后的零偏
vals8 = []
for i in range(60000):
    t8 = feed(e8, 0, 0.0, t8, gyro_noise=60)
    if i % 100 == 0:
        vals8.append(e8.angle())
print("  60 秒读数：末值 %+.2f°，最大偏离 %.2f°，零偏收敛到 (%.1f, %.1f, %.1f)"
      % (e8.angle(), max(abs(v) for v in vals8), *e8._bias))
print("  → %s" % ("通过" if abs(e8.angle()) < 2.0 and max(abs(v) for v in vals8) < 6.0
                  else "失败"))

print()
print("=" * 70)
print("场景 Q：恒定 3°/s 的零偏残差（旧版的典型故障），静置 40 秒")
print("       「窗口净转角」会把它当成慢转，只有重力能识破")
print("=" * 70)
random.seed(67)
e9 = Steering()
e9.set_weights(0.2, 1.0, 0.2)
t9 = bias(e9, 0.0)
e9.mark_zero()
for i in range(40000):
    t9 = feed(e9, 0, 0.0, t9, gyro_noise=60, extra=49.0)   # 49 LSB ≈ 3°/s
a9 = e9.angle()
b9 = e9._bias
print("  40 秒后读数 = %+.2f°（旧版会爬 120°），零偏已学到 (%.1f, %.1f, %.1f)"
      % (a9, b9[0], b9[1], b9[2]))
print("  → %s" % ("通过" if abs(a9) < 3.0 else "失败"))
