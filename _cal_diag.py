# -*- coding: utf-8 -*-
"""标定链路诊断：还原「标 0° → 转 +90° → 标 +90°」并检查各点读数。"""
import importlib.util
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))


def load():
    spec = importlib.util.spec_from_file_location("m", os.path.join(HERE, "app.py"))
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def rot(v, axis, deg):
    """绕 axis 旋转 deg 度（右手定则）。"""
    th = math.radians(deg)
    c, s = math.cos(th), math.sin(th)
    ax = axis
    dot = v[0] * ax[0] + v[1] * ax[1] + v[2] * ax[2]
    cr = (ax[1] * v[2] - ax[2] * v[1],
          ax[2] * v[0] - ax[0] * v[2],
          ax[0] * v[1] - ax[1] * v[0])
    return tuple(v[i] * c + cr[i] * s + ax[i] * dot * (1 - c) for i in range(3))


class Rig:
    """真实物理：手柄绕固定轴转，给出陀螺与加速度原始值。"""

    def __init__(self, m, axis=(0.2, 1.0, 0.2), bias=(3.0, -5.0, 2.0)):
        n = math.sqrt(sum(a * a for a in axis))
        self.axis = tuple(a / n for a in axis)
        self.bias = bias
        self.m = m
        self.g0 = (0.0, 0.0, 1.0)     # 标定姿态下的重力（机体系，单位向量）
        self.phi = 0.0                # 物理转角（度）
        self.t = 0.0
        self.rate = 0.0               # 指令角速度 °/s

    def frame(self, dt):
        self.phi += self.rate * dt
        self.t += dt
        # 机体转 +φ ⇒ 重力在机体系里转 -φ
        g = rot(self.g0, self.axis, -self.phi)
        acc = tuple(v * self.m.ACCEL_SCALE for v in g)
        gy = tuple(self.axis[i] * self.rate * self.m.GYRO_SCALE + self.bias[i]
                   for i in range(3))
        return gy + acc + (self.t,)


def ramp(rig, eng, target, speed=180.0, hz=1000.0):
    """按给定速度转到 target 度，返回最后一帧。"""
    dt = 1.0 / hz
    while True:
        d = target - rig.phi
        if abs(d) <= speed * dt:
            rig.rate = d / dt
            eng.update(*rig.frame(dt))
            rig.rate = 0.0
            break
        rig.rate = speed if d > 0 else -speed
        eng.update(*rig.frame(dt))
    return eng


def hold(rig, eng, sec, hz=1000.0):
    rig.rate = 0.0
    for _ in range(int(sec * hz)):
        eng.update(*rig.frame(1.0 / hz))


def main():
    m = load()
    rig = Rig(m)
    eng = m.Steering()
    eng.set_weights(0.2, 1.0, 0.2)

    hold(rig, eng, 0.5)
    print("零偏校准: calibrated=%s bias=%s" % (eng.calibrated,
                                            [round(x, 2) for x in eng._bias]))
    eng.mark_zero()
    print("标 0°: g_ref=%s u=%s v=%s" % (
        None if eng.g_ref is None else tuple(round(x, 3) for x in eng.g_ref),
        None if eng._u is None else tuple(round(x, 3) for x in eng._u),
        None if eng._v is None else tuple(round(x, 3) for x in eng._v)))
    if eng._u is None:
        print("!! 转角平面没建起来，后面全是纯积分")
        return

    ramp(rig, eng, 90.0)
    hold(rig, eng, 0.4)
    print("到 +90°: 读数 %.2f  重力角 %s  raw %.2f" % (
        eng.angle(), "None" if eng.theta_grav is None else "%.2f" % eng.theta_grav,
        eng.raw))

    eng.mark_plus90()
    print("标 +90°: theta_plus=%.2f  scale=%.4f  spans_ok=%d  overshoot=%s  axis=%s"
          % (eng.theta_plus, eng.scale, eng.valid_spans, eng.span_overshoot,
             None if eng._motion_axis() is None
             else tuple(round(x, 3) for x in eng._motion_axis())))
    print("           标定后立刻读数 %.2f（应仍为 90）" % eng.angle())

    print()
    print("  目标   读数    误差   重力角   scale")
    for target in (0, -90, 90, 180, 270, 360, 450, 0, -450, 0):
        ramp(rig, eng, float(target))
        hold(rig, eng, 0.4)
        tg = eng.theta_grav
        print("%6.0f %8.2f %+7.2f %8s %7.4f"
              % (target, eng.angle(),
                 eng.angle() - target,
                 "None" if tg is None else "%.2f" % tg,
                 eng.scale))


if __name__ == "__main__":
    main()
