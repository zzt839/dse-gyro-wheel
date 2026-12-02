"""板机 → vJoy Y/Z 轴联调（不需要手柄）。

用途：怀疑「踩了 R2，游戏里没反应」时先跑这个 —— 它绕开手柄，直接把
一组合成值写进 vJoy。写入被接受（SetAxis 返回 TRUE）且轴值为期望值，
说明虚拟轴这边没问题，问题在 HID 采集或游戏自己的轴绑定上。

注：本机这版 vJoy（jshafer817 fork）不导出 GetAxis，读不回来，所以
显示的「写入」是 DLL 接受后的实际值；要肉眼看，请开着 vJoy Monitor。

    py _pedal_diag.py            # 用设备 1
    py _pedal_diag.py 2          # 指定设备号
"""
from __future__ import annotations

import sys

import vjoy_out

LADDER = [0.0, 0.25, 0.5, 0.75, 1.0]


def main() -> int:
    dev = int(sys.argv[1]) if len(sys.argv) > 1 else 1
    ok, msg = vjoy_out.probe(dev)
    print(("[OK] " if ok else "[不可用] ") + msg)
    if not ok:
        return 1

    out = vjoy_out.VJoyOutput(dev)
    print("设备 %d 已占用 | 轴启用：%s" % (dev, out.axis_enabled))
    bad = 0
    try:
        for name, key, setter in (
                ("Y / 油门(R2)", "y", out.set_throttle),
                ("Z / 刹车(L2)", "z", out.set_brake)):
            lo, hi = out._rng[key]
            print("\n%s  量程 %d..%d" % (name, lo, hi))
            for norm in LADDER:
                setter(norm)
                got = out.axis_value[key]
                want = int(round(lo + norm * (hi - lo)))
                if out._set_fail[key]:
                    flag = "写入被拒（轴未启用）"
                    bad += 1
                elif abs(got - want) <= 2:
                    flag = "OK"
                else:
                    flag = "值不符"
                    bad += 1
                print("  写 %5.2f → 期望 %6d  vJoy 实际 %6d  %s"
                      % (norm, want, got, flag))
            setter(0.0)
        print("\n最终归零：Y=%d  Z=%d（松手状态，游戏里应显示 0）"
              % (out.axis_value["y"], out.axis_value["z"]))
    finally:
        out.close()

    if bad:
        print("\n有 %d 处异常：检查 vJoyConf 是否启用了 Y、Z 轴后点 Apply。"
              % bad)
    else:
        print("\nvJoy 的 Y/Z 轴工作正常 —— 问题在采集侧（板机开关）"
              "或游戏自己的轴绑定上。")
    return 0 if not bad else 2


if __name__ == "__main__":
    raise SystemExit(main())
