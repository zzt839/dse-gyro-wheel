"""触摸板自检：手指按在板上滑动，看坐标是否跟着变。

    py _touch_diag.py

预期：手指离开时两个触点都显示「无」；按下触摸板时 click 变 1。
坐标范围 0..1919 / 0..1079（触摸板物理分辨率）。
"""
from __future__ import annotations

import time

import dse_hid


def main() -> int:
    devs = dse_hid.list_dualsense()
    if not devs:
        print("没有找到手柄（用 USB 连接）")
        return 1
    ds = dse_hid.open_first()
    print("设备:", ds.info)
    print("请把手指放在触摸板上滑动，并按下触摸板试试（10 秒）\n")
    print("  时间   触点0                 触点1          click  原始 33..40")
    print("  " + "-" * 74)
    t0 = time.time()
    last_t = 0.0
    try:
        while time.time() - t0 < 10:
            raw = ds.read_raw()
            if not raw:
                continue
            st = dse_hid.DualSense.parse(raw)
            if st is None:
                continue
            now = time.time() - t0
            if now - last_t < 0.2:
                continue
            last_t = now
            off = 1 if raw[0] == 0x31 else 0
            seg = raw[off:off + 41]
            hexs = " ".join("%02x" % b for b in seg[33:41]) if len(seg) >= 41 else "—"
            p0 = ("id%-3d %4d,%4d" % (st.touch_id, st.touch_x, st.touch_y)
                  if st.touch_active else "无                ")
            p1 = ("%4d,%4d" % (st.touch2_x, st.touch2_y)
                  if st.touch2_active else "无      ")
            print("  %5.1fs %s  %s  %d      %s"
                  % (now, p0, p1, 1 if st.touchpad_click else 0, hexs))
    finally:
        ds.close()
    print("\n坐标一直不动：把上面「原始 33..40」那一列发我，"
          "能直接看出报告偏移对不对。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
