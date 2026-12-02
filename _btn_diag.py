"""按键自检：按手柄上的键，实时打印按键位图变化。

用途：触摸板下压（或 PS、静音）如果没反应，跑这个脚本按一下，
就能分清是「手柄没送到」「解析位错了」还是「鼠标注入没生效」。

用法：
    py _btn_diag.py            # 一直跑到 Ctrl+C
    py _btn_diag.py 20         # 跑 20 秒

每帧对比三个按键字节，只在变化时打印，所以不会刷屏。
"""
from __future__ import annotations

import sys
import time

import dse_hid

# 低 4 位不是 4 个独立开关，而是一个「方向值」：8 = 松开，
# 0..7 依次是 上、右上、右、右下、下、左下、左、左上。
DPAD = ["上", "右上", "右", "右下", "下", "左下", "左", "左上"]

NAMES = [
    (0x0010, "□ 方块"), (0x0020, "× 叉"),
    (0x0040, "○ 圆圈"), (0x0080, "△ 三角"),
    (0x0100, "L1"), (0x0200, "R1"),
    (0x0400, "L2(数字)"), (0x0800, "R2(数字)"),
    (0x1000, "Create"), (0x2000, "Options"),
    (0x4000, "L3"), (0x8000, "R3"),
    (0x010000, "PS"), (0x020000, "触摸板下压"), (0x040000, "静音"),
]


def names(bits: int) -> str:
    got = [n for b, n in NAMES if bits & b]
    d = bits & 0x0F
    if d < 8:
        got.insert(0, "十字 " + DPAD[d])
    return " + ".join(got) if got else "无"


def main() -> int:
    secs = float(sys.argv[1]) if len(sys.argv) > 1 else 0.0
    ds = dse_hid.open_first()
    print("设备：", ds.info)
    print("按手柄上的键看下面的输出；触摸板下压应显示「触摸板下压」。")
    print("Ctrl+C 结束。\n")

    prev = None
    frames = 0
    t0 = time.time()
    try:
        while True:
            if secs and time.time() - t0 >= secs:
                break
            st = ds.read(timeout=0.1)
            if st is None:
                continue
            frames += 1
            if st.buttons == prev:
                continue
            prev = st.buttons
            print("%6.2fs  buttons=0x%06X  %s   [触摸板键=%s]"
                  % (time.time() - t0, st.buttons, names(st.buttons),
                     "按下" if st.touchpad_click else "松开"))
            # 顺便把触摸点也打出来：按下时能看出触点是否还在
            print("         触摸 %s  id=%d  x=%d y=%d"
                  % ("有手指" if st.touch_active else "离开",
                     st.touch_id, st.touch_x, st.touch_y))
    except KeyboardInterrupt:
        print("\n已中断。")
    finally:
        ds.close()
    print("共 %d 帧。" % frames)
    return 0


if __name__ == "__main__":
    sys.exit(main())
