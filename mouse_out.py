"""鼠标输出层：把 DualSense 触摸板变成系统鼠标（SendInput）。

为什么用「相对位移」而不是绝对映射
----------------------------------
触摸板是 1920x1080 的电容板。绝对映射等于把这块小板拉伸到整个屏幕：
手指轻轻一碰，光标就跳到对应位置，稍微一动就横跨半屏 —— 笔记本触摸板
不是这么用的，桌面会完全没法操作。所以走相对位移：手指移动多少单位，
光标按倍率移动多少像素，和 Windows 精密触摸板一个逻辑。

按键
----
按下触摸板（物理下压，不是轻触）= 鼠标左键按下，松开 = 抬起。
做成「按下/抬起」而不是「单击一次」，是为了还能拖拽（按住触摸板拖动
窗口、选中文字都靠它）。
"""
from __future__ import annotations

import ctypes
import ctypes.wintypes as wt
import math

INPUT_MOUSE = 0
MOUSEEVENTF_MOVE = 0x0001
MOUSEEVENTF_LEFTDOWN = 0x0002
MOUSEEVENTF_LEFTUP = 0x0004

# 手指不动时触摸点坐标仍有 ±1 的抖动，直接按 delta 送出去光标会颤。
# 12 ms 低通：抖动是正负交替的，会被摊平；真滑动是单向的，几乎不衰减。
TOUCH_TAU = 0.012


class _MOUSEINPUT(ctypes.Structure):
    _fields_ = [("dx", ctypes.c_long), ("dy", ctypes.c_long),
                ("mouseData", ctypes.c_ulong), ("dwFlags", ctypes.c_ulong),
                ("time", ctypes.c_ulong), ("dwExtraInfo", ctypes.c_size_t)]


class _KEYBDINPUT(ctypes.Structure):
    _fields_ = [("wVk", wt.WORD), ("wScan", wt.WORD), ("dwFlags", ctypes.c_ulong),
                ("time", ctypes.c_ulong), ("dwExtraInfo", ctypes.c_size_t)]


class _HARDWAREINPUT(ctypes.Structure):
    _fields_ = [("uMsg", ctypes.c_ulong), ("wParamL", wt.WORD),
                ("wParamH", wt.WORD)]


class _INPUTUNION(ctypes.Union):
    _fields_ = [("mi", _MOUSEINPUT), ("ki", _KEYBDINPUT),
                ("hi", _HARDWAREINPUT)]


class _INPUT(ctypes.Structure):
    _fields_ = [("type", ctypes.c_ulong), ("u", _INPUTUNION)]


def _load_user32():
    try:
        u = ctypes.WinDLL("user32", use_last_error=True)
        u.SendInput.restype = wt.UINT
        u.SendInput.argtypes = [wt.UINT, ctypes.c_void_p, ctypes.c_int]
        return u
    except Exception:
        return None


_USER32 = _load_user32()


class MouseOut:
    """把触摸板帧喂进来，内部负责位移累计与左键状态。"""

    def __init__(self, user32=None):
        self._user32 = user32 if user32 is not None else _USER32
        self.ok = self._user32 is not None
        self._last = None          # (tracking id, x, y)
        self._fdx = 0.0            # 低通后的单帧位移（触摸板单位）
        self._fdy = 0.0
        self._accx = 0.0           # 不足 1 px 的余量，攒够了再发
        self._accy = 0.0
        self._down = False
        self.sent_moves = 0
        self.sent_clicks = 0

    # -- 底层 -----------------------------------------------------------
    def _send(self, flags: int, dx: int = 0, dy: int = 0) -> None:
        if not self.ok:
            return
        inp = _INPUT()
        inp.type = INPUT_MOUSE
        inp.u.mi = _MOUSEINPUT(int(dx), int(dy), 0, flags, 0, 0)
        self._user32.SendInput(1, ctypes.byref(inp), ctypes.sizeof(_INPUT))

    def move_by(self, dx: int, dy: int) -> None:
        if dx or dy:
            self._send(MOUSEEVENTF_MOVE, dx, dy)
            self.sent_moves += 1

    def press(self) -> None:
        if not self._down:
            self._down = True
            self._send(MOUSEEVENTF_LEFTDOWN)
            self.sent_clicks += 1

    def release(self) -> None:
        """松键。关闭开关、程序退出时必须调 —— 否则会留下一个「按住的左键」，
        之后在桌面上点哪儿都变成拖拽。"""
        if self._down:
            self._down = False
            self._send(MOUSEEVENTF_LEFTUP)

    def reset(self) -> None:
        self._last = None
        self._fdx = self._fdy = 0.0
        self._accx = self._accy = 0.0

    @property
    def down(self) -> bool:
        return self._down

    # -- 主入口 ---------------------------------------------------------
    def feed(self, st, dt: float, gain: float = 1.5) -> None:
        """喂一帧 InputState。gain 越大光标跑得越快。"""
        # 1) 左键：跟随触摸板物理按压的边沿，只发变化沿
        click = bool(getattr(st, "touchpad_click", False))
        if click and not self._down:
            self.press()
        elif not click and self._down:
            self.release()

        # 2) 位移：只跟主触点，且必须是同一根手指（tracking id 不变）
        if not getattr(st, "touch_active", False):
            self._last = None
            self._fdx = self._fdy = 0.0
            return

        tid = getattr(st, "touch_id", 0)
        x = int(getattr(st, "touch_x", 0))
        y = int(getattr(st, "touch_y", 0))
        if self._last is None or tid != self._last[0]:
            # 手指刚落到板上：只记位置。不这么做的话，上一次抬手的旧坐标
            # 到这次的落点会算成一次巨大的位移，光标直接飞到屏幕边缘。
            self._last = (tid, x, y)
            self._fdx = self._fdy = 0.0
            return

        dx = x - self._last[1]
        dy = y - self._last[2]
        self._last = (tid, x, y)
        if dx == 0 and dy == 0:
            return

        k = (1.0 - math.exp(-dt / TOUCH_TAU)) if dt > 0.0 else 1.0
        self._fdx += (dx - self._fdx) * k
        self._fdy += (dy - self._fdy) * k

        self._accx += self._fdx * gain
        self._accy += self._fdy * gain
        mx = int(self._accx)
        my = int(self._accy)
        if mx or my:
            self._accx -= mx
            self._accy -= my
            self.move_by(mx, my)


if __name__ == "__main__":
    print("SendInput 可用:", MouseOut().ok)
