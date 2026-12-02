"""
vjoy_out.py —— 把转向输出到 vJoy 虚拟游戏控制器（方向盘模式）

为什么用 vJoy
-------------
Windows 没有用户态 API 能凭空造一个 HID 设备。要让系统枚举出"方向盘"
而不是"手柄摇杆"，必须有一个内核驱动创建虚拟 HID 设备。

vJoy 是现成的、已签名、社区通用的方案：它创建真正的 HID 游戏控制器，
带独立轴（X/Y/Z/Rx/Ry/Rz/滑块）、最高 128 键，DirectInput 正常枚举，
范围可配（默认 0..32767）。赛车模拟器把它当方向盘用的前提就满足了。

做不到的部分（不要再绕）
------------------------
* 物理 VID/PID 不是罗技 `046D:C24F`，设备管理器里显示的是 "vJoy Device"
* 没有力反馈（vJoy 不支持 FFB）
* 罗技 Profiler / Logitech SDK 不会认它
要真伪装成 G29，只能自己写内核态虚拟 HID 驱动 + 测试签名，另说。

轴布局（对齐常见方向盘）
------------------------
    X  = 转向（正中 16383）
    Y  = 油门（R2）
    Z  = 刹车（L2）

重要：probe() 是只读的
----------------------
vJoy 一个设备同一时刻只能被一个"客户端"占用。若 probe() 也去 Acquire 再
Relinquish，会把正在工作的采集线程手里的设备释放掉。所以探测只查状态、
不碰占用标志。
"""
from __future__ import annotations

import ctypes
import ctypes.wintypes as wt
import os
from dataclasses import dataclass

# HID_USAGES
HID_USAGE_X = 0x30
HID_USAGE_Y = 0x31
HID_USAGE_Z = 0x32
HID_USAGE_RX = 0x33
HID_USAGE_RY = 0x34
HID_USAGE_RZ = 0x35

# 本程序用到的三个轴：X 转向，Y 油门(R2)，Z 刹车(L2)
_AXES = {"x": HID_USAGE_X, "y": HID_USAGE_Y, "z": HID_USAGE_Z}

# VjdStat
VJD_STAT_OWN = 0        # 已被本进程占用
VJD_STAT_FREE = 1       # 空闲可用
VJD_STAT_BUSY = 2       # 被别的进程占用
VJD_STAT_MISS = 3       # 设备不存在（vJoyConf 里没启用）
VJD_STAT_UNKN = 4

_STAT_TEXT = {
    VJD_STAT_OWN: "已被本程序占用",
    VJD_STAT_FREE: "空闲可用",
    VJD_STAT_BUSY: "被其他程序占用",
    VJD_STAT_MISS: "设备未启用（请在 vJoyConf 中设置）",
    VJD_STAT_UNKN: "未知",
}


class VJoyError(RuntimeError):
    pass


@dataclass
class VJoyCaps:
    device_id: int
    present: bool
    status: int
    axis_min: int = 0
    axis_max: int = 32767


# ---------------------------------------------------------------- DLL 加载
def _dll_candidates() -> list[str]:
    """vJoy 的 DLL 可能在 System32（安装时勾选 SDK），也可能只在
    Program Files\\vJoy\\x64（默认行为）。两处都找，免得要求用户手工复制。"""
    out = ["vJoyInterface.dll", "vJoyInterface64.dll"]
    roots = []
    for env in ("ProgramFiles", "ProgramW6432", "ProgramFiles(x86)"):
        v = os.environ.get(env)
        if v:
            roots.append(v)
    roots += [r"C:\Program Files", r"C:\Program Files (x86)"]
    for root in dict.fromkeys(roots):
        for sub in (r"vJoy\x64", r"vJoy", r"vJoy\x86"):
            out.append(os.path.join(root, sub, "vJoyInterface.dll"))
    return out


def _load_dll():
    """加载并声明 vJoyInterface.dll 的函数原型。不占用设备。"""
    last = None
    dll = None
    path = ""
    for cand in _dll_candidates():
        try:
            dll = ctypes.WinDLL(cand)
            path = cand
            break
        except OSError as e:
            last = e
            dll = None
    if dll is None:
        hint = ""
        if os.path.exists(r"C:\Windows\System32\drivers\vjoy.sys"):
            hint = ("\n\n检测到 vJoy 驱动已安装，但缺少 vJoyInterface.dll。\n"
                    r"期望位置：C:\Program Files\vJoy\x64\vJoyInterface.dll")
        raise VJoyError(
            "找不到 vJoyInterface.dll —— vJoy 未正确安装。\n"
            "安装（需管理员）：https://github.com/jshafer817/vJoy/releases%s\n"
            "(原始错误: %s)" % (hint, last))

    dll.vJoyEnabled.restype = wt.BOOL
    dll.vJoyEnabled.argtypes = []
    dll.GetvJoyVersion.restype = wt.WORD
    dll.GetvJoyVersion.argtypes = []
    dll.GetVJDStatus.restype = ctypes.c_int
    dll.GetVJDStatus.argtypes = [wt.UINT]
    dll.AcquireVJD.restype = wt.BOOL
    dll.AcquireVJD.argtypes = [wt.UINT]
    dll.RelinquishVJD.restype = None
    dll.RelinquishVJD.argtypes = [wt.UINT]
    dll.ResetVJD.restype = wt.BOOL
    dll.ResetVJD.argtypes = [wt.UINT]
    dll.SetAxis.restype = wt.BOOL
    dll.SetAxis.argtypes = [wt.LONG, wt.UINT, ctypes.c_int]
    dll.GetVJDAxisMax.restype = wt.BOOL
    dll.GetVJDAxisMax.argtypes = [wt.UINT, ctypes.c_int, ctypes.POINTER(wt.ULONG)]
    dll.GetVJDAxisMin.restype = wt.BOOL
    dll.GetVJDAxisMin.argtypes = [wt.UINT, ctypes.c_int, ctypes.POINTER(wt.ULONG)]
    dll._dsh_path = path           # 便于诊断
    return dll


def _axis_range(dll, device_id: int,
                usage: int = HID_USAGE_X) -> tuple[int, int]:
    """取某个轴（HID usage）的量程。vJoyConf 里每个轴可以各配各的范围，
    所以不能只查 X 就套给 Y/Z。"""
    lo, hi = wt.ULONG(0), wt.ULONG(0)
    ok_lo = dll.GetVJDAxisMin(device_id, usage, ctypes.byref(lo))
    ok_hi = dll.GetVJDAxisMax(device_id, usage, ctypes.byref(hi))
    if ok_lo and ok_hi and hi.value > lo.value:
        return lo.value, hi.value
    return 0, 32767


def _axis_enabled(dll, device_id: int, usage: int) -> bool:
    """轴是否在 vJoyConf 里启用过。没启用的轴 SetAxis 会静默失败，
    表现出来就是「踩了板机游戏里没反应」，所以先问一次。"""
    hi = wt.ULONG(0)
    return bool(dll.GetVJDAxisMax(device_id, usage, ctypes.byref(hi)))


# ---------------------------------------------------------------- 只读探测
def probe(device_id: int = 1) -> tuple[bool, str]:
    """只读探测：不 Acquire、不 Relinquish，不会干扰正在运行的采集线程。"""
    try:
        dll = _load_dll()
    except VJoyError as e:
        return False, str(e).splitlines()[0]
    except Exception as e:
        return False, "vJoy 探测失败: %s" % e

    try:
        if not dll.vJoyEnabled():
            return False, ("vJoy 驱动未启用（检查服务 VJoy 是否运行、"
                           "装完后是否重启过）")
        ver = dll.GetvJoyVersion()
        status = dll.GetVJDStatus(device_id)
        if status == VJD_STAT_MISS:
            return False, ("vJoy 设备 ID %d 未启用，请在 vJoyConf 中启用 "
                           "Device %d 的 X/Y/Z 轴" % (device_id, device_id))
        if status == VJD_STAT_BUSY:
            return False, ("vJoy ID %d 被其他程序占用（关掉占用它的程序，"
                           "或改用其它 ID）" % device_id)
        lo, hi = _axis_range(dll, device_id)
        note = "" if status == VJD_STAT_FREE else "，当前由本程序占用"
        miss = [n.upper() for n in ("y", "z")
                if not _axis_enabled(dll, device_id, _AXES[n])]
        if miss:
            note += ("；未启用 %s 轴（板机映射需要，请在 vJoyConf 勾选）"
                     % "/".join(miss))
        return True, ("vJoy 就绪  v%d  ID=%d  轴量程 %d..%d%s"
                      % (ver, device_id, lo, hi, note))
    except Exception as e:
        return False, "vJoy 探测失败: %s" % e


# ---------------------------------------------------------------- 输出设备
class VJoyOutput:
    """占用一个 vJoy 设备并写轴。同一 ID 同一时刻只能被一个实例占用。"""

    def __init__(self, device_id: int = 1):
        self.device_id = device_id
        self._dll = _load_dll()
        self._acquired = False
        self._x_min, self._x_max = 0, 32767
        self.version = 0
        self.dll_path = getattr(self._dll, "_dsh_path", "")
        # 每轴单独的量程与启用状态（vJoyConf 里可以只开 X 不开 Y/Z）
        self._rng: dict[str, tuple[int, int]] = {}
        self.axis_enabled: dict[str, bool] = {}
        self._set_fail = {"x": 0, "y": 0, "z": 0}
        # 最后写成功的绝对值，供诊断脚本核对（这个版本的 vJoy 不导出
        # GetAxis，读不回来，只能自己记着）
        self.axis_value = {"x": 0, "y": 0, "z": 0}

        if not self._dll.vJoyEnabled():
            raise VJoyError(
                "vJoy 驱动未启用。请确认：\n"
                "  1) 已安装 vJoy 并以管理员运行过 vJoyConf\n"
                "  2) 服务 VJoy 正在运行（services.msc）\n"
                "  3) 装完后重启过电脑")

        self.version = self._dll.GetvJoyVersion()
        self.status = self._dll.GetVJDStatus(device_id)

        if self.status == VJD_STAT_MISS:
            raise VJoyError(
                "vJoy 设备 ID %d 未启用。\n"
                "请打开 vJoyConf，勾选 Device %d 并启用 X/Y/Z 轴后点 Apply。"
                % (device_id, device_id))
        if self.status == VJD_STAT_BUSY:
            raise VJoyError(
                "vJoy 设备 ID %d 已被其他程序占用。\n"
                "关掉占用它的程序，或改用别的 ID。" % device_id)

        if not self._dll.AcquireVJD(device_id):
            raise VJoyError("AcquireVJD(%d) 失败，设备无法占用。" % device_id)
        self._acquired = True

        for name, usage in _AXES.items():
            self._rng[name] = _axis_range(self._dll, device_id, usage)
            self.axis_enabled[name] = _axis_enabled(self._dll, device_id, usage)
        self._x_min, self._x_max = self._rng["x"]
        self._dll.ResetVJD(device_id)

    # -- 属性 -------------------------------------------------------------
    @property
    def center(self) -> int:
        return (self._x_min + self._x_max) // 2

    @property
    def pedal_ok(self) -> bool:
        """Y/Z 两个轴是否都启用（板机映射能否真正生效）。"""
        return bool(self.axis_enabled.get("y")) and bool(
            self.axis_enabled.get("z"))

    def caps(self) -> VJoyCaps:
        return VJoyCaps(device_id=self.device_id, present=True,
                        status=self.status, axis_min=self._x_min,
                        axis_max=self._x_max)

    # -- 输出 -------------------------------------------------------------
    def set_axis(self, usage: int, value: int) -> None:
        if not self._acquired:
            return
        v = max(self._x_min, min(self._x_max, int(value)))
        self._dll.SetAxis(v, self.device_id, usage)
        for name, us in _AXES.items():
            if us == usage:
                self.axis_value[name] = v
                break

    def _write_norm(self, name: str, norm: float) -> None:
        """归一化 0..1 写到指定轴，量程按该轴自己的 min/max 折算。"""
        if not self._acquired:
            return
        usage = _AXES[name]
        lo, hi = self._rng.get(name, (0, 32767))
        norm = max(0.0, min(1.0, norm))
        v = int(round(lo + norm * (hi - lo)))
        if not self._dll.SetAxis(v, self.device_id, usage):
            # 连续失败说明轴确实没启用：记下来，界面据此提示去 vJoyConf 勾选。
            # 只数 3 次，避免每帧都进这个分支。
            if self._set_fail[name] < 3:
                self._set_fail[name] += 1
                if self._set_fail[name] >= 3:
                    self.axis_enabled[name] = False
            return
        self.axis_value[name] = v

    def set_steering(self, norm: float) -> None:
        """norm ∈ [-1, 1] -> 轴量程内的绝对值。"""
        norm = max(-1.0, min(1.0, norm))
        mid = self.center
        span = (self._x_max - mid) if norm >= 0 else (mid - self._x_min)
        self.set_axis(HID_USAGE_X, int(round(mid + norm * span)))

    def set_throttle(self, norm: float) -> None:
        """R2 → Y 轴。norm ∈ [0, 1]，0 = 松开。"""
        self._write_norm("y", norm)

    def set_brake(self, norm: float) -> None:
        """L2 → Z 轴。norm ∈ [0, 1]，0 = 松开。"""
        self._write_norm("z", norm)

    def center_all(self) -> None:
        if self._acquired:
            self._dll.ResetVJD(self.device_id)

    def close(self) -> None:
        if self._dll is not None and self._acquired:
            try:
                self._dll.ResetVJD(self.device_id)
                self._dll.RelinquishVJD(self.device_id)
            except Exception:
                pass
            self._acquired = False

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


if __name__ == "__main__":
    ok, msg = probe(1)
    print(("[OK] " if ok else "[不可用] ") + msg)
    if not ok:
        raise SystemExit(1)
    print("（探测是只读的，不会占用设备；如需写入请用 VJoyOutput）")
