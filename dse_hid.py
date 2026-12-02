"""
DualSense / DualSense Edge 原始 HID 访问层（纯 ctypes，无需 hidapi）。

职责：
  * 通过注册表 DeviceClasses 枚举 HID 设备接口符号链接
  * 打开手柄的 vendor/gamepad 集合，开启传感器
  * 读取输入报告，解析摇杆 / 按键 / 陀螺仪 / 加速度计 / 电池

支持的报告：
  * USB  : report ID 0x01（64 字节）
  * 蓝牙 : report ID 0x31（78 字节，前 2 字节是 0x31 0x01，payload 同 USB 0x01）

参考 repo: https://github.com/nondebug/dualsense 与 DS5 HID 报告结构。
"""
from __future__ import annotations

import ctypes
import ctypes.wintypes as wt
import struct
import time
from dataclasses import dataclass, field
from typing import Optional

# ---------------------------------------------------------------- Win32 绑定
k32 = ctypes.WinDLL("kernel32", use_last_error=True)
hid = ctypes.WinDLL("hid", use_last_error=True)

k32.CreateFileW.restype = wt.HANDLE
k32.CreateFileW.argtypes = [wt.LPCWSTR, wt.DWORD, wt.DWORD, ctypes.c_void_p,
                            wt.DWORD, wt.DWORD, wt.HANDLE]
k32.ReadFile.restype = wt.BOOL
k32.ReadFile.argtypes = [wt.HANDLE, ctypes.c_void_p, wt.DWORD,
                         ctypes.POINTER(wt.DWORD), ctypes.c_void_p]
k32.CloseHandle.restype = wt.BOOL
k32.CloseHandle.argtypes = [wt.HANDLE]

hid.HidD_GetAttributes.restype = wt.BOOL
hid.HidD_GetAttributes.argtypes = [wt.HANDLE, ctypes.c_void_p]
hid.HidD_GetProductString.restype = wt.BOOL
hid.HidD_GetProductString.argtypes = [wt.HANDLE, ctypes.c_void_p, wt.ULONG]
hid.HidD_SetFeature.restype = wt.BOOL
hid.HidD_SetFeature.argtypes = [wt.HANDLE, ctypes.c_void_p, wt.ULONG]
hid.HidD_GetFeature.restype = wt.BOOL
hid.HidD_GetFeature.argtypes = [wt.HANDLE, ctypes.c_void_p, wt.ULONG]
hid.HidD_GetPreparsedData.restype = wt.BOOL
hid.HidD_GetPreparsedData.argtypes = [wt.HANDLE, ctypes.POINTER(ctypes.c_void_p)]
hid.HidD_FreePreparsedData.restype = wt.BOOL
hid.HidD_FreePreparsedData.argtypes = [ctypes.c_void_p]
hid.HidP_GetCaps.restype = ctypes.c_long
hid.HidP_GetCaps.argtypes = [ctypes.c_void_p, ctypes.c_void_p]

GENERIC_READ = 0x80000000
GENERIC_WRITE = 0x40000000
FILE_SHARE_READ = 0x00000001
FILE_SHARE_WRITE = 0x00000002
OPEN_EXISTING = 3
INVALID_HANDLE_VALUE = wt.HANDLE(-1).value

SONY_VID = 0x054C
PID_DUALSENSE = 0x0CE6
PID_DUALSENSE_EDGE = 0x0DF2

# 按键位（把 offset 8 起的 4 字节按小端读成 u32 后的位）
# 低 4 位是十字键（0..7 方向，8 = 松开），其余是「按下置位」。
# 注意这不是简单的「第 n 个按键 = bit n」：DS4/DS5 把十字键塞在低半字节里，
# 所以后面全都偏了。实测静置时整字段 = 0x000008（半个字节就是十字键松开）。
BTN_MASK_FACE = 0x00F0       # 0x10 方 0x20 叉 0x40 圈 0x80 三角
BTN_MASK_SHOULDER = 0x0F00   # 0x100 L1 0x200 R1 0x400 L2 0x800 R2
BTN_MASK_SYSTEM = 0xF000     # 0x1000 share 0x2000 options 0x4000 L3 0x8000 R3
BTN_PS = 0x010000
BTN_TOUCHPAD = 0x020000      # 触摸板下压（不是轻触）
BTN_MUTE = 0x040000

HID_DEVICE_CLASS_GUID = "{4d1e55b2-f16f-11cf-88cb-001111000030}"
_DEVCLASS_KEY = (r"SYSTEM\CurrentControlSet\Control\DeviceClasses"
                 "\\" + HID_DEVICE_CLASS_GUID)


class HIDD_ATTRIBUTES(ctypes.Structure):
    _fields_ = [("Size", wt.ULONG), ("VendorID", wt.USHORT),
                ("ProductID", wt.USHORT), ("VersionNumber", wt.USHORT)]


class HIDP_CAPS(ctypes.Structure):
    _fields_ = [("Usage", wt.USHORT), ("UsagePage", wt.USHORT),
                ("InputReportByteLength", wt.USHORT),
                ("OutputReportByteLength", wt.USHORT),
                ("FeatureReportByteLength", wt.USHORT),
                ("Reserved", wt.USHORT * 17),
                ("NumberLinkCollectionNodes", wt.USHORT),
                ("NumberInputButtonCaps", wt.USHORT),
                ("NumberInputValueCaps", wt.USHORT),
                ("NumberInputDataIndices", wt.USHORT),
                ("NumberOutputButtonCaps", wt.USHORT),
                ("NumberOutputValueCaps", wt.USHORT),
                ("NumberOutputDataIndices", wt.USHORT),
                ("NumberFeatureButtonCaps", wt.USHORT),
                ("NumberFeatureValueCaps", wt.USHORT),
                ("NumberFeatureDataIndices", wt.USHORT)]


# ---------------------------------------------------------------- 设备枚举
@dataclass
class DeviceInfo:
    path: str
    vid: int
    pid: int
    product: str
    connected_via: str          # "usb" | "bt"

    @property
    def is_edge(self) -> bool:
        return self.pid == PID_DUALSENSE_EDGE

    def __str__(self) -> str:
        return "%s  [%04X:%04X %s]" % (self.product, self.vid, self.pid,
                                       self.connected_via.upper())


def _device_class_links() -> list[str]:
    """枚举 HKLM\\SYSTEM\\CurrentControlSet\\Control\\DeviceClasses\\{HID GUID}。
    子键名形如  ##?#HID#VID_054C&PID_0CE6&MI_03#4&10f...#{guid}
    把它还原成 \\\\?\\HID#...#{guid} 即可 CreateFile。
    """
    import winreg
    links: list[str] = []
    try:
        key = winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, _DEVCLASS_KEY)
    except OSError:
        return links
    with key:
        i = 0
        while True:
            try:
                name = winreg.EnumKey(key, i)
            except OSError:
                break
            i += 1
            if name.startswith("##?#"):
                links.append("\\\\?\\" + name[4:])
            elif name.startswith("\\\\?\\"):
                links.append(name)
    return links


def _query_attrs(path: str):
    h = k32.CreateFileW(path, 0, FILE_SHARE_READ | FILE_SHARE_WRITE,
                        None, OPEN_EXISTING, 0, None)
    if not h or h == INVALID_HANDLE_VALUE:
        return None
    try:
        a = HIDD_ATTRIBUTES()
        a.Size = ctypes.sizeof(a)
        if not hid.HidD_GetAttributes(h, ctypes.byref(a)):
            return None
        buf = ctypes.create_unicode_buffer(260)
        ok = hid.HidD_GetProductString(h, buf, ctypes.sizeof(buf))
        return a.VendorID, a.ProductID, (buf.value if ok else "")
    finally:
        k32.CloseHandle(h)


def list_dualsense() -> list[DeviceInfo]:
    """返回当前在线的所有 DualSense / DualSense Edge。"""
    found: list[DeviceInfo] = []
    seen: set[tuple[int, int, str]] = set()
    for path in _device_class_links():
        attrs = _query_attrs(path)
        if not attrs:
            continue
        vid, pid, product = attrs
        if vid != SONY_VID:
            continue
        if pid not in (PID_DUALSENSE, PID_DUALSENSE_EDGE):
            continue
        # MI_03 是手柄（gamepad/传感器）集合；蓝牙路径不含 MI_03，含 00001124。
        up = path.upper()
        if "&MI_03" not in up and "00001124-0000-1000-8000-00805F9B34FB" not in up:
            continue
        key = (vid, pid, up.split("#")[-2] if up.count("#") >= 2 else up)
        if key in seen:
            continue
        seen.add(key)
        via = "usb" if "&MI_03#" in up else "bt"
        found.append(DeviceInfo(path=path, vid=vid, pid=pid,
                                product=product or "DualSense",
                                connected_via=via))
    return found


# ---------------------------------------------------------------- 报告解析
@dataclass
class InputState:
    """一帧解析结果。"""
    report_id: int = 0
    # 摇杆（0..255，中位 128）
    ls_x: int = 128
    ls_y: int = 128
    rs_x: int = 128
    rs_y: int = 128
    l2: int = 0
    r2: int = 0
    # 按键位图（DualSense 标准布局，与 DS4 一致）
    buttons: int = 0
    # 触摸板（电容式，最多两点，物理分辨率 1920x1080）
    touch_active: bool = False
    touch_id: int = 0
    touch_x: int = 0
    touch_y: int = 0
    touch2_active: bool = False
    touch2_x: int = 0
    touch2_y: int = 0
    # 传感器（原始 s16，单位约 1024/°/s 与 8192/g）
    gyro_x: int = 0
    gyro_y: int = 0
    gyro_z: int = 0
    accel_x: int = 0
    accel_y: int = 0
    accel_z: int = 0
    sensor_timestamp: int = 0
    battery: int = 0
    timestamp_ns: int = 0

    @property
    def touchpad_click(self) -> bool:
        """触摸板被物理下压。"""
        return bool(self.buttons & BTN_TOUCHPAD)


def _touch_point(buf: bytes, i: int) -> tuple[bool, int, int, int]:
    """解析一个触摸点，返回 (是否有手指, tracking id, x, y)。"""
    b0, b1, b2, b3 = buf[i], buf[i + 1], buf[i + 2], buf[i + 3]
    active = not (b0 & 0x80)
    x = ((b2 & 0x0F) << 8) | b1
    y = (b3 << 4) | (b2 >> 4)
    return active, b0 & 0x7F, x, y


class DualSense:
    """打开一个 DualSense 的 0x01 / 0x31 输入报告流。"""

    def __init__(self, info: DeviceInfo, enable_sensors: bool = True):
        self.info = info
        self._handle = None
        self._buf = ctypes.create_string_buffer(256)
        self._got = wt.DWORD(0)
        self._closed = False
        self._open()
        if enable_sensors:
            self.try_enable_sensors()

    # -- 生命周期 ---------------------------------------------------------
    def _open(self) -> None:
        h = k32.CreateFileW(self.info.path,
                            GENERIC_READ | GENERIC_WRITE,
                            FILE_SHARE_READ | FILE_SHARE_WRITE,
                            None, OPEN_EXISTING, 0, None)
        if not h or h == INVALID_HANDLE_VALUE:
            err = ctypes.get_last_error()
            raise OSError("无法打开手柄 (WinError %d): %s" % (err, self.info.path))
        self._handle = h

    def close(self) -> None:
        if self._handle and not self._closed:
            k32.CloseHandle(self._handle)
            self._closed = True
            self._handle = None

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def __del__(self):
        try:
            self.close()
        except Exception:
            pass

    # -- 传感器开关 -------------------------------------------------------
    def _caps_feature_len(self) -> int:
        pp = ctypes.c_void_p()
        if not hid.HidD_GetPreparsedData(self._handle, ctypes.byref(pp)):
            return 0
        try:
            caps = HIDP_CAPS()
            hid.HidP_GetCaps(pp, ctypes.byref(caps))
            return caps.FeatureReportByteLength
        finally:
            hid.HidD_FreePreparsedData(pp)

    def try_enable_sensors(self) -> bool:
        """发 feature report 0x05 打开陀螺仪/加速度计。

        USB 与蓝牙的 feature 报告长度不同（USB 64，蓝牙 78），
        HidD_SetFeature 要求 buffer 长度 >= 报告长度，因此按 caps 取。
        蓝牙下来通常是只读（错误 31 = gen failure），此时传感器默认已开。
        """
        length = self._caps_feature_len() or 64
        buf = (ctypes.c_ubyte * max(64, length))()
        buf[0] = 0x05
        # byte1: 标志位; byte2: 传感器使能 (bit0 gyro, bit1 accel, bit2 timestamp)
        buf[1] = 0x00
        buf[2] = 0xFF
        ok = hid.HidD_SetFeature(self._handle, buf, len(buf))
        return bool(ok)

    # -- 读取 -------------------------------------------------------------
    def read_raw(self, timeout: float = 0.25,
                 poll_interval: float = 0.001) -> Optional[bytes]:
        """阻塞读一帧原始报告。超时返回 None。"""
        if self._closed or not self._handle:
            return None
        deadline = time.perf_counter() + timeout
        while True:
            if k32.ReadFile(self._handle, self._buf, 256,
                            ctypes.byref(self._got), None):
                return self._buf.raw[: self._got.value]
            err = ctypes.get_last_error()
            if err not in (0, 234):      # 234 = ERROR_MORE_DATA
                if err in (1167, 6):     # 设备移除 / 句柄失效
                    self._closed = True
                    return None
                return None
            if time.perf_counter() >= deadline:
                return None
            time.sleep(poll_interval)

    def read(self, timeout: float = 0.25) -> Optional[InputState]:
        data = self.read_raw(timeout)
        if not data:
            return None
        return self.parse(data)

    # -- 解析 -------------------------------------------------------------
    @staticmethod
    def parse(data: bytes) -> Optional[InputState]:
        n = len(data)
        if n < 12:
            return None
        rid = data[0]

        if rid == 0x01 and n >= 64:
            off = 0                      # 本帧直接以 axis 开头
        elif rid == 0x31 and n >= 77:
            off = 1                      # 0x31 后面紧跟一个 0x01 报告
            if data[1] != 0x01:
                return None
        else:
            return None

        st = InputState(report_id=rid, timestamp_ns=time.perf_counter_ns())
        st.ls_x = data[off + 1]
        st.ls_y = data[off + 2]
        st.rs_x = data[off + 3]
        st.rs_y = data[off + 4]
        st.l2 = data[off + 5]
        st.r2 = data[off + 6]
        # 按键是 3 个字节（bit0..23），不能只取低 16 位：
        # 十字键/面板/肩键在 bit0..15，而 PS、触摸板下压、静音在
        # bit16..18 那一字节里。之前 &0xFFFF 把整字节截掉，
        # 结果「按触摸板」永远是 False。
        st.buttons = (data[off + 8] | (data[off + 9] << 8)
                      | (data[off + 10] << 16))

        # 触摸板：payload 33 起两个触点，每个 4 字节
        #   [0] bit7 = 1 表示这一路没有手指，bit0-6 = tracking id
        #   [1] x 低 8 位
        #   [2] 高 4 位 = y 低 4 位，低 4 位 = x 高 4 位
        #   [3] y 高 8 位
        tp = off + 33
        if n >= tp + 8:
            (st.touch_active, st.touch_id,
             st.touch_x, st.touch_y) = _touch_point(data, tp)
            (st.touch2_active, _, st.touch2_x,
             st.touch2_y) = _touch_point(data, tp + 4)

        # 传感器区：USB 在 offset 16，蓝牙在 offset 17（相对 payload 起点）
        sen = off + 16
        if n >= sen + 12:
            st.gyro_x, st.gyro_y, st.gyro_z = struct.unpack_from("<hhh", data, sen)
            st.accel_x, st.accel_y, st.accel_z = struct.unpack_from("<hhh", data, sen + 6)
        if n >= sen + 16:
            st.sensor_timestamp = struct.unpack_from("<I", data, sen + 12)[0]
        # 电池：USB 在 54，蓝牙在 54+1
        bat_off = off + 54
        if n > bat_off:
            st.battery = (data[bat_off] & 0x0F) * 10
        return st


# ---------------------------------------------------------------- 便捷入口
def open_first(prefer: str = "usb") -> Optional[DualSense]:
    """打开第一个可用的 DualSense。prefer='usb'|'bt'|'any'"""
    devices = list_dualsense()
    if not devices:
        return None
    if prefer in ("usb", "bt"):
        devices.sort(key=lambda d: d.connected_via != prefer)
    last_err = None
    for info in devices:
        try:
            return DualSense(info)
        except OSError as e:
            last_err = e
    if last_err:
        raise last_err
    return None


if __name__ == "__main__":
    devs = list_dualsense()
    print("检测到 %d 个 DualSense：" % len(devs))
    for d in devs:
        print("  -", d)
    ds = open_first()
    if not ds:
        raise SystemExit("没有可用的手柄")
    print("\n已连接:", ds.info)
    print("传感器使能:", "OK" if ds.try_enable_sensors() else "忽略（BT 常见）")
    print("\n陀螺仪原始读数（转动整只手柄，观察 z 轴变化）:")
    t0 = time.time()
    n = 0
    while time.time() - t0 < 5:
        st = ds.read()
        if st is None:
            continue
        n += 1
        if n % 4 == 0:
            print("  gyro XYZ = (%6d %6d %6d)  accel=(%6d %6d %6d)  电池=%d%%"
                  % (st.gyro_x, st.gyro_y, st.gyro_z,
                     st.accel_x, st.accel_y, st.accel_z, st.battery))
    print("\n共 %d 帧 / 5 秒 (%.0f Hz)" % (n, n / 5))
    ds.close()
