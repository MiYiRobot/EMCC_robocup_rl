#!/usr/bin/env python3
"""手柄映射测试（独立脚本，单文件，只用 Python 标准库）。

用来在任意一台 Linux 电脑上检查手柄的按键 / 摇杆映射，结果可以直接填进
robocup_deploy 的 config/robotcup.yaml 的 joystick 段。不需要部署工程，也不需要 ROS2。

用法（拷到任意 Linux 电脑，插上手柄直接运行；先运行再插也行）：
  python3 gamepad_mapping_test.py                     自动找手柄，实时显示按键和速度命令
  python3 gamepad_mapping_test.py --list              列出所有手柄设备
  python3 gamepad_mapping_test.py --wizard            按提示逐个按键，生成映射配置
  python3 gamepad_mapping_test.py --device /dev/input/js1      指定设备（js* 或 event*）
  python3 gamepad_mapping_test.py --backend evdev     强制用 evdev 读（没有 /dev/input/js* 时会自动用）
  python3 gamepad_mapping_test.py --raw               实时显示时打印每一个原始事件
  python3 gamepad_mapping_test.py --layout sony       手动指定映射表（generic / sony）

注意：
- 只支持 Linux，Python 3.6 以上，不需要装任何包。
- 读法：优先 /dev/input/js*（joystick 接口）；没有 js 设备（没加载 joydev）时自动改读 /dev/input/event*。
  手柄附带的陀螺仪、触摸板，和笔记本的加速度计会被自动排除。
- 手柄拔掉后自动等待重新插入。
- 同一个手柄在不同内核驱动下编码不同：Jetson 上这个手柄走 hid-generic，普通 Ubuntu 桌面一般是
  hid-playstation / hid-sony。脚本按驱动自动选内置映射表（--layout 可手动指定）；
  遇到没见过的驱动或手柄，以 --wizard 录制的结果为准。
- 读不了设备时：把用户加入 input 组（sudo usermod -aG input $USER，重新登录），或者用 sudo 运行。
"""

import argparse
import array
import errno
import fcntl
import glob
import os
import select
import struct
import sys
import time

# ---------------- 映射表：同一个手柄，不同内核驱动给的编码不同 ----------------
# hid-generic：Jetson 本机实测（2026-11-30），也是部署工程 config/robotcup.yaml 当前用的映射。
GENERIC_MAPPING = {
    "axes": {                       # 速度 -> (轴编码, 符号)；符号让「上推 / 左推」为正
        "vx": (0x01, -1),           # ABS_Y   左摇杆上下 -> 前后
        "vy": (0x00, -1),           # ABS_X   左摇杆左右 -> 左右平移
        "wz": (0x02, -1),           # ABS_Z   右摇杆左右 -> 转向
    },
    "buttons": {                    # 功能 -> 按键编码
        "go": 0x131,                # A      一键启动（IDLE -> STAND -> 自动 RUN）
        "damping": 0x132,           # B      急停（DAMPING）
        "idle": 0x130,              # X      回 IDLE
        "recover": 0x133,           # Y      与 LB 同时按：确认恢复
        "recover_mod": 0x134,       # LB
        "deadman": 0x135,           # RB     按住时摇杆速度才生效
        "release": 0x139,           # +      仿真里放开吊架
    },
}

# hid-playstation / hid-sony（普通 Ubuntu 桌面常见）：按 Linux 手柄标准布局，下方键是 BTN_SOUTH。
# 右摇杆是 ABS_RX / ABS_RY，ABS_Z / ABS_RZ 变成 LT / RT 扳机。没有在实机上录过，以 --wizard 结果为准。
SONY_MAPPING = {
    "axes": {
        "vx": (0x01, -1),           # ABS_Y   左摇杆上下
        "vy": (0x00, -1),           # ABS_X   左摇杆左右
        "wz": (0x03, -1),           # ABS_RX  右摇杆左右
    },
    "buttons": {
        "go": 0x130,                # A  BTN_SOUTH
        "damping": 0x131,           # B  BTN_EAST
        "idle": 0x134,              # X  BTN_WEST
        "recover": 0x133,           # Y  BTN_NORTH
        "recover_mod": 0x136,       # LB BTN_TL
        "deadman": 0x137,           # RB BTN_TR
        "release": 0x13B,           # +  BTN_START
    },
}

LAYOUTS = {"generic": GENERIC_MAPPING, "sony": SONY_MAPPING}
DRIVER_LAYOUT = {"hid-generic": "generic", "sony": "sony", "hid-sony": "sony",
                 "playstation": "sony", "hid-playstation": "sony"}
DEFAULT_MAPPING = GENERIC_MAPPING   # 部署工程当前配置
DEADZONE = 0.10
V_MAX = {"vx": 1.0, "vy": 0.8, "wz": 1.0}   # commands.max（训练范围）
SPEED_SCALE = 0.8                           # joystick.speed_scale

ROLE_TEXT = {
    "go": "一键启动 / 回 STAND",
    "damping": "急停 DAMPING",
    "idle": "回 IDLE",
    "recover": "确认恢复（与 recover_mod 同按）",
    "recover_mod": "确认恢复的组合键",
    "deadman": "使能键（按住给速度）",
    "release": "仿真放开吊架",
}
WIZARD_BUTTONS = [            # (功能, 提示)
    ("go", "A（一键启动）"),
    ("damping", "B（急停）"),
    ("idle", "X（回 IDLE）"),
    ("recover", "Y（确认恢复）"),
    ("recover_mod", "LB（确认恢复的组合键）"),
    ("deadman", "RB（使能键）"),
    ("release", "+ / START（仿真放开吊架）"),
]
WIZARD_AXES = [               # (速度, 提示)
    ("vx", "左摇杆 往上推到底"),
    ("vy", "左摇杆 往左推到底"),
    ("wz", "右摇杆 往左推到底"),
]

# ---------------- Linux 输入编码名（linux/input-event-codes.h） ----------------
ABS_NAMES = {0x00: "ABS_X", 0x01: "ABS_Y", 0x02: "ABS_Z", 0x03: "ABS_RX", 0x04: "ABS_RY", 0x05: "ABS_RZ",
             0x06: "ABS_THROTTLE", 0x07: "ABS_RUDDER", 0x08: "ABS_WHEEL", 0x09: "ABS_GAS", 0x0A: "ABS_BRAKE",
             0x10: "ABS_HAT0X", 0x11: "ABS_HAT0Y", 0x12: "ABS_HAT1X", 0x13: "ABS_HAT1Y"}
BTN_NAMES = {0x120: "BTN_TRIGGER", 0x121: "BTN_THUMB", 0x122: "BTN_THUMB2", 0x123: "BTN_TOP", 0x124: "BTN_TOP2",
             0x125: "BTN_PINKIE", 0x126: "BTN_BASE", 0x127: "BTN_BASE2", 0x128: "BTN_BASE3", 0x129: "BTN_BASE4",
             0x12A: "BTN_BASE5", 0x12B: "BTN_BASE6", 0x12F: "BTN_DEAD",
             0x130: "BTN_SOUTH", 0x131: "BTN_EAST", 0x132: "BTN_C", 0x133: "BTN_NORTH", 0x134: "BTN_WEST",
             0x135: "BTN_Z", 0x136: "BTN_TL", 0x137: "BTN_TR", 0x138: "BTN_TL2", 0x139: "BTN_TR2",
             0x13A: "BTN_SELECT", 0x13B: "BTN_START", 0x13C: "BTN_MODE", 0x13D: "BTN_THUMBL", 0x13E: "BTN_THUMBR",
             0x220: "BTN_DPAD_UP", 0x221: "BTN_DPAD_DOWN", 0x222: "BTN_DPAD_LEFT", 0x223: "BTN_DPAD_RIGHT"}

# ---------------- joystick 接口 ----------------
JS_EVENT = struct.Struct("<IhBB")     # 时间 ms、数值、类型、序号
JS_BUTTON, JS_AXIS, JS_INIT = 0x01, 0x02, 0x80
JSIOCGAXES, JSIOCGBUTTONS, JSIOCGNAME = 0x80016A11, 0x80016A12, 0x80806A13
JSIOCGAXMAP, JSIOCGBTNMAP = 0x80406A32, 0x84006A34


def abs_name(code):
    return ABS_NAMES.get(code, f"ABS_0x{code:02x}")


def btn_name(code):
    return BTN_NAMES.get(code, f"0x{code:03x}")


def driver_of(device):
    """sysfs 里查这个设备用的内核驱动（js* 和 event* 的目录结构相同）。"""
    node = os.path.basename(device)
    try:
        return os.path.basename(os.readlink(f"/sys/class/input/{node}/device/device/driver"))
    except OSError:
        return "未知"


GAMEPAD_BTN_RANGE = range(0x120, 0x140)   # BTN_JOYSTICK 和 BTN_GAMEPAD 两段：手柄按键都落在这里


class Pad:
    """两种读法共用的状态：axes / buttons 以 Linux 输入编码为键，轴数值归一化到 [-1, 1]。"""
    kind = "?"

    def close(self):
        os.close(self.fd)

    def events(self, timeout):
        """读一批事件，返回 [(类型 'axis'/'button', 编码, 数值, 是否初始状态)]。断开时抛 OSError。"""
        ready, _, _ = select.select([self.fd], [], [], timeout)
        if not ready:
            return []
        try:
            data = os.read(self.fd, self.event_size * 64)
        except BlockingIOError:
            return []
        if not data:
            raise OSError(errno.ENODEV, "设备已关闭")
        return self.parse(data)

    def settle(self, seconds=0.3):
        """读掉打开设备时的初始状态事件。"""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.events(0.05)

    def looks_like_gamepad(self):
        """排除手柄附带的陀螺仪、触摸板，以及笔记本加速度计：它们没有手柄按键。"""
        has_btn = any(c in GAMEPAD_BTN_RANGE for c in self.btn_codes)
        return has_btn and 0x00 in self.axis_codes and 0x01 in self.axis_codes


class JsPad(Pad):
    """/dev/input/js*：joystick 接口（需要 joydev 内核模块）。"""
    kind = "js"
    event_size = JS_EVENT.size

    def __init__(self, device):
        self.device = device
        self.fd = os.open(device, os.O_RDONLY | os.O_NONBLOCK)
        try:
            n = array.array("B", [0])
            fcntl.ioctl(self.fd, JSIOCGAXES, n)
            n_axes = n[0]
            fcntl.ioctl(self.fd, JSIOCGBUTTONS, n)
            n_btns = n[0]
            name = bytearray(128)
            fcntl.ioctl(self.fd, JSIOCGNAME, name)
            axmap = array.array("B", [0] * 64)
            fcntl.ioctl(self.fd, JSIOCGAXMAP, axmap)
            btnmap = array.array("H", [0] * 512)
            fcntl.ioctl(self.fd, JSIOCGBTNMAP, btnmap)
        except OSError:
            os.close(self.fd)
            raise
        self.name = name.split(b"\0", 1)[0].decode(errors="replace")
        self.axis_codes = list(axmap[:n_axes])
        self.btn_codes = list(btnmap[:n_btns])
        self.axes = {c: 0.0 for c in self.axis_codes}
        self.buttons = {c: False for c in self.btn_codes}

    def parse(self, data):
        out = []
        for off in range(0, len(data) - len(data) % JS_EVENT.size, JS_EVENT.size):
            _, value, typ, number = JS_EVENT.unpack_from(data, off)
            init = bool(typ & JS_INIT)
            typ &= ~JS_INIT
            if typ == JS_AXIS and number < len(self.axis_codes):
                code = self.axis_codes[number]
                v = max(-1.0, min(1.0, value / 32767.0))
                self.axes[code] = v
                out.append(("axis", code, v, init))
            elif typ == JS_BUTTON and number < len(self.btn_codes):
                code = self.btn_codes[number]
                self.buttons[code] = bool(value)
                out.append(("button", code, int(value), init))
        return out


# evdev：/dev/input/event*，内核原生输入接口，不需要 joydev
EV_KEY, EV_ABS = 0x01, 0x03
INPUT_EVENT = struct.Struct("@llHHi")      # struct input_event：timeval（两个 long）、type、code、value
ABSINFO = struct.Struct("@6i")             # value, minimum, maximum, fuzz, flat, resolution
KEY_BYTES, ABS_BYTES = 0x300 // 8, 0x40 // 8


def _ioc_read(nr, size):
    return (2 << 30) | (size << 16) | (ord("E") << 8) | nr


class EvdevPad(Pad):
    kind = "evdev"
    event_size = INPUT_EVENT.size

    def __init__(self, device):
        self.device = device
        self.fd = os.open(device, os.O_RDONLY | os.O_NONBLOCK)
        try:
            name = bytearray(256)
            fcntl.ioctl(self.fd, _ioc_read(0x06, len(name)), name)                 # EVIOCGNAME
            keybits = bytearray(KEY_BYTES)
            fcntl.ioctl(self.fd, _ioc_read(0x20 + EV_KEY, KEY_BYTES), keybits)     # EVIOCGBIT(EV_KEY)
            absbits = bytearray(ABS_BYTES)
            fcntl.ioctl(self.fd, _ioc_read(0x20 + EV_ABS, ABS_BYTES), absbits)     # EVIOCGBIT(EV_ABS)
            keystate = bytearray(KEY_BYTES)
            fcntl.ioctl(self.fd, _ioc_read(0x18, KEY_BYTES), keystate)             # EVIOCGKEY
            bit = lambda buf, i: bool(buf[i // 8] & (1 << (i % 8)))  # noqa: E731
            self.btn_codes = [c for c in range(0x100, 0x300) if bit(keybits, c)]
            self.axis_codes = [c for c in range(0x40) if bit(absbits, c)]
            self.range = {}
            self.axes = {}
            for c in self.axis_codes:
                info = bytearray(ABSINFO.size)
                fcntl.ioctl(self.fd, _ioc_read(0x40 + c, ABSINFO.size), info)       # EVIOCGABS
                value, lo, hi = ABSINFO.unpack(info)[:3]
                self.range[c] = (lo, hi)
                self.axes[c] = self._norm(c, value)
            self.buttons = {c: bit(keystate, c) for c in self.btn_codes}
        except OSError:
            os.close(self.fd)
            raise
        self.name = name.split(b"\0", 1)[0].decode(errors="replace")

    def _norm(self, code, raw):
        lo, hi = self.range[code]
        if hi <= lo:
            return 0.0
        return max(-1.0, min(1.0, 2.0 * (raw - lo) / (hi - lo) - 1.0))   # 与 joystick 接口同样映射到 [-1, 1]

    def parse(self, data):
        out = []
        for off in range(0, len(data) - len(data) % INPUT_EVENT.size, INPUT_EVENT.size):
            _, _, typ, code, value = INPUT_EVENT.unpack_from(data, off)
            if typ == EV_ABS and code in self.range:
                v = self._norm(code, value)
                self.axes[code] = v
                out.append(("axis", code, v, False))
            elif typ == EV_KEY and code in self.buttons and value in (0, 1):   # 2 是长按自动重复，忽略
                self.buttons[code] = bool(value)
                out.append(("button", code, int(value), False))
        return out


def sysfs_is_gamepad(device):
    """不打开设备，从 sysfs 判断它是不是手柄（用于没有读权限的设备）。"""
    node = os.path.basename(device)
    if node.startswith("js"):
        return True
    try:
        words = open(f"/sys/class/input/{node}/device/capabilities/key").read().split()
    except OSError:
        return False
    bits = 0
    for w in words:                       # 高位在前，每个字是一个 long
        bits = (bits << (8 * struct.calcsize("l"))) | int(w, 16)
    return any(bits >> c & 1 for c in GAMEPAD_BTN_RANGE)


def open_pad(device):
    return EvdevPad(device) if os.path.basename(device).startswith("event") else JsPad(device)


def scan(backend="auto"):
    """找所有手柄。返回 ([(设备, Pad 或 None, 错误)], 是否有权限问题)。"""
    paths = []
    if backend in ("auto", "js"):
        paths += sorted(glob.glob("/dev/input/js*"), key=lambda p: int(p[13:] or 0))
    if backend in ("auto", "evdev"):
        paths += sorted(glob.glob("/dev/input/event*"), key=lambda p: int(p[16:] or 0))
    found, denied = [], False
    for path in paths:
        try:
            pad = open_pad(path)
        except PermissionError:
            denied = denied or sysfs_is_gamepad(path)
            continue
        except OSError:
            continue
        if pad.looks_like_gamepad():
            found.append(pad)
        else:
            pad.close()
    return found, denied


def find_pad(backend):
    """auto：优先 js（同一个手柄 js 和 event 都有时只取 js），没有再用 evdev。"""
    found, denied = scan(backend)
    if not found:
        return None, denied
    pad = found[0]
    for other in found[1:]:
        other.close()
    return pad, denied


PERMISSION_HINT = ("找到了手柄，但没有读权限。把用户加入 input 组后重新登录："
                   "sudo usermod -aG input $USER；或者临时用 sudo 运行本脚本。")


def wait_for_pad(args):
    """一直等到找到手柄。"""
    told = False
    while True:
        if args.device:
            try:
                pad = open_pad(args.device)
                return pad
            except PermissionError:
                sys.exit(f"没有权限读 {args.device}。" + PERMISSION_HINT)
            except OSError:
                denied = False
        else:
            pad, denied = find_pad(args.backend)
            if pad:
                return pad
        if not told:
            print("等待手柄插入 ...（USB 线插好，或蓝牙配对连接上；Ctrl-C 退出）", flush=True)
            if denied:
                print(PERMISSION_HINT, flush=True)
            if args.backend == "js" and not glob.glob("/dev/input/js*"):
                print("没有任何 /dev/input/js* 设备：可能没加载 joydev 模块（sudo modprobe joydev），"
                      "或者去掉 --backend js 改用 evdev。", flush=True)
            told = True
        time.sleep(0.5)


def deadzone(v, dz=DEADZONE):
    a = abs(v)
    if a <= dz:
        return 0.0
    return (1.0 if v > 0 else -1.0) * min(1.0, (a - dz) / (1.0 - dz))


def velocity(pad, mapping):
    """按部署工程的规则算速度命令：按住使能键才有速度，死区后归一化，乘最大速度。"""
    if not pad.buttons.get(mapping["buttons"]["deadman"], False):
        return {k: 0.0 for k in mapping["axes"]}
    return {k: deadzone(pad.axes.get(code, 0.0) * sign) * V_MAX[k] * SPEED_SCALE
            for k, (code, sign) in mapping["axes"].items()}


# ---------------- 各模式 ----------------
def list_devices():
    found, denied = scan("auto")
    if not found:
        print("没有找到手柄。检查是否插好、是否被系统识别（lsusb、dmesg）。")
    for pad in found:
        print(f"{pad.device}: {pad.name}  接口 {pad.kind}  驱动 {driver_of(pad.device)}  "
              f"{len(pad.axis_codes)} 个轴  {len(pad.btn_codes)} 个按键")
        pad.close()
    if denied:
        print(PERMISSION_HINT)


def describe(pad):
    print(f"设备：{pad.device}（{pad.kind} 接口）  名称：{pad.name}  驱动：{driver_of(pad.device)}")
    print("轴：  " + "  ".join(f"{i}={abs_name(c)}" for i, c in enumerate(pad.axis_codes)))
    print("按键：" + "  ".join(f"{i}={btn_name(c)}" for i, c in enumerate(pad.btn_codes)))


def check_rest(pad, mapping):
    ok = True
    for key, (code, _) in mapping["axes"].items():
        if code not in pad.axes:
            print(f"警告：{key} 配的轴 {abs_name(code)} 这个手柄上没有")
            ok = False
        elif abs(pad.axes[code]) > 0.5:
            print(f"警告：{key} 配的轴 {abs_name(code)} 静止读数 {pad.axes[code]:+.2f}，像是扳机而不是摇杆")
            ok = False
    for role, code in mapping["buttons"].items():
        if code not in pad.buttons:
            print(f"警告：{role} 配的按键 {btn_name(code)} 这个手柄上没有")
            ok = False
    return ok


def pick_layout(pad, name):
    """--layout auto 时按内核驱动选映射表。"""
    if name != "auto":
        return name, LAYOUTS[name]
    drv = driver_of(pad.device)
    layout = DRIVER_LAYOUT.get(drv)
    if layout is None:
        print(f"警告：驱动 {drv} 没有内置映射表，先按 generic 显示；请用 --wizard 录一份")
        layout = "generic"
    return layout, LAYOUTS[layout]


def monitor(pad, mapping, raw, layout):
    roles = {code: role for role, code in mapping["buttons"].items()}
    axis_roles = {code: key for key, (code, _) in mapping["axes"].items()}
    describe(pad)
    pad.settle()
    note = "，与部署工程当前配置一致" if mapping is DEFAULT_MAPPING else "，和部署工程当前配置不同，要在那台电脑上跑部署需改配置"
    print(f"\n使用映射表：{layout}（驱动 {driver_of(pad.device)}{note}）")
    for role, code in mapping["buttons"].items():
        print(f"  {role:12s} {btn_name(code):12s} {ROLE_TEXT[role]}")
    for key, (code, sign) in mapping["axes"].items():
        print(f"  {key:12s} {abs_name(code):12s} 符号 {sign:+d}")
    if check_rest(pad, mapping):
        print("静止读数检查：正常")
    print("\n逐个按键，看作用是否正确；按住使能键推摇杆，看速度命令。Ctrl-C 退出。\n")
    last = 0.0
    while True:
        for typ, code, value, init in pad.events(0.02):
            if init:
                continue
            if raw:
                name = abs_name(code) if typ == "axis" else btn_name(code)
                print(f"\n  原始 {typ:6s} {name:12s} {value:+.3f}" if typ == "axis" else f"\n  原始 {typ:6s} {name:12s} {value}")
            if typ == "button" and value:
                role = roles.get(code)
                text = f"{role}：{ROLE_TEXT[role]}" if role else "未分配"
                print(f"\n按下 {btn_name(code)}（编码 0x{code:03x}） -> {text}")
        now = time.monotonic()
        if now - last >= 0.1:
            last = now
            v = velocity(pad, mapping)
            dead = "按住" if pad.buttons.get(mapping["buttons"]["deadman"]) else "松开"
            sticks = "  ".join(f"{abs_name(c)}{'(' + axis_roles[c] + ')' if c in axis_roles else ''}={pad.axes[c]:+.2f}"
                               for c in pad.axis_codes[:6])
            print(f"\r{sticks}  使能键{dead}  vx {v['vx']:+.2f} vy {v['vy']:+.2f} wz {v['wz']:+.2f}   ",
                  end="", flush=True)


def wait_button(pad):
    while True:
        for typ, code, value, init in pad.events(0.05):
            if typ == "button" and value and not init:
                return code


def wait_released(pad):
    while any(pad.buttons.values()):
        pad.events(0.05)


def wait_axis(pad, rest):
    """等某个轴离开静止值超过 0.7，返回 (编码, 推到底时的读数)。"""
    while True:
        pad.events(0.05)
        best, delta = None, 0.0
        for code, v in pad.axes.items():
            d = abs(v - rest.get(code, 0.0))
            if d > delta:
                best, delta = code, d
        if delta > 0.7:
            return best, pad.axes[best]


def wait_axes_centered(pad, rest):
    while any(abs(v - rest.get(c, 0.0)) > 0.3 for c, v in pad.axes.items()):
        pad.events(0.05)


def wizard(pad):
    describe(pad)
    pad.settle()
    rest = dict(pad.axes)
    print("\n按提示逐个操作。按错了 Ctrl-C 重来。\n")
    buttons, used = {}, {}
    for role, prompt in WIZARD_BUTTONS:
        while True:
            print(f"请按 {prompt} ...", end=" ", flush=True)
            code = wait_button(pad)
            wait_released(pad)
            if code in used:
                print(f"{btn_name(code)} 已经分给了 {used[code]}，请重按")
                continue
            print(f"{btn_name(code)}（0x{code:03x}）")
            buttons[role], used[code] = code, role
            break
    axes = {}
    for key, prompt in WIZARD_AXES:
        print(f"请把 {prompt}，然后松开 ...", end=" ", flush=True)
        code, value = wait_axis(pad, rest)
        sign = 1 if value > 0 else -1
        axes[key] = (code, sign)
        print(f"{abs_name(code)} 读数 {value:+.2f} -> 符号 {sign:+d}")
        if abs(rest.get(code, 0.0)) > 0.5:
            print(f"  警告：{abs_name(code)} 静止读数 {rest[code]:+.2f}，像是扳机而不是摇杆，请检查")
        wait_axes_centered(pad, rest)

    print("\n==== 结果：填进 robocup_deploy/config/robotcup.yaml 的 joystick 段 ====\n")
    print(f"  # {pad.name}，驱动 {driver_of(pad.device)}，{time.strftime('%Y-%m-%d')} 用 gamepad_mapping_test.py --wizard 录制")
    print("  axes:")
    for key, (code, sign) in axes.items():
        # 部署工程只认识这几个轴名，其他的直接写编码数字
        known = code in (0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x10, 0x11)
        print(f"    {key}: {{code: {abs_name(code) if known else code}, sign: {sign}}}")
    print("  buttons:")
    for role, code in buttons.items():
        print(f"    {role + ':':13s}0x{code:03x}   # {ROLE_TEXT[role]}")
    same = buttons == DEFAULT_MAPPING["buttons"] and axes == DEFAULT_MAPPING["axes"]
    print("\n和部署工程当前映射" + ("完全一致，不用改配置。" if same else "不一致，按上面的结果修改配置。"))
    for name, m in LAYOUTS.items():
        if buttons == m["buttons"] and axes == m["axes"]:
            print(f"（和内置映射表 {name} 一致）")


def main():
    p = argparse.ArgumentParser(description="手柄映射测试（独立脚本）")
    p.add_argument("--device", default=None, help="指定设备，例如 /dev/input/js0 或 /dev/input/event5；默认自动查找")
    p.add_argument("--backend", choices=("auto", "js", "evdev"), default="auto",
                   help="读法：auto 优先 js、没有再用 evdev（默认）")
    p.add_argument("--list", action="store_true", help="列出所有手柄设备")
    p.add_argument("--wizard", action="store_true", help="按提示逐个按键，生成映射配置")
    p.add_argument("--raw", action="store_true", help="实时显示时打印每一个原始事件")
    p.add_argument("--layout", choices=("auto", "generic", "sony"), default="auto",
                   help="映射表：auto 按内核驱动自动选（默认）")
    args = p.parse_args()

    if not sys.platform.startswith("linux"):
        sys.exit("只支持 Linux（读 /dev/input 下的设备）")
    if args.list:
        list_devices()
        return
    try:
        while True:
            pad = wait_for_pad(args)
            try:
                if args.wizard:
                    wizard(pad)
                    return
                layout, mapping = pick_layout(pad, args.layout)
                monitor(pad, mapping, args.raw, layout)
            except OSError:
                print("\n\n手柄断开了。" + ("向导中断，请重新运行。" if args.wizard else "插回去会自动继续。"), flush=True)
                if args.wizard:
                    return
            finally:
                try:
                    pad.close()
                except OSError:
                    pass
            time.sleep(0.5)
    except KeyboardInterrupt:
        print()


if __name__ == "__main__":
    main()
