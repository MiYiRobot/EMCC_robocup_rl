#!/usr/bin/env python3
"""
高擎电机 CAN-FD 通信测试脚本（Ubuntu / SocketCAN 版，功能对应 ht_can_test.py）

依赖:  pip install python-can pyserial

默认接口 fdcanusb：高擎 USB 转 CANFD 调试器（mjbots fdcanusb 固件，出现为 /dev/ttyACM0，
  不需要 ip link 配置，波特率由调试器固件决定）。用户需在 dialout 组才能访问串口。
  通道默认自动找 /dev/serial/by-id/*fdcanusb*，也可 --channel /dev/ttyACM0。
其他 SocketCAN 设备: --interface socketcan --channel can0（先 sudo ./setup_fdcan.sh can0）

用法示例:
  python3 ht_fdcan_test.py listen
  python3 ht_fdcan_test.py ping --ids 1-14
  python3 ht_fdcan_test.py status --id 1
  python3 ht_fdcan_test.py vel --ids 1 --speed 0.05 --duration 3
  python3 ht_fdcan_test.py stop --ids 1-6
  # 手动发任意一帧（自动用 0x50 填充到合法的 FD 长度）:
  python3 ht_fdcan_test.py send 0x8001 01 00 0A 0A 20 00 00 00 80 10 27 00 00
  # 其他接口: --channel can1；数据段也用 1M 时加 --no-brs（并在 setup 时 dbitrate 给 1000000）

协议（doc/1.2 fdcan协议解析）:
  - 仲裁段 1 Mbps，数据段最高 5 Mbps；ID = 0x8000 | 电机ID（最高位=要求回复）
  - 读状态必须用扩展帧；ID 1~7 的电机用标准帧回复，8 及以上用扩展帧
  - 一帧 FD 由多个子帧拼接: {cmd, addr, data...}；cmd 低两位为 0 时为模式二 {cmd, num, addr, data...}
  - 尾部填充 0x50（NOP），FD 帧长度只能是 0~8,12,16,20,24,32,48,64
"""
import argparse
import struct
import time

import can

FD_LENGTHS = (0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64)
NOP = 0x50

# 子帧命令（与 CAN 版相同的字节在 FD 下同样有效，FD 的好处是可以把多个子帧拼到一帧里）
PING_DATA = [0x17, 0x01]          # 读 0x01 起 3 个 int16: 位置/速度/力矩，回复 27 01 ...
STATUS_DATA = [0x18, 0x04, 0x00]  # 模式二: 读 0x00 起 4 个 int32: 模式/位置/速度/力矩，回复 28 04 00 ...
STOP_DATA = [0x01, 0x00, 0x00]    # 写 int8 寄存器 0x00(模式)=0：停止，三相悬空
MAX_SPEED = 0.2                   # 软件限速（圈/s），防止误输入

# 数据类型: cmd[3:2] -> (struct 格式, 字节数)
TYPES = {0: ("b", 1), 1: ("h", 2), 2: ("i", 4), 3: ("f", 4)}
TYPE_NAMES = {0: "int8", 1: "int16", 2: "int32", 3: "float"}
# 各寄存器在不同数据类型下的单位（doc「常用类型（单位）说明」）
POS_LSB = {0: 0.01, 1: 0.0001, 2: 0.00001, 3: 1.0}    # 圈
VEL_LSB = {0: 0.01, 1: 0.00025, 2: 0.00001, 3: 1.0}   # 圈/s
TQE_LSB = {0: 0.5, 1: 0.01, 2: 0.001, 3: 1.0}       # Nm（未乘电机扭矩系数；真机核对: 0x25 float 100 = int32 99999）
REG_NAMES = {0x00: "模式", 0x01: "位置", 0x02: "速度", 0x03: "力矩"}


def pad_fd(data) -> bytes:
    """用 0x50 填充到最近的合法 CAN-FD 数据长度。"""
    data = bytes(data)
    if len(data) > 64:
        raise ValueError(f"数据 {len(data)} 字节，超过 CAN-FD 上限 64")
    n = next(L for L in FD_LENGTHS if L >= len(data))
    return data + bytes([NOP]) * (n - len(data))


def fmt(msg: can.Message) -> str:
    kind = "EXT" if msg.is_extended_id else "STD"
    fd = ("FD" + ("+BRS" if msg.bitrate_switch else "")) if msg.is_fd else "CAN"
    data = " ".join(f"{b:02X}" for b in msg.data)
    return f"{kind} {fd} ID=0x{msg.arbitration_id:X} LEN={len(msg.data)} [{data}]"


def parse_reply(data):
    """解析回复帧里的所有子帧，返回 [(起始地址, 类型, (值...)), ...]。

    模式一: {cmd, addr, 数据...}        cmd = 0010 tt nn (nn=1~3 个)
    模式二: {cmd, num, addr, 数据...}   cmd = 0010 tt 00
            （文档模板写的是 cmd,addr,num，但文档示例 28 04 00 是 num=4, addr=0，这里按示例解析）
    0x50 为填充字节，跳过。
    """
    out, i, data = [], 0, bytes(data)
    while i < len(data):
        c = data[i]
        if c == NOP:
            i += 1
            continue
        if c >> 4 != 0x2:  # 不是回复子帧，无法确定长度，停止解析
            break
        t, n = (c >> 2) & 3, c & 3
        if n == 0:
            if i + 3 > len(data):
                break
            num, addr, i = data[i + 1], data[i + 2], i + 3
        else:
            if i + 2 > len(data):
                break
            num, addr, i = n, data[i + 1], i + 2
        code, size = TYPES[t]
        if i + num * size > len(data):
            break
        out.append((addr, t, struct.unpack_from(f"<{num}{code}", data, i)))
        i += num * size
    return out


def describe(addr, t, value) -> str:
    name = REG_NAMES.get(addr, f"寄存器0x{addr:02X}")
    if addr == 0x01:
        return f"{name} {value * POS_LSB[t]:+.5f} 圈"
    if addr == 0x02:
        return f"{name} {value * VEL_LSB[t]:+.5f} 圈/s"
    if addr == 0x03 and t in TQE_LSB:
        return f"{name} {value * TQE_LSB[t]:+.5f} Nm(未乘扭矩系数)"
    if addr == 0x03:
        return f"{name}原始值 {value}"
    return f"{name} {value}"


def print_reply(msg: can.Message, indent="      "):
    subs = parse_reply(msg.data)
    if not subs:
        if len(msg.data) == 0:
            print(f"{indent}(长度为 0 的帧：电机收到了要求回复的指令，但该指令没有查询内容)")
        return
    for addr, t, vals in subs:
        items = [describe(addr + k, t, v) for k, v in enumerate(vals)]
        print(f"{indent}[{TYPE_NAMES[t]}] " + "  ".join(items))


def reply_motor_id(msg: can.Message) -> int:
    """回复帧 ID 的高 8 位为源地址（电机 ID）。"""
    return (msg.arbitration_id >> 8) & 0x7F


class FdcanusbBus(can.BusABC):
    """fdcanusb 文本协议（USB 虚拟串口）。

    发送: "can send <ID十六进制> <数据十六进制> [B|b]\n"，回 "OK"；ID > 0x7FF 自动用扩展帧，只能发 FD 帧
    接收: "rcv <ID> <数据> [E|e] [B|b] [F|f] ..."  E/e=扩展/标准帧  B/b=有/无 BRS  F/f=FD/经典帧
    """

    def __init__(self, channel=None, **kw):
        import glob
        import serial
        if not channel:
            found = sorted(glob.glob("/dev/serial/by-id/*fdcanusb*")) or ["/dev/ttyACM0"]
            channel = found[0]
        self.ser = serial.Serial(channel, timeout=0)
        self.ser.reset_input_buffer()
        self.buf = bytearray()
        self.channel_info = f"fdcanusb:{channel}"
        super().__init__(channel=channel)

    def send(self, msg, timeout=None):
        if not msg.is_extended_id and msg.arbitration_id > 0x7FF:
            raise ValueError("标准帧 ID 不能大于 0x7FF")
        flag = " B" if msg.bitrate_switch else " b"
        self.ser.write(f"can send {msg.arbitration_id:x} {bytes(msg.data).hex()}{flag}\n".encode())

    def _recv_internal(self, timeout):
        end = time.time() + (timeout if timeout is not None else 1e9)
        while True:
            self.buf += self.ser.read(4096)
            while b"\n" in self.buf:
                line, _, rest = bytes(self.buf).partition(b"\n")
                self.buf = bytearray(rest)
                parts = line.decode(errors="replace").split()
                if not parts or parts[0] == "OK":
                    continue
                if parts[0] != "rcv" or len(parts) < 2:
                    print(f"  [调试器] {line.decode(errors='replace').strip()}")
                    continue
                cid = int(parts[1], 16)
                rest = parts[2:]
                # 数据字段是偶数长度的十六进制；长度为 0 的帧没有数据字段，直接是标志
                if rest and len(rest[0]) % 2 == 0 and all(ch in "0123456789abcdefABCDEF" for ch in rest[0]):
                    data, flags = bytes.fromhex(rest[0]), set(rest[1:])
                else:
                    data, flags = b"", set(rest)
                return can.Message(arbitration_id=cid, data=data, timestamp=time.time(),
                                   is_extended_id=("E" in flags) if flags & {"E", "e"} else cid > 0x7FF,
                                   is_fd="f" not in flags, bitrate_switch="B" in flags), False
            if time.time() >= end:
                return None, False
            time.sleep(0.001)

    def shutdown(self):
        super().shutdown()
        self.ser.close()


def open_bus(args) -> can.BusABC:
    if args.interface == "fdcanusb":
        bus = FdcanusbBus(args.channel)
        print(f"已打开 {bus.channel_info}（CAN-FD，BRS={'开' if args.brs else '关'}；波特率由调试器固件决定）")
        return bus
    try:
        bus = can.Bus(interface=args.interface, channel=args.channel, fd=True)
    except OSError as e:
        raise SystemExit(f"打开 {args.interface}:{args.channel} 失败: {e}\n"
                         f"先确认 `ip -details link show {args.channel}` 存在且为 UP、fd on，"
                         f"否则运行 sudo ./setup_fdcan.sh {args.channel}")
    print(f"已打开 {args.interface}:{args.channel}（CAN-FD，BRS={'开' if args.brs else '关'}；"
          f"波特率由 ip link 设置）")
    return bus


def make_msg(can_id: int, data, args, ext=True) -> can.Message:
    return can.Message(arbitration_id=can_id, data=pad_fd(data), is_extended_id=ext,
                       is_fd=True, bitrate_switch=args.brs)


def send(bus, can_id: int, data, args, ext=True, verbose=True):
    msg = make_msg(can_id, data, args, ext)
    bus.send(msg)
    if verbose:
        print(f"  TX  {fmt(msg)}")


def collect(bus, timeout: float):
    """在 timeout 秒内收下所有帧。"""
    out, end = [], time.time() + timeout
    while (left := end - time.time()) > 0:
        msg = bus.recv(timeout=left)
        if msg is None:
            break
        if not msg.is_error_frame:
            out.append(msg)
        else:
            print(f"  ERR {fmt(msg)}  <- 错误帧：检查波特率/数据段波特率/终端电阻/接线")
    return out


def parse_ids(text: str):
    ids = []
    for part in text.split(","):
        if "-" in part:
            a, b = part.split("-")
            ids += range(int(a, 0), int(b, 0) + 1)
        else:
            ids.append(int(part, 0))
    return ids


def i16(v: int) -> bytes:
    return int(v).to_bytes(2, "little", signed=True)


def cmd_listen(bus, args):
    print("被动监听中，Ctrl+C 退出（电机上电时可能会主动发帧）...")
    n = 0
    try:
        while True:
            msg = bus.recv(timeout=1.0)
            if msg:
                n += 1
                print(f"  RX  {fmt(msg)}")
                print_reply(msg)
    except KeyboardInterrupt:
        print(f"\n共收到 {n} 帧")


def cmd_ping(bus, args):
    found = {}
    for mid in parse_ids(args.ids):
        print(f"ping 电机 {mid}:")
        send(bus, 0x8000 | mid, PING_DATA, args)
        replies = collect(bus, args.timeout)
        for r in replies:
            print(f"  RX  {fmt(r)}")
        if replies:
            found[mid] = replies
    print("\n==== 结果 ====")
    if found:
        for mid, rs in found.items():
            print(f"电机 {mid}: 有回复，回复 ID = " + ", ".join(f"0x{r.arbitration_id:X}" for r in rs))
    else:
        print("没有任何回复。排查顺序: 电机供电 -> CANH/CANL 接线 -> 120Ω 终端电阻 "
              "-> 试试 --no-brs -> 电机 ID 范围（--ids 1-127）")


def cmd_status(bus, args):
    send(bus, 0x8000 | args.id, STATUS_DATA, args)
    replies = collect(bus, args.timeout)
    if not replies:
        print("无回复")
    for r in replies:
        print(f"  RX  {fmt(r)}")
        print_reply(r)


def cmd_send(bus, args):
    send(bus, int(args.can_id, 0), [int(b, 16) for b in args.data], args, ext=not args.std)
    replies = collect(bus, args.timeout)
    if not replies:
        print("无回复")
    for r in replies:
        print(f"  RX  {fmt(r)}")
        print_reply(r)


def cmd_vel(bus, args):
    """位置速度最大力矩 07 35：vel, tqe, pos=0x8000(不限位置) -> 匀速转动。

    与 CAN 版相同的子帧，FD 下把读状态 17 01 拼在同一帧里（10 字节，填充到 12）。
    """
    if abs(args.speed) > MAX_SPEED:
        raise SystemExit(f"速度 {args.speed} 超过软件限速 {MAX_SPEED} 圈/s，请改小或修改 MAX_SPEED")
    ids = parse_ids(args.ids)
    vel = round(args.speed / 0.00025)  # int16 单位 0.00025 圈/s
    ctrl = [0x07, 0x35] + list(i16(vel) + i16(args.tqe)) + [0x00, 0x80]  # pos = 0x8000
    data = ctrl + PING_DATA
    print(f"电机 {ids} 以 {args.speed} 圈/s 转动 {args.duration}s，力矩上限原始值 {args.tqe}，Ctrl+C 立即停止")
    print(f"  每帧: {' '.join(f'{b:02X}' for b in pad_fd(data))}")
    try:
        end, last = time.time() + args.duration, 0
        while time.time() < end:
            for mid in ids:
                send(bus, 0x8000 | mid, data, args, verbose=False)
            replies = collect(bus, 0.05)  # 约 20Hz 持续发送
            if time.time() - last > 0.5:  # 每 0.5s 打印一次反馈
                last = time.time()
                for r in replies:
                    for addr, t, vals in parse_reply(r.data):
                        if addr == 0x01 and len(vals) >= 2:
                            print(f"  电机{reply_motor_id(r)}: 位置 {vals[0] * POS_LSB[t]:+.4f} 圈  "
                                  f"速度 {vals[1] * VEL_LSB[t]:+.4f} 圈/s")
    except KeyboardInterrupt:
        print("\n用户中断")
    finally:
        zero = [0x07, 0x35] + list(i16(0) + i16(args.tqe)) + [0x00, 0x80]  # 先给速度 0
        for _ in range(5):
            for mid in ids:
                send(bus, 0x8000 | mid, zero, args, verbose=False)
            time.sleep(0.02)
        for _ in range(3):
            for mid in ids:
                send(bus, 0x8000 | mid, STOP_DATA, args, verbose=False)
            time.sleep(0.02)
        collect(bus, 0.1)
        print(f"已向电机 {ids} 发送停止命令 {' '.join(f'{b:02X}' for b in STOP_DATA)}")


def cmd_stop(bus, args):
    for mid in parse_ids(args.ids):
        send(bus, 0x8000 | mid, STOP_DATA, args)
    collect(bus, 0.1)


def main():
    p = argparse.ArgumentParser(description="高擎电机 CAN-FD 通信测试（Linux SocketCAN）")
    p.add_argument("--interface", default="fdcanusb", help="fdcanusb(默认，高擎 USB 转 CANFD) / socketcan")
    p.add_argument("--channel", default=None, help="fdcanusb 默认自动找串口；socketcan 如 can0")
    p.add_argument("--no-brs", dest="brs", action="store_false",
                   help="关闭比特率切换（数据段也用仲裁段速率），默认开启 BRS")
    p.add_argument("--timeout", type=float, default=0.2, help="每次等待回复的秒数")
    sub = p.add_subparsers(dest="cmd", required=True)

    sub.add_parser("listen", help="被动监听总线")
    sp = sub.add_parser("ping", help="按 ID 扫描电机")
    sp.add_argument("--ids", default="1-14", help="如 1-14 或 1,2,5")
    ss = sub.add_parser("status", help="读一个电机的模式/位置/速度/力矩（int32）")
    ss.add_argument("--id", type=lambda s: int(s, 0), default=1)
    sr = sub.add_parser("send", help="发送任意一帧（自动 0x50 填充）")
    sr.add_argument("can_id", help="如 0x8001")
    sr.add_argument("data", nargs="*", help="十六进制字节，如 17 01")
    sr.add_argument("--std", action="store_true", help="用标准帧(11 bit)")

    sv = sub.add_parser("vel", help="低速匀速转动，结束后自动停止")
    sv.add_argument("--ids", default="1", help="如 1 或 1-6")
    sv.add_argument("--speed", type=float, default=0.05, help="圈/s，默认 0.05（20 秒一圈），可为负")
    sv.add_argument("--tqe", type=int, default=1000, help="最大力矩原始值，1000 约 0.1Nm（手册示例）")
    sv.add_argument("--duration", type=float, default=3.0, help="转动秒数")
    sst = sub.add_parser("stop", help="停止电机（三相悬空）")
    sst.add_argument("--ids", default="1-6")

    args = p.parse_args()
    if args.interface != "fdcanusb" and args.channel is None:
        args.channel = "can0"
    bus = open_bus(args)
    try:
        {"listen": cmd_listen, "ping": cmd_ping, "status": cmd_status, "send": cmd_send,
         "vel": cmd_vel, "stop": cmd_stop}[args.cmd](bus, args)
    finally:
        bus.shutdown()


if __name__ == "__main__":
    main()
