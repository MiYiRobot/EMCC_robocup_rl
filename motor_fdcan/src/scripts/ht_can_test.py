#!/usr/bin/env python3
"""
高擎电机 CAN 通信测试脚本（第一步：只测通信，不让电机转动）

依赖:  pip install python-can pyserial
       (candleLight/gs_usb 固件的转接板额外: pip install gs_usb pyusb，并用 Zadig 装 WinUSB 驱动)

用法示例（Windows，按你的转接板选 --interface / --channel）:
  # slcan 固件的转接板（CANable 默认固件、很多 CH340 方案），出现为 COM 口
  python ht_can_test.py --interface slcan --channel COM5 listen
  python ht_can_test.py --interface slcan --channel COM5 ping --ids 1-14
  python ht_can_test.py --interface slcan --channel COM5 status --id 1

  # 达妙 USB2CAN 转接板（本项目实际使用的）
  python ht_can_test.py --interface damiao --channel COM5 ping --ids 1-14

  # 其他: --interface pcan --channel PCAN_USBBUS1 / --interface gs_usb --channel 0
  #       --interface seeedstudio --channel COM5  (带 0xAA 帧头的 "USB-CAN Analyzer")

  # 手动发任意一帧（用于对照手册里的命令）:
  python ht_can_test.py --interface slcan --channel COM5 send 0x8001 11 00 50 50 50 50 50 50

协议参考（来自公开资料，请以你手上的手册为准）:
  - 1 Mbps，扩展帧 (29 bit)
  - 发给电机 N 的 ID = 0x8000 | N（最高位表示要求回复）
  - ping/读状态: 17 01（回复 27 01 pos_L pos_H vel_L vel_H tqe_L tqe_H）
"""
import argparse
import time

import can

# 手册: 读状态必须用扩展帧 0x8000|id；ID 1~7 的电机用标准帧回复，8 及以上用扩展帧
PING_DATA = [0x17, 0x01]  # 读 位置/速度/力矩 (3 个 int16)，回复首字节 0x27
STATUS_DATA = [0x17, 0x01]


def fmt(msg: can.Message) -> str:
    kind = "EXT" if msg.is_extended_id else "STD"
    data = " ".join(f"{b:02X}" for b in msg.data)
    return f"{kind} ID=0x{msg.arbitration_id:X} DLC={msg.dlc} [{data}]"


class DaMiaoBus(can.BusABC):
    """达妙 USB2CAN 转接板（USB 虚拟串口，私有帧格式）。

    发送 30 字节: 55 AA 1E 03 | 发送次数 u32 | 间隔 u32 | 扩展帧标志 | CAN ID u32 | 0 | DLC | 0 0 | 数据[8] | 00
    接收 16 字节: AA | CMD(0x11=收到CAN帧) | 标志 | CAN ID u32 | 数据[8] | 55
    转接板的 CAN 波特率在达妙上位机里设置（出厂默认 1M），这里无法修改。
    """

    def __init__(self, channel, tty_baudrate=921600, **kw):
        import serial
        self.ser = serial.Serial(channel, tty_baudrate, timeout=0)
        self.buf = bytearray()
        self.raw = False  # --raw 时打印转接板原始字节
        self.channel_info = f"damiao:{channel}"
        super().__init__(channel=channel)

    def send(self, msg, timeout=None):
        data = bytes(msg.data).ljust(8, b"\0")
        f = (bytes([0x55, 0xAA, 0x1E, 0x03]) + (1).to_bytes(4, "little") + (10).to_bytes(4, "little")
             + bytes([1 if msg.is_extended_id else 0]) + msg.arbitration_id.to_bytes(4, "little")
             + bytes([0, len(msg.data), 0, 0]) + data + b"\0")
        self.ser.write(f)

    def _recv_internal(self, timeout):
        end = time.time() + (timeout if timeout is not None else 1e9)
        while True:
            self.buf += self.ser.read(256)
            while len(self.buf) >= 16:
                if self.buf[0] != 0xAA or self.buf[15] != 0x55:
                    del self.buf[0]
                    continue
                p = bytes(self.buf[:16]); del self.buf[:16]
                if p[1] != 0x11:
                    print(f"  [转接板] 非数据帧: {p.hex(' ')}")
                    continue
                cid = int.from_bytes(p[3:7], "little")
                if self.raw:
                    print(f"  [原始] {p.hex(' ')}")
                return can.Message(arbitration_id=cid, is_extended_id=cid > 0x7FF,
                                   data=p[7:15], timestamp=time.time()), False
            if time.time() >= end:
                return None, False
            time.sleep(0.001)

    def shutdown(self):
        super().shutdown()
        self.ser.close()


def open_bus(args) -> can.BusABC:
    if args.interface == "damiao":
        bus = DaMiaoBus(args.channel, tty_baudrate=args.tty_baud if args.tty_baud != 2_000_000 else 921600)
        bus.raw = args.raw
        print(f"已打开 达妙 USB2CAN {args.channel}（CAN 波特率以达妙上位机中的设置为准）")
        return bus
    kw = dict(interface=args.interface, channel=args.channel, bitrate=args.bitrate)
    if args.interface in ("slcan", "seeedstudio"):
        kw["tty_baudrate"] = args.tty_baud  # 串口波特率，与 CAN 波特率无关
    bus = can.Bus(**kw)
    print(f"已打开 {args.interface}:{args.channel}  CAN 波特率 {args.bitrate}")
    return bus


def send(bus, can_id: int, data, ext=True):
    msg = can.Message(arbitration_id=can_id, data=bytes(data), is_extended_id=ext)
    bus.send(msg)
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
            print(f"  ERR {fmt(msg)}  <- 错误帧：检查波特率/终端电阻/接线")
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


def cmd_listen(bus, args):
    print("被动监听中，Ctrl+C 退出（电机上电时可能会主动发帧）...")
    n = 0
    try:
        while True:
            msg = bus.recv(timeout=1.0)
            if msg:
                n += 1
                print(f"  RX  {fmt(msg)}")
    except KeyboardInterrupt:
        print(f"\n共收到 {n} 帧")


def cmd_ping(bus, args):
    found = {}
    for mid in parse_ids(args.ids):
        print(f"ping 电机 {mid}:")
        send(bus, 0x8000 | mid, PING_DATA)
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
              "-> 波特率 -> 转接板 interface 类型 -> 电机 ID 范围 -> 是否为 CAN-FD 版本")


def cmd_status(bus, args):
    send(bus, 0x8000 | args.id, STATUS_DATA)
    replies = collect(bus, args.timeout)
    if not replies:
        print("无回复")
    for r in replies:
        print(f"  RX  {fmt(r)}")
        d = r.data
        if len(d) >= 8 and d[0] == 0x27:  # 公开资料中的状态回复格式，未经验证
            pos = int.from_bytes(d[2:4], "little", signed=True)
            vel = int.from_bytes(d[4:6], "little", signed=True)
            tqe = int.from_bytes(d[6:8], "little", signed=True)
            print(f"      位置 {pos * 0.0001:.4f} 圈  速度 {vel * 0.00025:.4f} 圈/s  力矩原始值 {tqe}")


def cmd_send(bus, args):
    send(bus, int(args.can_id, 0), [int(b, 16) for b in args.data], ext=not args.std)
    replies = collect(bus, args.timeout)
    if not replies:
        print("无回复")
    for r in replies:
        print(f"  RX  {fmt(r)}")


STOP_DATA = [0x01, 0x00, 0x00]  # 写 int8 寄存器 0x00(模式)=0：停止，三相悬空
MAX_SPEED = 0.2                 # 软件限速（圈/s），防止误输入


def i16(v: int) -> bytes:
    return int(v).to_bytes(2, "little", signed=True)


def cmd_vel(bus, args):
    """位置速度最大力矩模式 07 35：vel, tqe, pos=0x8000(不限位置) -> 匀速转动。"""
    if abs(args.speed) > MAX_SPEED:
        raise SystemExit(f"速度 {args.speed} 超过软件限速 {MAX_SPEED} 圈/s，请改小或修改 MAX_SPEED")
    ids = parse_ids(args.ids)
    vel = round(args.speed / 0.00025)          # 单位 0.00025 圈/s
    data = [0x07, 0x35] + list(i16(vel) + i16(args.tqe)) + [0x00, 0x80]  # pos = 0x8000
    print(f"电机 {ids} 以 {args.speed} 圈/s 转动 {args.duration}s，力矩上限原始值 {args.tqe}，Ctrl+C 立即停止")
    try:
        end, last = time.time() + args.duration, 0
        while time.time() < end:
            for mid in ids:
                bus.send(can.Message(arbitration_id=0x8000 | mid, data=bytes(data), is_extended_id=True))
                bus.send(can.Message(arbitration_id=0x8000 | mid, data=bytes(STATUS_DATA), is_extended_id=True))
            replies = collect(bus, 0.05)  # 约 20Hz 持续发送
            if time.time() - last > 0.5:   # 每 0.5s 打印一次反馈
                last = time.time()
                for r in replies:
                    d = r.data
                    if len(d) >= 8 and d[0] == 0x27:
                        mid = r.arbitration_id >> 8 if not r.is_extended_id else (r.arbitration_id >> 8) & 0x7F
                        print(f"  电机{mid}: 位置 {int.from_bytes(d[2:4], 'little', signed=True) * 0.0001:+.4f} 圈  "
                              f"速度 {int.from_bytes(d[4:6], 'little', signed=True) * 0.00025:+.4f} 圈/s")
    except KeyboardInterrupt:
        print("\n用户中断")
    finally:
        zero = bytes([0x07, 0x35]) + i16(0) + i16(args.tqe) + bytes([0x00, 0x80])  # 先给速度 0
        for _ in range(5):
            for mid in ids:
                bus.send(can.Message(arbitration_id=0x8000 | mid, data=zero, is_extended_id=True))
            time.sleep(0.02)
        for _ in range(3):
            for mid in ids:
                bus.send(can.Message(arbitration_id=0x8000 | mid, data=bytes(STOP_DATA), is_extended_id=True))
            time.sleep(0.02)
        collect(bus, 0.1)
        print(f"已向电机 {ids} 发送停止命令 {' '.join(f'{b:02X}' for b in STOP_DATA)}")


def cmd_stop(bus, args):
    for mid in parse_ids(args.ids):
        send(bus, 0x8000 | mid, STOP_DATA)
    collect(bus, 0.1)


def main():
    p = argparse.ArgumentParser(description="高擎电机 CAN 通信测试")
    p.add_argument("--interface", default="damiao", help="接口: damiao/slcan/pcan/gs_usb/seeedstudio/...")
    p.add_argument("--channel", default="COM5", help="如 COM5、PCAN_USBBUS1、0")
    p.add_argument("--bitrate", type=int, default=1_000_000, help="CAN 波特率，默认 1M")
    p.add_argument("--tty-baud", type=int, default=2_000_000, help="串口类转接板的串口波特率")
    p.add_argument("--timeout", type=float, default=0.2, help="每次等待回复的秒数")
    p.add_argument("--raw", action="store_true", help="打印达妙转接板的原始串口字节")
    sub = p.add_subparsers(dest="cmd", required=True)

    sub.add_parser("listen", help="被动监听总线")
    sp = sub.add_parser("ping", help="按 ID 扫描电机")
    sp.add_argument("--ids", default="1-14", help="如 1-14 或 1,2,5")
    ss = sub.add_parser("status", help="读一个电机的状态")
    ss.add_argument("--id", type=lambda s: int(s, 0), default=1)
    sr = sub.add_parser("send", help="发送任意一帧")
    sr.add_argument("can_id", help="如 0x8001")
    sr.add_argument("data", nargs="*", help="十六进制字节，如 11 00 50")
    sr.add_argument("--std", action="store_true", help="用标准帧(11 bit)")

    sv = sub.add_parser("vel", help="低速匀速转动，结束后自动停止")
    sv.add_argument("--ids", default="1", help="如 1 或 1-6")
    sv.add_argument("--speed", type=float, default=0.05, help="圈/s，默认 0.05（20 秒一圈），可为负")
    sv.add_argument("--tqe", type=int, default=1000, help="最大力矩原始值，1000 约 0.1Nm（手册示例）")
    sv.add_argument("--duration", type=float, default=3.0, help="转动秒数")
    sst = sub.add_parser("stop", help="停止电机（三相悬空）")
    sst.add_argument("--ids", default="1-6")

    args = p.parse_args()
    bus = open_bus(args)
    try:
        {"listen": cmd_listen, "ping": cmd_ping, "status": cmd_status, "send": cmd_send,
         "vel": cmd_vel, "stop": cmd_stop}[args.cmd](bus, args)
    finally:
        bus.shutdown()


if __name__ == "__main__":
    main()
