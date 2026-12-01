#!/usr/bin/env python3
"""
测试各电机是否支持 FDCAN 运控模式（MIT，模式 21）。

做法：给每个电机发运控指令（kp=0, kd=KD, 目标速度 VEL），持续 DURATION 秒，
看回复里的模式是不是 21、有没有“拒绝写寄存器”的错误、位置有没有变化。
运控指令会改写位置环 Kp/Kd 寄存器（0x2B/0x2C），测试前先读出原值，结束后写回，再发停止。

用法: python3 mit_test.py [--ids 1-6] [--kd 5] [--vel 0.05] [--duration 2] [--port /dev/ttyACM0]
"""
import argparse
import glob
import struct
import time

import serial

FD_LENGTHS = (0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64)
QUERY = bytes.fromhex("180400110f")  # 读 int32 模式/位置/速度/力矩 + int8 错误码


def pad(d: bytes) -> bytes:
    return d + b"\x50" * (next(n for n in FD_LENGTHS if n >= len(d)) - len(d))


def i32(v: float) -> bytes:
    return struct.pack("<i", int(round(v)))


class Port:
    def __init__(self, dev):
        self.s = serial.Serial(dev, timeout=0)
        self.s.reset_input_buffer()

    def transact(self, frames, timeout=0.05):
        """frames: [(motor_id, data)]，返回 {motor_id: 回复数据}。"""
        self.s.read(65536)
        for mid, d in frames:
            self.s.write(f"can send {0x8000 | mid:x} {pad(d).hex()} BF\n".encode())
        want, out, buf, end = {m for m, _ in frames}, {}, b"", time.time() + timeout
        while want - out.keys() and time.time() < end:
            buf += self.s.read(65536)
            *lines, buf = buf.split(b"\n")
            for line in lines:
                p = line.decode(errors="replace").split()
                if len(p) >= 3 and p[0] == "rcv":
                    out[(int(p[1], 16) >> 8) & 0x7F] = bytes.fromhex(p[2])
            time.sleep(0.001)
        return out


def parse(d: bytes):
    """解析回复，返回 dict(mode, pos, vel, tqe, fault, errors)。"""
    r, i = {"errors": []}, 0
    while i < len(d):
        c = d[i]
        if c == 0x50:
            i += 1
        elif c in (0x30, 0x31):  # 寄存器写/读错误: 寄存器 错误码
            r["errors"].append(("写" if c == 0x30 else "读", d[i + 1], d[i + 2]))
            i += 3
        elif c >> 4 == 2:
            t, n = (c >> 2) & 3, c & 3
            if n == 0:
                n, addr, i = d[i + 1], d[i + 2], i + 3
            else:
                addr, i = d[i + 1], i + 2
            size, fmt = [(1, "b"), (2, "h"), (4, "i"), (4, "f")][t]
            vals = struct.unpack_from(f"<{n}{fmt}", d, i)
            i += n * size
            for k, v in enumerate(vals):
                a = addr + k
                if a == 0x00: r["mode"] = v & 0xFF
                elif a == 0x01: r["pos"] = v / 1e5 if t == 2 else v
                elif a == 0x02: r["vel"] = v / 1e5 if t == 2 else v
                elif a == 0x03: r["tqe"] = v / 1e3 if t == 2 else v
                elif a == 0x0F: r["fault"] = v & 0xFF
                elif a in (0x2B, 0x2C): r[f"r{a:02x}"] = v
        else:
            break
    return r


def parse_ids(text):
    ids = []
    for part in text.split(","):
        a, _, b = part.partition("-")
        ids += range(int(a), int(b or a) + 1)
    return ids


def main():
    ap = argparse.ArgumentParser(description="测试电机是否支持 FDCAN 运控模式")
    ap.add_argument("--ids", default="1-6")
    ap.add_argument("--kd", type=float, default=5.0, help="速度系数，力矩 = kd × 速度偏差")
    ap.add_argument("--vel", type=float, default=0.05, help="目标速度 圈/s")
    ap.add_argument("--duration", type=float, default=2.0)
    ap.add_argument("--port", default=(sorted(glob.glob("/dev/serial/by-id/*fdcanusb*")) or ["/dev/ttyACM0"])[0])
    a = ap.parse_args()
    if abs(a.vel) > 0.2 or a.kd > 10:
        raise SystemExit("为安全起见限制 |vel| <= 0.2 圈/s、kd <= 10")
    ids, port = parse_ids(a.ids), Port(a.port)

    # 1. 读原始 Kp/Kd（float）和起始状态
    saved, start = {}, {}
    for mid, d in port.transact([(m, bytes.fromhex("1e2b")) for m in ids]).items():
        r = parse(d)
        if "r2b" in r:
            saved[mid] = (r["r2b"], r["r2c"])
    for mid, d in port.transact([(m, QUERY) for m in ids]).items():
        start[mid] = parse(d)
    for m in ids:
        print(f"电机{m}: 起始位置 {start.get(m, {}).get('pos', float('nan')):+.4f} 圈  原 Kp/Kd = {saved.get(m)}")
    missing = [m for m in ids if m not in saved or m not in start]
    if missing:
        raise SystemExit(f"电机 {missing} 读不到 Kp/Kd 或状态，未开始测试")

    # 2. 发运控指令
    print(f"\n发送运控指令 kp=0 kd={a.kd} vel={a.vel} 圈/s，持续 {a.duration}s ...")
    last, first_reply = {}, {}
    try:
        end = time.time() + a.duration
        while time.time() < end:
            frames = []
            for m in ids:
                cmd = (bytes.fromhex("010015")                                           # 模式 = 21（运控）
                       + bytes([0x0B, 0x20]) + i32(start[m]["pos"] * 1e5) + i32(a.vel * 1e5) + i32(0)  # pos vel tqe
                       + bytes([0x0A, 0x2B]) + i32(0) + i32(a.kd * 1e3)                  # kp kd
                       + QUERY)
                frames.append((m, cmd))
            for mid, d in port.transact(frames).items():
                last[mid] = parse(d)
                first_reply.setdefault(mid, last[mid])
            time.sleep(0.02)
    finally:
        # 3. 恢复 Kp/Kd，停止
        for _ in range(3):
            port.transact([(m, bytes.fromhex("0e2b") + struct.pack("<2f", *saved[m]) + bytes.fromhex("010000") + QUERY)
                           for m in ids])
            time.sleep(0.02)
        restored = {m: parse(d) for m, d in port.transact([(m, bytes.fromhex("1e2b")) for m in ids]).items()}

    # 4. 结果
    print("\n==== 结果 ====")
    for m in ids:
        r, f = last.get(m, {}), first_reply.get(m, {})
        moved = r.get("pos", 0) - start[m]["pos"]
        errs = f.get("errors", []) + r.get("errors", [])
        ok = r.get("mode") == 21 and not errs
        print(f"电机{m}: 运行中模式 {r.get('mode')}  位置变化 {moved:+.4f} 圈  末速度 {r.get('vel', float('nan')):+.4f} 圈/s  "
              f"力矩 {r.get('tqe', float('nan')):+.3f} Nm  错误码 {r.get('fault')}"
              + (f"  电机拒绝: {errs}" if errs else "")
              + f"  -> {'支持运控' if ok else '不支持'}")
        rr = restored.get(m, {})
        if (rr.get("r2b"), rr.get("r2c")) != saved[m]:
            print(f"   !! 电机{m} Kp/Kd 恢复后为 {rr.get('r2b')}/{rr.get('r2c')}，原值 {saved[m]}，请检查")


if __name__ == "__main__":
    main()
