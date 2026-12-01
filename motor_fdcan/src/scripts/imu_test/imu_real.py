#!/usr/bin/env python3
"""IM10A: 主控接收时间；原始传感器坐标系；不发送设备配置命令。"""
import json
import math
import struct
import time

import serial
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import String


class ImuReal(Node):
    def __init__(self):
        super().__init__('imu_real')
        for key, value in [('port', '/dev/ttyUSB0'), ('baud', 115200),
                           ('frame_id', 'imu_link'), ('timeout_sec', 0.1)]:
            self.declare_parameter(key, value)
        self.timeout = float(self.get_parameter('timeout_sec').value)
        if self.timeout <= 0:
            raise ValueError('timeout_sec 必须大于零')
        self.pub = self.create_publisher(Imu, '/imu/data_raw', qos_profile_sensor_data)
        self.status_pub = self.create_publisher(String, '/imu/status', 10)
        self.angle = None
        self.buffer = bytearray()
        self.pending = {}
        self.last = {}
        self.frames = {'acc': 0, 'gyro': 0, 'angle': 0}
        self.bad_checksums = 0
        self.published = 0
        self.connected = False
        self.ser = None
        self.next_open = 0.0
        self.create_timer(0.002, self.poll)
        self.create_timer(0.1, self.status)

    def poll(self):
        now = time.monotonic()
        if self.ser is None:
            if now < self.next_open:
                return
            self.next_open = now + 1.0
            try:
                self.ser = serial.Serial(self.get_parameter('port').value,
                                         self.get_parameter('baud').value, timeout=0)
                self.connected = True
                self.get_logger().info('串口已打开；等待真实加速度及角速度')
            except (serial.SerialException, OSError) as exc:
                self.get_logger().warning(str(exc))
            return
        try:
            chunk = self.ser.read(min(self.ser.in_waiting, 4096))
        except (serial.SerialException, OSError) as exc:
            self.get_logger().error(str(exc))
            self.ser.close()
            self.ser = None
            self.connected = False
            self.pending.clear()
            self.angle = None
            self.last.clear()
            self.buffer.clear()
            return
        if not chunk:
            return
        received = time.monotonic()
        stamp = self.get_clock().now().to_msg()
        self.buffer.extend(chunk)
        while len(self.buffer) >= 2:
            if self.buffer[0] != 0x55 or not 0x50 <= self.buffer[1] <= 0x5A:
                del self.buffer[0]
                continue
            if len(self.buffer) < 11:
                break
            frame = bytes(self.buffer[:11])
            if sum(frame[:10]) & 0xFF != frame[10]:
                self.bad_checksums += 1
                del self.buffer[0]
                continue
            del self.buffer[:11]
            kind = frame[1]
            if kind == 0x53:
                self.angle = (tuple(v / 32768 * math.pi for v in
                                    struct.unpack('<hhh', frame[2:8])), received)
                self.frames['angle'] += 1
                continue
            if kind not in (0x51, 0x52):
                continue
            name = 'acc' if kind == 0x51 else 'gyro'
            scale = 16 * 9.80665 if kind == 0x51 else 2000 * math.pi / 180
            values = tuple(v / 32768 * scale for v in struct.unpack('<hhh', frame[2:8]))
            self.frames[name] += 1
            self.last[name] = received
            self.pending[name] = (values, received)
            if len(self.pending) != 2:
                continue
            if received - min(v[1] for v in self.pending.values()) > self.timeout:
                self.pending = {name: (values, received)}
                continue
            msg = Imu()
            msg.header.stamp = stamp
            msg.header.frame_id = self.get_parameter('frame_id').value
            msg.orientation_covariance[0] = -1.0
            if self.angle is not None and received - self.angle[1] <= self.timeout:
                r, p, y = self.angle[0]
                cr, sr = math.cos(r/2), math.sin(r/2)
                cp, sp = math.cos(p/2), math.sin(p/2)
                cy, sy = math.cos(y/2), math.sin(y/2)
                msg.orientation.x = sr*cp*cy - cr*sp*sy
                msg.orientation.y = cr*sp*cy + sr*cp*sy
                msg.orientation.z = cr*cp*sy - sr*sp*cy
                msg.orientation.w = cr*cp*cy + sr*sp*sy
                # 与厂家示例一致；全零协方差表示噪声未知。
                msg.orientation_covariance[0] = 0.0
            a = self.pending['acc'][0]
            g = self.pending['gyro'][0]
            msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = a
            msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = g
            self.pub.publish(msg)
            self.published += 1
            self.pending.clear()

    def status(self):
        now = time.monotonic()
        ages = {k: now - self.last[k] if k in self.last else None for k in ('acc', 'gyro')}
        valid = self.connected and all(a is not None and a <= self.timeout for a in ages.values())
        orientation_age = None if self.angle is None else now - self.angle[1]
        orientation_valid = valid and orientation_age is not None and orientation_age <= self.timeout
        msg = String()
        msg.data = json.dumps(dict(connected=self.connected, valid=valid,
                                  age_sec=ages, frames=self.frames,
                                  orientation_valid=orientation_valid,
                                  orientation_age_sec=orientation_age,
                                  orientation_convention='vendor_RzRyRx_xyzw',
                                  orientation_accuracy_verified=False,
                                  published=self.published, bad_checksums=self.bad_checksums))
        self.status_pub.publish(msg)


def main():
    rclpy.init()
    node = ImuReal()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.ser is not None:
            node.ser.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
