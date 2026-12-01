#!/usr/bin/env python3
"""仅提供 IMU 状态；不提供电机控制或虚构关节反馈。
调用方需先 rclpy.init()；本对象用独立 executor 后台接收消息。
"""
import copy
import json
import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import String


class RobotInterface:
    def __init__(self, imu_timeout_sec=0.1, status_timeout_sec=0.35,
                 imu_topic='/imu/data_raw', status_topic='/imu/status'):
        if imu_timeout_sec <= 0 or status_timeout_sec <= 0:
            raise ValueError('超时阈值必须大于零')
        self.imu_timeout = imu_timeout_sec
        self.status_timeout = status_timeout_sec
        self._lock = threading.Lock()
        self._imu = None
        self._imu_time = None
        self._status = None
        self._status_time = None
        self._closed = False
        self._node = Node('robot_imu_interface')
        self._node.create_subscription(Imu, imu_topic, self._on_imu, qos_profile_sensor_data)
        self._node.create_subscription(String, status_topic, self._on_status, 10)
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self._node)
        self._thread = threading.Thread(target=self._executor.spin, daemon=True)
        self._thread.start()

    def _on_imu(self, msg):
        received = time.monotonic_ns()
        data = {
            'linear_acceleration': [msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z],
            'angular_velocity': [msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z],
            'frame_id': msg.header.frame_id,
            'orientation': None if msg.orientation_covariance[0] == -1 else
                [msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w],
            'source_stamp_ros_ns': msg.header.stamp.sec * 1000000000 + msg.header.stamp.nanosec,
        }
        with self._lock:
            self._imu, self._imu_time = data, received

    def _on_status(self, msg):
        try:
            status = json.loads(msg.data)
            if not isinstance(status, dict) or type(status.get('connected')) is not bool or type(status.get('valid')) is not bool:
                return
        except (ValueError, TypeError):
            return
        with self._lock:
            self._status = status
            self._status_time = time.monotonic_ns()

    def read_state(self):
        """立即返回缓存快照；过期数据保留供诊断，上层必须检查 imu_valid。
        imu_receive_time_ns 是本订阅端接收时刻；非设备采样时刻。
        source_stamp_ros_ns 来自发布端主控接收时间，不能与单调时钟相减。
        """
        with self._lock:
            now = time.monotonic_ns()
            imu = copy.deepcopy(self._imu)
            status = copy.deepcopy(self._status)
            received = self._imu_time
            status_received = self._status_time
            closed = self._closed
        age = None if received is None else (now - received) / 1e9
        status_age = None if status_received is None else (now - status_received) / 1e9
        faults = []
        if closed:
            faults.append('interface_closed')
        if not rclpy.ok() or not self._thread.is_alive():
            faults.append('receiver_not_running')
        if age is None:
            faults.append('imu_not_received')
        elif age > self.imu_timeout:
            faults.append('imu_timeout')
        if status_age is None:
            faults.append('status_not_received')
        elif status_age > self.status_timeout:
            faults.append('status_timeout')
        if status is not None:
            if not status['connected']:
                faults.append('imu_disconnected')
            if not status['valid']:
                faults.append('source_imu_invalid')
        orientation_faults = []
        if imu is None or imu['orientation'] is None:
            orientation_faults.append('orientation_unavailable')
        if status is None or status.get('orientation_valid') is not True:
            orientation_faults.append('source_orientation_invalid')
        orientation_valid = not faults and not orientation_faults
        return {'imu': imu, 'orientation_valid': orientation_valid,
                'orientation_faults': orientation_faults, 'imu_receive_time_ns': received,
                'imu_age_sec': age, 'imu_valid': not faults,
                'imu_status': status, 'imu_status_age_sec': status_age,
                'faults': faults}

    def close(self):
        with self._lock:
            if self._closed:
                return
            self._closed = True
        self._executor.shutdown()
        self._thread.join()
        self._node.destroy_node()


def main():
    rclpy.init()
    robot = RobotInterface()
    try:
        while rclpy.ok():
            print(json.dumps(robot.read_state(), ensure_ascii=False), flush=True)
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass
    finally:
        robot.close()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
