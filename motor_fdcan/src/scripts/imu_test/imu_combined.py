#!/usr/bin/env python3
"""一个进程启动真实IMU驱动和缓存接口；不包含电机反馈或控制。"""
import json
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions

from imu_real import ImuReal
from robot_interface import RobotInterface


def main():
    # Ctrl+C先进入finally清理两个接收循环，再关闭共享ROS context。
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    driver = None
    robot = None
    executor = SingleThreadedExecutor()
    try:
        driver = ImuReal()
        executor.add_node(driver)
        robot = RobotInterface()
        next_print = 0.0
        while rclpy.ok():
            executor.spin_once(timeout_sec=0.02)
            now = time.monotonic()
            if now >= next_print:
                print(json.dumps(robot.read_state(), ensure_ascii=False), flush=True)
                next_print = now + 0.5
    except KeyboardInterrupt:
        pass
    finally:
        if robot is not None:
            robot.close()
        executor.shutdown()
        if driver is not None:
            if driver.ser is not None:
                driver.ser.close()
            driver.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
