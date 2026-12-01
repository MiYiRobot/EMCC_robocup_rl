import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_cfg = os.path.join(get_package_share_directory("ht_fdcan_motor"), "config", "motors.yaml")
    # imu_default_cfg = os.path.join(get_package_share_directory("hiwonder_imu"), "config", "imu.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("params_file", default_value=default_cfg, description="电机参数文件"),
        DeclareLaunchArgument("test_mode", default_value="status", description="status / vel / stop"),
        # DeclareLaunchArgument("imu_params_file", default_value=imu_default_cfg, description="IMU 参数文件"),
        # DeclareLaunchArgument("imu_port", default_value="/dev/ttyUSB0", description="IMU 串口"),
        # Node(
        #     package="hiwonder_imu",
        #     executable="imu_test_node",
        #     name="hiwonder_imu",
        #     output="screen",
        #     emulate_tty=True,
        #     parameters=[LaunchConfiguration("imu_params_file"), {"port": LaunchConfiguration("imu_port")}],
        # ),
        Node(
            package="ht_fdcan_motor",
            executable="motor_test_node",
            name="ht_fdcan_motor",
            output="screen",
            parameters=[LaunchConfiguration("params_file"), {"test_mode": LaunchConfiguration("test_mode")}],
        ),
    ])
