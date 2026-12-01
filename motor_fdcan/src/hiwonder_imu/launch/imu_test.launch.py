import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_cfg = os.path.join(get_package_share_directory("hiwonder_imu"), "config", "imu.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("params_file", default_value=default_cfg, description="IMU 参数文件"),
        DeclareLaunchArgument("port", default_value="/dev/ttyUSB0", description="IMU 串口"),
        Node(
            package="hiwonder_imu",
            executable="imu_test_node",
            name="hiwonder_imu",
            output="screen",
            emulate_tty=True,
            parameters=[LaunchConfiguration("params_file"), {"port": LaunchConfiguration("port")}],
        ),
    ])
