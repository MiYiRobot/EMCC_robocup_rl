import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_cfg = os.path.join(get_package_share_directory("gamepad_driver"), "config", "gamepad.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("params_file", default_value=default_cfg, description="手柄参数文件"),
        DeclareLaunchArgument("device", default_value="", description="手柄设备，空 = 自动查找"),
        DeclareLaunchArgument("layout", default_value="auto", description="auto / standard / generic"),
        Node(
            package="gamepad_driver",
            executable="gamepad_test_node",
            name="gamepad_driver",
            output="screen",
            emulate_tty=True,
            parameters=[LaunchConfiguration("params_file"),
                        {"device": LaunchConfiguration("device"), "layout": LaunchConfiguration("layout")}],
        ),
    ])
