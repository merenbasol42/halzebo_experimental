"""MCU sürücüsü ve odometri. Tek başına da açılabilir:

    ros2 launch tamr_base base.launch.py port:=/dev/ttyACM0
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter

CONFIG = str(Path(get_package_share_directory("tamr_base")) / "config" / "base.yaml")


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "port", default_value="/dev/ttyACM0", description="MCU'nun seri portu"),
        DeclareLaunchArgument(
            "use_sim_time", default_value="false", choices=["true", "false"],
            description="Simülasyon saati kullanılsın mı"),
        SetParameter(name="use_sim_time", value=LaunchConfiguration("use_sim_time")),
        Node(
            package="tamr_base",
            executable="base_driver",
            parameters=[CONFIG, {"port": LaunchConfiguration("port")}],
            output="screen",
        ),
        Node(
            package="tamr_base",
            executable="odometry",
            parameters=[CONFIG],
            output="screen",
        ),
    ])
