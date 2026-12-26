"""Harita çıkarır: /scan ve odometriden /map ve map -> odom dönüşümü.

Haritayı kaydetmek için::

    ros2 run nav2_map_server map_saver_cli -f <dosya adı>
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

CONFIG = Path(get_package_share_directory("tamr_slam")) / "config" / "slam_toolbox.yaml"
SLAM_TOOLBOX = Path(get_package_share_directory("slam_toolbox"))


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "use_sim_time", default_value="false", choices=["true", "false"],
            description="Simülasyon saati kullanılsın mı"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(SLAM_TOOLBOX / "launch" / "online_async_launch.py")),
            launch_arguments={
                "slam_params_file": str(CONFIG),
                "use_sim_time": LaunchConfiguration("use_sim_time"),
            }.items(),
        ),
    ])
