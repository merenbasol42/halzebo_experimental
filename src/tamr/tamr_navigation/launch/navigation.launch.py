"""Nav2: hedefe (goal_pose ya da navigate_to_pose) yol planlar ve robotu cmd_vel ile sürer.

Haritayı ve map -> odom dönüşümünü başkası yayınlamalıdır: localization.launch.py ya da
tamr_slam. nav2_bringup kullanılmaz; yalnızca gereken düğümler açılır.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter

CONFIG = str(Path(get_package_share_directory("tamr_navigation")) / "config" / "nav2.yaml")

# (paket, çalıştırılabilir dosya); düğümlerin adları da dosyalarınkiyle aynıdır
SERVERS = [
    ("nav2_controller", "controller_server"),
    ("nav2_planner", "planner_server"),
    ("nav2_behaviors", "behavior_server"),
    ("nav2_bt_navigator", "bt_navigator"),
]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "use_sim_time", default_value="false", choices=["true", "false"],
            description="Simülasyon saati kullanılsın mı"),
        SetParameter(name="use_sim_time", value=LaunchConfiguration("use_sim_time")),
        *[Node(package=package, executable=executable, parameters=[CONFIG], output="screen")
          for package, executable in SERVERS],
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_navigation",
            parameters=[{"autostart": True,
                         "node_names": [executable for _, executable in SERVERS]}],
            output="screen",
        ),
    ])
