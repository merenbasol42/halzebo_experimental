"""Kayıtlı bir haritada robotun yerini bulur (AMCL): /map ve map -> odom dönüşümü."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter

SHARE = Path(get_package_share_directory("tamr_navigation"))
CONFIG = str(SHARE / "config" / "nav2.yaml")


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "map", default_value=str(SHARE / "maps" / "room.yaml"),
            description="Haritanın .yaml dosyası"),
        DeclareLaunchArgument(
            "use_sim_time", default_value="false", choices=["true", "false"],
            description="Simülasyon saati kullanılsın mı"),
        SetParameter(name="use_sim_time", value=LaunchConfiguration("use_sim_time")),
        Node(
            package="nav2_map_server",
            executable="map_server",
            parameters=[CONFIG, {"yaml_filename": LaunchConfiguration("map")}],
            output="screen",
        ),
        Node(
            package="nav2_amcl",
            executable="amcl",
            parameters=[CONFIG],
            output="screen",
        ),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_localization",
            parameters=[{"autostart": True, "node_names": ["map_server", "amcl"]}],
            output="screen",
        ),
    ])
