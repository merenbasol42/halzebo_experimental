"""tamr'ı ayağa kaldırır. Gerçek robotta da simülasyonda da aynı dosya çalışır; simülasyonda
onu tamr_gazebo'nun sim.launch.py dosyası çağırır.

Örnekler::

    ros2 launch tamr_bringup robot.launch.py port:=/dev/ttyACM0
    ros2 launch tamr_bringup robot.launch.py slam:=true
    ros2 launch tamr_bringup robot.launch.py nav:=true map:=/yol/harita.yaml
    ros2 launch tamr_bringup robot.launch.py slam:=true nav:=true

Lidarın sürücüsü burada yoktur: robota takılan lidarın kendi sürücüsü, lidar_link çerçevesinde
/scan yayınlamalıdır. Simülasyonda bunu Gazebo yapar.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    AndSubstitution,
    IfElseSubstitution,
    LaunchConfiguration,
    NotSubstitution,
    OrSubstitution,
)
from launch_ros.actions import Node, SetParameter

SHARE = Path(get_package_share_directory("tamr_bringup"))
ROOM_MAP = Path(get_package_share_directory("tamr_navigation")) / "maps" / "room.yaml"


def include(package, name, *arguments, condition=None):
    path = Path(get_package_share_directory(package)) / "launch" / name
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(path)),
        launch_arguments={
            argument: LaunchConfiguration(argument)
            for argument in ("use_sim_time", *arguments)}.items(),
        condition=condition)


def switch(name, description, default="false"):
    return DeclareLaunchArgument(
        name, default_value=default, choices=["true", "false"], description=description)


def generate_launch_description():
    slam, nav = LaunchConfiguration("slam"), LaunchConfiguration("nav")

    return LaunchDescription([
        DeclareLaunchArgument(
            "port", default_value="/dev/ttyACM0", description="MCU'nun seri portu"),
        DeclareLaunchArgument(
            "mcu_config", default_value="",
            description="Yalnızca simülasyonda: halzebo.yaml'ın yolu"),
        switch("slam", "true ise harita çıkarılır"),
        switch("nav", "true ise Nav2 açılır; slam kapalıysa kayıtlı haritada"),
        DeclareLaunchArgument(
            "map", default_value=str(ROOM_MAP),
            description="nav:=true slam:=false iken kullanılan haritanın .yaml dosyası"),
        switch("rviz", "RViz açılsın mı"),
        switch("use_sim_time", "Simülasyon saati kullanılsın mı"),
        SetParameter(name="use_sim_time", value=LaunchConfiguration("use_sim_time")),

        include("tamr_description", "description.launch.py", "mcu_config", "port"),
        include("tamr_base", "base.launch.py", "port"),
        include("tamr_slam", "slam.launch.py", condition=IfCondition(slam)),
        include("tamr_navigation", "localization.launch.py", "map",
                condition=IfCondition(AndSubstitution(nav, NotSubstitution(slam)))),
        include("tamr_navigation", "navigation.launch.py", condition=IfCondition(nav)),
        Node(
            package="rviz2",
            executable="rviz2",
            # map çerçevesi yalnızca SLAM ya da AMCL çalışırken vardır
            arguments=["-d", str(SHARE / "rviz" / "tamr.rviz"),
                       "-f", IfElseSubstitution(OrSubstitution(slam, nav), "map", "odom")],
            condition=IfCondition(LaunchConfiguration("rviz")),
        ),
    ])
