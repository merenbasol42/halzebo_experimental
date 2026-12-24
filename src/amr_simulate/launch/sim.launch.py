"""AMR'yi Gazebo'da başlatır.

Örnekler::

    ros2 launch amr_simulate sim.launch.py
    ros2 launch amr_simulate sim.launch.py drive:=halzebo
    ros2 launch amr_simulate sim.launch.py nvidia:=true
    ros2 launch amr_simulate sim.launch.py headless:=true rviz:=false
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node, SetParameter
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory("amr_simulate")
    description_share = get_package_share_directory("amr_description")
    ros_gz_share = get_package_share_directory("ros_gz_sim")

    urdf = os.path.join(description_share, "urdf", "amr.urdf.xacro")
    robot_description = ParameterValue(
        Command(["xacro ", urdf, " drive:=", LaunchConfiguration("drive")]),
        value_type=str,
    )
    world = PathJoinSubstitution([share, "worlds", LaunchConfiguration("world")])
    server_only = PythonExpression([
        "'-s --headless-rendering ' if '", LaunchConfiguration("headless"),
        "' == 'true' else ''",
    ])

    nvidia = IfCondition(LaunchConfiguration("nvidia"))

    return LaunchDescription([
        DeclareLaunchArgument(
            "drive", default_value="gz", choices=["gz", "halzebo"],
            description="Tekerlekleri süren eklenti"),
        DeclareLaunchArgument(
            "world", default_value="room.sdf",
            description="worlds/ altındaki dünya dosyası"),
        DeclareLaunchArgument(
            "headless", default_value="false", choices=["true", "false"],
            description="true ise Gazebo arayüzü açılmaz"),
        DeclareLaunchArgument(
            "rviz", default_value="true", choices=["true", "false"],
            description="RViz açılsın mı"),

        DeclareLaunchArgument(
            "nvidia", default_value="false", choices=["true", "false"],
            description="true ise Gazebo ve RViz NVIDIA kartında çizilir (PRIME offload)"),

        # Süreçler ortamı başlarken okur; bu yüzden hepsinden önce gelmeli.
        SetEnvironmentVariable("__NV_PRIME_RENDER_OFFLOAD", "1", condition=nvidia),
        SetEnvironmentVariable("__GLX_VENDOR_LIBRARY_NAME", "nvidia", condition=nvidia),

        SetParameter(name="use_sim_time", value=True),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(ros_gz_share, "launch", "gz_sim.launch.py")),
            launch_arguments={
                "gz_args": ["-r -v 3 ", server_only, world],
                "on_exit_shutdown": "true",
            }.items(),
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": robot_description}],
        ),
        Node(
            package="ros_gz_sim",
            executable="create",
            arguments=["-topic", "robot_description", "-name", "amr", "-z", "0.02"],
            output="screen",
        ),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            parameters=[{
                "config_file": os.path.join(share, "config", "bridge.yaml"),
            }],
            output="screen",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", os.path.join(description_share, "rviz", "amr.rviz")],
            condition=IfCondition(LaunchConfiguration("rviz")),
        ),
    ])
