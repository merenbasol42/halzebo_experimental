"""Kasva'yı, tekerleklerini Gazebo ya da Halzebo sürerek simülasyonda başlatır.

Dünyalar, köprü ayarı ve RViz düzeni kasva_simulate paketindendir::

    ros2 launch kasva_halzebo gazebo.launch.py
    ros2 launch kasva_halzebo gazebo.launch.py drive:=gz world:=factory
    ros2 launch kasva_halzebo gazebo.launch.py headless:=true rviz:=false
"""

import os
from pathlib import Path
import tempfile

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
    EnvironmentVariable,
    EqualsSubstitution,
    IfElseSubstitution,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node, SetParameter
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import ExecutableInPackage

KASVA = Path(get_package_share_directory("kasva_simulate"))
KASVA_URDF = Path(get_package_share_directory("kasva_description")) / "urdf" / "kasva.urdf.xacro"

# Her çalıştırmada ayrı yol: aynı anda açık iki simülasyon birbirinin portunu almasın
SERIAL_PORT = str(Path(tempfile.gettempdir()) / f"kasva-mcu-{os.getpid()}")

NVIDIA_ENV = {
    "__NV_PRIME_RENDER_OFFLOAD": "1",
    "__GLX_VENDOR_LIBRARY_NAME": "nvidia",
    # Kamera ve lidar EGL ile çizilir
    "__EGL_VENDOR_LIBRARY_FILENAMES": "/usr/share/glvnd/egl_vendor.d/10_nvidia.json",
}


def generate_launch_description():
    worlds = sorted(file.stem for file in (KASVA / "worlds").glob("*.sdf"))

    use_halzebo = EqualsSubstitution(LaunchConfiguration("drive"), "halzebo")
    nvidia = IfCondition(LaunchConfiguration("nvidia"))
    server_only = IfElseSubstitution(
        LaunchConfiguration("headless"), "-s --headless-rendering ", "")

    # drive:=gz iken Kasva'nın kendi URDF'i hiç değişmeden kullanılır
    robot_description = Command([IfElseSubstitution(
        use_halzebo,
        [ExecutableInPackage("kasva_urdf.py", "kasva_halzebo"), " --serial ", SERIAL_PORT],
        f"xacro {KASVA_URDF}")])

    return LaunchDescription([
        DeclareLaunchArgument(
            "drive", default_value="halzebo", choices=["halzebo", "gz"],
            description="Tekerlekleri kim sürüyor: MCU kodu (halzebo) ya da DiffDrive (gz)"),
        DeclareLaunchArgument(
            "world", default_value="warehouse", choices=worlds,
            description="Gazebo dünyası (kasva_simulate/worlds)"),
        DeclareLaunchArgument(
            "headless", default_value="false", choices=["true", "false"],
            description="true ise Gazebo arayüzü açılmaz"),
        DeclareLaunchArgument(
            "rviz", default_value="true", choices=["true", "false"],
            description="RViz açılsın mı"),
        DeclareLaunchArgument(
            "nvidia", default_value="false", choices=["true", "false"],
            description="true ise Gazebo ve RViz NVIDIA kartında çizilir"),

        # Süreçler ortamı başlarken okur; bu yüzden hepsinden önce gelmeli.
        *[SetEnvironmentVariable(name, value, condition=nvidia)
          for name, value in NVIDIA_ENV.items()],
        # Kasva'nın launch dosyasındaki gibi: çok ağ arayüzü olan makinelerde Gazebo'nun
        # iç bağlantıları eksik kurulabiliyor
        SetEnvironmentVariable(
            "GZ_IP", EnvironmentVariable("GZ_IP", default_value="127.0.0.1")),

        SetParameter(name="use_sim_time", value=True),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(get_package_share_directory("ros_gz_sim"),
                             "launch", "gz_sim.launch.py")),
            launch_arguments={
                "gz_args": ["-r -v 3 ", server_only,
                            PathJoinSubstitution(
                                [str(KASVA), "worlds", [LaunchConfiguration("world"), ".sdf"]])],
                "on_exit_shutdown": "true",
            }.items(),
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{
                "robot_description": ParameterValue(robot_description, value_type=str),
            }],
        ),
        Node(
            package="ros_gz_sim",
            executable="create",
            arguments=["-topic", "robot_description", "-name", "kasva", "-z", "0.01"],
            output="screen",
        ),
        # Köprüdeki cmd_vel, odom ve tf satırları halzebo kipinde boşta kalır: Gazebo
        # tarafında onları dinleyen ya da yayınlayan DiffDrive yoktur
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            parameters=[{"config_file": str(KASVA / "config" / "bridge.yaml")}],
            output="screen",
        ),
        Node(
            package="ros_gz_image",
            executable="image_bridge",
            arguments=["/camera/image_raw"],
        ),
        Node(
            package="kasva_halzebo",
            executable="edge_bridge",
            parameters=[{"port": SERIAL_PORT}],
            output="screen",
            condition=IfCondition(use_halzebo),
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", str(KASVA / "rviz" / "sim.rviz")],
            condition=IfCondition(LaunchConfiguration("rviz")),
        ),
    ])
