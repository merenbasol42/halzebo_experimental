"""tamr'ı Gazebo'da başlatır.

Gazebo yalnızca robotun donanımının yerine geçer: MCU yazılımını Halzebo ile çalıştırıp sanal
bir seri port açar, lidar ve kamerayı yayınlar. Üstündeki her şey, gerçek robotta da çalışan
tamr_bringup/robot.launch.py'dır.

Örnekler::

    ros2 launch tamr_gazebo sim.launch.py
    ros2 launch tamr_gazebo sim.launch.py slam:=true
    ros2 launch tamr_gazebo sim.launch.py nav:=true
    ros2 launch tamr_gazebo sim.launch.py headless:=true rviz:=false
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
    EnvironmentVariable,
    IfElseSubstitution,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node, SetParameter


def share(package):
    return Path(get_package_share_directory(package))


WORLDS = share("tamr_gazebo") / "worlds"

# Her çalıştırmada ayrı yol: aynı anda açık iki simülasyon birbirinin portunu almasın
SERIAL_PORT = str(Path(tempfile.gettempdir()) / f"tamr-mcu-{os.getpid()}")

NVIDIA_ENV = {
    "__NV_PRIME_RENDER_OFFLOAD": "1",
    "__GLX_VENDOR_LIBRARY_NAME": "nvidia",
    # Kamera ve lidar EGL ile çizilir
    "__EGL_VENDOR_LIBRARY_FILENAMES": "/usr/share/glvnd/egl_vendor.d/10_nvidia.json",
}


def generate_launch_description():
    nvidia = IfCondition(LaunchConfiguration("nvidia"))
    server_only = IfElseSubstitution(
        LaunchConfiguration("headless"), "-s --headless-rendering ", "")

    return LaunchDescription([
        DeclareLaunchArgument(
            "world", default_value="room",
            choices=sorted(file.stem for file in WORLDS.glob("*.sdf")),
            description="Gazebo dünyası (worlds/)"),
        DeclareLaunchArgument(
            "slam", default_value="false", choices=["true", "false"],
            description="true ise harita çıkarılır"),
        DeclareLaunchArgument(
            "nav", default_value="false", choices=["true", "false"],
            description="true ise Nav2 açılır; slam kapalıysa kayıtlı haritada"),
        DeclareLaunchArgument(
            "map", default_value=str(share("tamr_navigation") / "maps" / "room.yaml"),
            description="nav:=true slam:=false iken kullanılan haritanın .yaml dosyası"),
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
        # Çok ağ arayüzü olan makinelerde Gazebo'nun
        # iç bağlantıları eksik kurulabiliyor
        SetEnvironmentVariable(
            "GZ_IP", EnvironmentVariable("GZ_IP", default_value="127.0.0.1")),

        SetParameter(name="use_sim_time", value=True),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(share("ros_gz_sim") / "launch" / "gz_sim.launch.py")),
            launch_arguments={
                "gz_args": ["-r -v 3 ", server_only,
                            PathJoinSubstitution(
                                [str(WORLDS), [LaunchConfiguration("world"), ".sdf"]])],
                "on_exit_shutdown": "true",
            }.items(),
        ),
        Node(
            package="ros_gz_sim",
            executable="create",
            arguments=["-topic", "robot_description", "-name", "tamr", "-z", "0.01"],
            output="screen",
        ),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            parameters=[{"config_file": str(share("tamr_gazebo") / "config" / "bridge.yaml")}],
            output="screen",
        ),
        Node(
            package="ros_gz_image",
            executable="image_bridge",
            arguments=["/camera/image_raw"],
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(share("tamr_bringup") / "launch" / "robot.launch.py")),
            launch_arguments={
                "port": SERIAL_PORT,
                "mcu_config": str(share("tamr_firmware") / "config" / "halzebo.yaml"),
                "use_sim_time": "true",
                "slam": LaunchConfiguration("slam"),
                "nav": LaunchConfiguration("nav"),
                "map": LaunchConfiguration("map"),
                "rviz": LaunchConfiguration("rviz"),
            }.items(),
        ),
    ])
