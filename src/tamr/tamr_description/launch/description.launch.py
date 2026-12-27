"""Robotun modelini yayınlar: robot_description ve modeldeki eklemlerin dönüşümleri (tf)."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node, SetParameter
from launch_ros.parameter_descriptions import ParameterValue

MODEL = Path(get_package_share_directory("tamr_description")) / "urdf" / "tamr.urdf.xacro"


def generate_launch_description():
    robot_description = Command([
        f"xacro {MODEL}",
        " sim:=", LaunchConfiguration("sim"),
        " mcu_port:='", LaunchConfiguration("port"), "'"])

    return LaunchDescription([
        DeclareLaunchArgument(
            "sim", default_value="false", choices=["true", "false"],
            description="MCU yazılımı Gazebo'da mı çalışacak"),
        DeclareLaunchArgument(
            "port", default_value="/dev/ttyACM0", description="MCU'nun seri portu"),
        DeclareLaunchArgument(
            "use_sim_time", default_value="false", choices=["true", "false"],
            description="Simülasyon saati kullanılsın mı"),
        SetParameter(name="use_sim_time", value=LaunchConfiguration("use_sim_time")),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{
                "robot_description": ParameterValue(robot_description, value_type=str),
                # Üst sınır. Varsayılanı (20) joint_states'in (50 Hz) çoğunu atlar ve
                # tekerlekler RViz'de gövdenin gerisinde kalır
                "publish_frequency": 100.0,
            }],
        ),
    ])
