from pathlib import Path
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def configure(context):
    settings = {key: LaunchConfiguration(key).perform(context)
                for key in ("arm_type", "ee_type", "bimanual")}
    resources = Path(get_package_share_directory("openarm_description"))
    urdf = resources / "urdf/robot" / (settings["arm_type"] + ".urdf.xacro")
    description = xacro.process_file(str(urdf), mappings=settings).toxml()
    rviz = "bimanual.rviz" if settings["bimanual"].lower() == "true" else "arm_only.rviz"
    return [
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": description}]),
        Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui"),
        Node(package="rviz2", executable="rviz2", arguments=["-d", str(resources / "rviz" / rviz)]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("arm_type", default_value="v10"),
        DeclareLaunchArgument("ee_type", default_value="openarm_hand"),
        DeclareLaunchArgument("bimanual", default_value="false"),
        OpaqueFunction(function=configure),
    ])
