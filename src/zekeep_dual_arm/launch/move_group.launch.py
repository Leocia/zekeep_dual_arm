from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    settings = MoveItConfigsBuilder("openarm", package_name="zekeep_dual_arm").to_moveit_configs()
    return LaunchDescription([
        Node(package="moveit_ros_move_group", executable="move_group", output="screen",
             parameters=[settings.to_dict(), {"use_sim_time": True, "monitor_dynamics": False,
                                              "publish_robot_description_semantic": True}])
    ])
