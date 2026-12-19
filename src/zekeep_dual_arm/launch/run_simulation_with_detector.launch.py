from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(__file__).absolute().parent.parent
    robot = (share / "model/table_scene_full.urdf").read_text()
    # Import the simulated position interface directly from the model joint declarations.
    simulation = Node(
        package="zekeep_dual_arm", executable="simulator", output="screen",
        parameters=[str(share / "config/ros2_controllers.yaml"),
                    {"robot_description": robot,
                     "model_path": str(share / "model/table_scene.xml"),
                     "headless": ParameterValue(LaunchConfiguration("headless"), value_type=bool)}],
        on_exit=Shutdown(reason="Simulation closed"),
    )
    transforms = [
        ("world", "camera_base_link", ["0.5", "0", "1.2", "0", "0", "0", "1"]),
        ("camera_base_link", "camera_optical_frame", ["0", "0", "0", "1", "0", "0", "0"]),
        ("camera_optical_frame", "my_cam_optical_frame", ["0", "0", "0", "0", "0", "0", "1"]),
    ]
    publishers = [
        Node(package="tf2_ros", executable="static_transform_publisher",
             arguments=[*pose, parent, child])
        for parent, child, pose in transforms
    ]
    controllers = ["joint_state_broadcaster", "left_arm_controller", "right_arm_controller",
                   "left_hand_controller", "right_hand_controller", "cube_controller"]
    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="false"),
        simulation,
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": robot, "use_sim_time": True}]),
        *publishers,
        Node(package="controller_manager", executable="spawner", output="screen",
             arguments=[*controllers, "--controller-manager-timeout", "60",
                        "--service-call-timeout", "30"]),
        ExecuteProcess(cmd=["python3", str(share / "launch/apple_detector.py"),
                            "--ros-args", "-p", "use_sim_time:=true"], output="screen"),
    ])
