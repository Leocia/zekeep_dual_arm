from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    folder = Path(__file__).absolute().parent
    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="false"),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(folder / "run_simulation_with_detector.launch.py")),
            launch_arguments={"headless": LaunchConfiguration("headless")}.items(),
        ),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(folder / "move_group.launch.py"))),
        TimerAction(period=8.0, actions=[
            ExecuteProcess(cmd=["python3", str(folder / "pick_apple.py"),
                                "--ros-args", "-p", "use_sim_time:=true"], output="screen"),
        ]),
    ])
