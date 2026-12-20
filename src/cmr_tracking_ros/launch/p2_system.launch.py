"""P2 software pipeline using the existing estimation launch and Runner scope."""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("run_id"),
        DeclareLaunchArgument("model_file"),
        DeclareLaunchArgument("use_prediction_probe", default_value="true"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(Path(__file__).with_name("p2_estimation.launch.py"))),
            launch_arguments={"perception": "true",
                              "run_id": LaunchConfiguration("run_id"),
                              "model_file": LaunchConfiguration("model_file")}.items(),
        ),
    ])
