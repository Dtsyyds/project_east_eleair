from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    driver = Path(get_package_share_directory("fisheye_camera_driver"))
    rectifier = Path(get_package_share_directory("fisheye_image_rectifier"))
    return LaunchDescription([
        DeclareLaunchArgument("config_file", default_value=str(rectifier / "config/rectifier.yaml")),
        DeclareLaunchArgument("driver_config", default_value=str(driver / "config/fisheye.yaml")),
        DeclareLaunchArgument("start_camera", default_value="true"),
        DeclareLaunchArgument("device", default_value=""),
        GroupAction([IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(driver / "launch/fisheye_camera.launch.py")),
            condition=IfCondition(LaunchConfiguration("start_camera")),
            launch_arguments={"config_file": LaunchConfiguration("driver_config"),
                              "device": LaunchConfiguration("device")}.items(),
        )]),
        Node(package="fisheye_image_rectifier", executable="fisheye_rectifier",
             namespace="camera/fisheye", output="screen",
             parameters=[{"config_file": LaunchConfiguration("config_file")}]),
    ])
