"""Reuse the audited standalone vendor driver. Does not launch bringup or RRC."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    vendor = Path(get_package_share_directory("peripherals")) / "launch/include/dabai_dcw.launch.py"
    defaults = {"camera_name": "environment", "serial_number": "", "usb_port": "",
                "color_width": "640", "color_height": "360", "color_fps": "30",
                "depth_width": "640", "depth_height": "360", "depth_fps": "30",
                "enable_point_cloud": "false", "enable_ir": "false",
                "depth_registration": "true"}
    arguments = [DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
    return LaunchDescription(arguments + [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(vendor)),
        launch_arguments={k: LaunchConfiguration(k) for k in defaults}.items())])
