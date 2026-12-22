"""Launch the HELIX healer on a spec file (defaults to the bundled nav example)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    default_spec = os.path.join(get_package_share_directory("helix_healer"), "config", "nav.spec")
    return LaunchDescription([
        DeclareLaunchArgument("spec", default_value=default_spec),
        DeclareLaunchArgument("policy", default_value="helix"),
        DeclareLaunchArgument("event_log", default_value=""),
        DeclareLaunchArgument("log_dir", default_value=""),
        # true: HELIX diagnoses and logs "observe" events but acts on no node (docs/go2/observe.md).
        DeclareLaunchArgument("observe_only", default_value="false"),
        # A latched SAFE_STOP is kept here across healer restarts. Release: stop HELIX, delete the file.
        DeclareLaunchArgument("stop_latch_file", default_value=os.path.expanduser("~/.ros/helix_stop.latch")),
        Node(
            package="helix_healer",
            executable="helix_healer_node",
            name="helix_healer",
            output="screen",
            parameters=[{
                "spec": LaunchConfiguration("spec"),
                "policy": LaunchConfiguration("policy"),
                "event_log": LaunchConfiguration("event_log"),
                "log_dir": LaunchConfiguration("log_dir"),
                "stop_latch_file": LaunchConfiguration("stop_latch_file"),
                "observe_only": ParameterValue(LaunchConfiguration("observe_only"), value_type=bool),
            }],
        ),
    ])
