"""The gate and its watcher. Both are restarted if they die; a restarted gate is latched.

    ros2 launch helix_gate gate.launch.py input:=/cmd_vel_in output:=/cmd_vel driver_node:=your_driver

Point the last velocity node (twist_mux) at `input`. Nothing but the gate and its watcher may publish `output`.
On a robot, start the two from separate services, so that no single launcher can end both.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    def text(name):
        return ParameterValue(LaunchConfiguration(name), value_type=str)

    out = {"output": text("output"), "output_type": text("output_type")}
    keep = {"package": "helix_gate", "output": "screen", "respawn": True, "respawn_delay": 0.2}
    return LaunchDescription([
        DeclareLaunchArgument("input", default_value="/cmd_vel_in"),
        DeclareLaunchArgument("output", default_value="/cmd_vel"),
        DeclareLaunchArgument("output_type", default_value="twist", description="twist, or unitree_sport"),
        DeclareLaunchArgument("driver_node", description="required: the driver's node name, so that its restart latches; or none"),
        Node(executable="helix_gate", parameters=[{**out, "input": text("input"), "driver_node": text("driver_node")}], **keep),
        Node(executable="helix_gate_watch", parameters=[out], **keep),
    ])
