"""Rover that patrols, returns to its dock on low battery and recharges.

    ros2 launch ground_rover/launch/rover_dock.launch.py
    ros2 launch ground_rover/launch/rover_dock.launch.py gui:=false fast:=true \
        initial_charge:=0.75

Arguments:
  gui             start the Gazebo GUI (default true)
  fast            run the simulation as fast as possible (default false)
  initial_charge  battery charge at start [Ah]; empty = full
  low_soc         state of charge that sends the rover to the dock (0.25)
"""

import os
import sys

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            OpaqueFunction)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)


def world_variant(fast, initial_charge):
    """Write the world to the cache with the requested changes."""
    src = os.path.join(ROOT, "worlds", "rover_dock.sdf")
    text = open(src).read()
    if fast:
        text = text.replace("<real_time_factor>1.0</real_time_factor>",
                            "<real_time_factor>0</real_time_factor>")
    if initial_charge:
        text = text.replace(
            "<battery_name>pack</battery_name>",
            "<battery_name>pack</battery_name>\n        "
            f"<initial_charge>{float(initial_charge)}</initial_charge>")
    cache = os.path.join(os.environ.get("XDG_CACHE_HOME",
                                        os.path.expanduser("~/.cache")),
                         "gz_ecm_battery_examples", "ground_rover")
    os.makedirs(cache, exist_ok=True)
    out = os.path.join(cache, "rover_dock.sdf")
    with open(out, "w") as f:
        f.write(text)
    return out


def setup(context):
    gui = LaunchConfiguration("gui").perform(context).lower() == "true"
    fast = LaunchConfiguration("fast").perform(context).lower() == "true"
    charge = LaunchConfiguration("initial_charge").perform(context)
    low_soc = LaunchConfiguration("low_soc").perform(context)
    world = world_variant(fast, charge)
    gz_cmd = ["gz", "sim", "-r", world] if gui else \
        ["gz", "sim", "-r", "-s", world]
    return [
        ExecuteProcess(cmd=gz_cmd, output="screen"),
        Node(package="ros_gz_bridge", executable="parameter_bridge",
             parameters=[{"config_file":
                          os.path.join(ROOT, "config", "bridge.yaml")}],
             output="screen"),
        ExecuteProcess(
            cmd=[sys.executable, os.path.join(ROOT, "scripts", "rover_mission.py"),
                 "--ros-args", "-p", "use_sim_time:=true",
                 "-p", f"low_soc:={float(low_soc)}"],
            output="screen"),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("fast", default_value="false"),
        DeclareLaunchArgument("initial_charge", default_value=""),
        DeclareLaunchArgument("low_soc", default_value="0.25"),
        OpaqueFunction(function=setup),
    ])
