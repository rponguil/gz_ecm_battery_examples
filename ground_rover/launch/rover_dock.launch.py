"""Rover that patrols, returns to its dock on low battery and recharges.

    ros2 launch ground_rover/launch/rover_dock.launch.py
    ros2 launch ground_rover/launch/rover_dock.launch.py nav2:=true
    ros2 launch ground_rover/launch/rover_dock.launch.py gui:=false fast:=true \
        initial_charge:=0.75

Arguments:
  nav2            drive with Nav2 in the world with obstacles (default false:
                  go-to-point controller in the open world)
  gui             start the Gazebo GUI (default true)
  fast            run the simulation faster than real time (default false):
                  as fast as possible, or 4x with Nav2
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
NAV2_NODES = [("nav2_map_server", "map_server"),
              ("nav2_planner", "planner_server"),
              ("nav2_controller", "controller_server"),
              ("nav2_behaviors", "behavior_server"),
              ("nav2_bt_navigator", "bt_navigator")]


def world_variant(name, rtf, initial_charge):
    """Write the world to the cache with the requested changes."""
    text = open(os.path.join(ROOT, "worlds", name)).read()
    text = text.replace("<real_time_factor>1.0</real_time_factor>",
                        f"<real_time_factor>{rtf}</real_time_factor>")
    if initial_charge:
        text = text.replace(
            "<battery_name>pack</battery_name>",
            "<battery_name>pack</battery_name>\n        "
            f"<initial_charge>{float(initial_charge)}</initial_charge>")
    cache = os.path.join(os.environ.get("XDG_CACHE_HOME",
                                        os.path.expanduser("~/.cache")),
                         "gz_ecm_battery_examples", "ground_rover")
    os.makedirs(cache, exist_ok=True)
    out = os.path.join(cache, name)
    with open(out, "w") as f:
        f.write(text)
    return out


def setup(context):
    def flag(name):
        return LaunchConfiguration(name).perform(context).lower() == "true"

    nav2, gui, fast = flag("nav2"), flag("gui"), flag("fast")
    charge = LaunchConfiguration("initial_charge").perform(context)
    low_soc = float(LaunchConfiguration("low_soc").perform(context))
    # "fast": as fast as possible, except with Nav2, whose 20 Hz control
    # loop must keep up with simulated time; there it is capped at 4x.
    rtf = (4.0 if nav2 else 0) if fast else 1.0
    world = world_variant("rover_dock_nav2.sdf" if nav2 else "rover_dock.sdf",
                          rtf, charge)
    gz_cmd = ["gz", "sim", "-r", world] if gui else \
        ["gz", "sim", "-r", "-s", world]
    mission = "rover_mission_nav2.py" if nav2 else "rover_mission.py"
    actions = [
        ExecuteProcess(cmd=gz_cmd, output="screen"),
        Node(package="ros_gz_bridge", executable="parameter_bridge",
             parameters=[{"config_file":
                          os.path.join(ROOT, "config", "bridge.yaml")}],
             output="screen"),
        ExecuteProcess(
            cmd=[sys.executable, os.path.join(ROOT, "scripts", mission),
                 "--ros-args", "-p", "use_sim_time:=true",
                 "-p", f"low_soc:={low_soc}"],
            output="screen"),
    ]
    if nav2:
        params = os.path.join(ROOT, "config", "nav2_params.yaml")
        mapfile = os.path.join(ROOT, "maps", "rover_dock_nav2.yaml")
        actions.append(Node(
            package="tf2_ros", executable="static_transform_publisher",
            arguments=["--frame-id", "map", "--child-frame-id", "odom"],
            parameters=[{"use_sim_time": True}]))
        for pkg, exe in NAV2_NODES:
            extra = {"yaml_filename": mapfile} if exe == "map_server" else {}
            actions.append(Node(package=pkg, executable=exe, name=exe,
                                parameters=[params, extra], output="screen"))
        actions.append(Node(
            package="nav2_lifecycle_manager", executable="lifecycle_manager",
            name="lifecycle_manager_navigation", parameters=[params],
            output="screen"))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("nav2", default_value="false"),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("fast", default_value="false"),
        DeclareLaunchArgument("initial_charge", default_value=""),
        DeclareLaunchArgument("low_soc", default_value="0.25"),
        OpaqueFunction(function=setup),
    ])
