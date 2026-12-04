"""Battery bench with a live plot: a pulsed load on a 4S1P pack.

    ros2 launch ros2_live_plot/launch/battery_bench.launch.py
    ros2 launch ros2_live_plot/launch/battery_bench.launch.py speed:=5.0
    ros2 launch ros2_live_plot/launch/battery_bench.launch.py headless:=true \
        duration:=360.0 csv:=/tmp/bench.csv save:=/tmp/bench.png

Arguments:
  speed           real-time factor of the simulation (default 1.0)
  initial_charge  battery charge at start [Ah] (default 2.2182, 80 %)
  profile         load profile, pairs of duration [s] and power [W]
                  (default "60,0,30,40,60,0,30,80")
  window          seconds on screen; 0 = everything (default 300)
  headless        no plot window, only csv/save (default false)
  duration        stop the plot after this many simulated seconds; 0 = never
  csv, save       files written by the plot node on exit (default none)
"""

import os
import re
import sys

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            OpaqueFunction)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)


def world_variant(speed, initial_charge):
    """Write the world to the cache with the requested speed and charge."""
    text = open(os.path.join(ROOT, "worlds", "battery_bench.sdf")).read()
    text = text.replace("<real_time_factor>1.0</real_time_factor>",
                        f"<real_time_factor>{float(speed)}</real_time_factor>")
    text, n = re.subn(r"<initial_charge>[^<]*</initial_charge>",
                      f"<initial_charge>{float(initial_charge)}"
                      "</initial_charge>", text)
    assert n == 1
    cache = os.path.join(os.environ.get("XDG_CACHE_HOME",
                                        os.path.expanduser("~/.cache")),
                         "gz_ecm_battery_examples", "ros2_live_plot")
    os.makedirs(cache, exist_ok=True)
    out = os.path.join(cache, "battery_bench.sdf")
    with open(out, "w") as f:
        f.write(text)
    return out


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    world = world_variant(arg("speed"), arg("initial_charge"))
    profile = "[" + ", ".join(str(float(x)) for x in
                              arg("profile").split(",")) + "]"
    plot_args = ["-p", "use_sim_time:=true",
                 "-p", f"window:={float(arg('window'))}",
                 "-p", f"duration:={float(arg('duration'))}",
                 "-p", f"headless:={arg('headless').lower()}"]
    for name in ("csv", "save"):
        if arg(name):
            plot_args += ["-p", f"{name}:={arg(name)}"]
    return [
        ExecuteProcess(cmd=["gz", "sim", "-r", "-s", world], output="screen"),
        Node(package="ros_gz_bridge", executable="parameter_bridge",
             parameters=[{"config_file":
                          os.path.join(ROOT, "config", "bridge.yaml")}],
             output="screen"),
        ExecuteProcess(
            cmd=[sys.executable,
                 os.path.join(ROOT, "scripts", "load_profile.py"),
                 "--ros-args", "-p", "use_sim_time:=true",
                 "-p", f"profile:={profile}"],
            output="screen"),
        ExecuteProcess(
            cmd=[sys.executable,
                 os.path.join(ROOT, "scripts", "battery_plot.py"),
                 "--ros-args"] + plot_args,
            output="screen"),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("speed", default_value="1.0"),
        DeclareLaunchArgument("initial_charge", default_value="2.2182"),
        DeclareLaunchArgument("profile", default_value="60,0,30,40,60,0,30,80"),
        DeclareLaunchArgument("window", default_value="300"),
        DeclareLaunchArgument("headless", default_value="false"),
        DeclareLaunchArgument("duration", default_value="0"),
        DeclareLaunchArgument("csv", default_value=""),
        DeclareLaunchArgument("save", default_value=""),
        OpaqueFunction(function=setup),
    ])
