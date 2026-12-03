# Ground rover that returns to its dock to recharge (ROS 2 + Gazebo)

A differential-drive rover patrols four waypoints. When its battery falls below a threshold it
drives back to the dock, connects the charger, waits until the battery reports `FULL` and
resumes the patrol. The battery is `gz_ecm_battery_plugin`: a 4S1P pack of Panasonic
NCR18650PF cells with the parameters validated in the plugin's `validation_data/`, a CC-CV
charger and a low-voltage cutoff at the cell datasheet limits.

## What is connected to what

| ROS 2 topic | Gazebo topic | |
|---|---|---|
| `/battery_state` (`sensor_msgs/BatteryState`) | `/model/rover/battery/pack/state` | battery → mission |
| `/power_load` (`std_msgs/Float64`, W) | `/model/rover/battery/pack/power_load` | mission → battery |
| `/charger/start`, `/charger/stop` (`std_msgs/Bool`) | `.../recharge/start`, `.../recharge/stop` | mission → charger |
| `/cmd_vel`, `/odom` | `/model/rover/cmd_vel`, `/model/rover/odometry` | DiffDrive |

`config/bridge.yaml` declares them for `ros_gz_bridge`. The battery publishes the current
with the ROS sign convention (`<invert_current_sign>`): negative while discharging.

**Load.** `scripts/rover_mission.py` publishes
`P = base_power + (c_rr·m·g·|v| + c_turn·|ω|) / efficiency`: the on-board electronics plus
the drive power for rolling resistance and turning; on the dock the robot idles at
`dock_power`. The charger supplies that load first. **`base_power` (15 W), `dock_power`
(2 W), `rolling_resistance` (0.03), `turn_power` (4 W per rad/s) and `efficiency` (0.7) are
assumptions**, available as ROS parameters; the mass (5.1 kg) is the model's.

Navigation is a simple go-to-point controller on the odometry, so the battery logic is easy
to follow. A Nav2 variant is planned.

## Requirements

ROS 2 Jazzy with `ros_gz_sim` and `ros_gz_bridge`, Gazebo Harmonic, and
`gz_ecm_battery_plugin` v1.4.0 or later on `GZ_SIM_SYSTEM_PLUGIN_PATH`.

## Run

```bash
source /opt/ros/jazzy/setup.bash
export GZ_SIM_SYSTEM_PLUGIN_PATH=/path/to/gz_ecm_battery_plugin/build
ros2 launch launch/rover_dock.launch.py                       # with the Gazebo GUI
ros2 launch launch/rover_dock.launch.py initial_charge:=0.8   # start at 0.8 Ah
ros2 topic echo /battery_state
```

Arguments: `gui` (true), `fast` (false; run as fast as possible), `initial_charge` (Ah; full
by default), `low_soc` (0.25). The world variant that the launch file writes goes to
`~/.cache/gz_ecm_battery_examples/ground_rover/`.

## Test

```bash
python3 test/test_dock_cycle.py
```

Runs headless and fast, from 85 % with the return threshold at 83 %, and checks the whole
cycle. Last run (ROS 2 Jazzy, Gazebo Harmonic 8.15, 2 min): PATROL → RETURN → CHARGING →
PATROL; return at 82.99 %; on the dock within 0.10 m while charging; CHARGING then FULL at
state of charge 1.000; maximum voltage 16.74 V against the 16.8 V limit; charge current
1.25 A (1.365 A from the charger minus the idle load); discharging again after resuming.
