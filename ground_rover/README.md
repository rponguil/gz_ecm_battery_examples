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

Two ways to drive, with the same battery logic:

- **Go-to-point** (`scripts/rover_mission.py`): a simple controller on the odometry in an open
  world, so the battery logic is easy to follow.
- **Nav2** (`nav2:=true`, `scripts/rover_mission_nav2.py`): walls and boxes block the straight
  lines between the waypoints, and Nav2 plans around them (NavFn planner, Regulated Pure
  Pursuit controller, `nav2_simple_commander`). On low battery the mission cancels the current
  goal and sends the dock as the next one. Nav2 works from the static map and the wheel
  odometry, with `map → odom` fixed and no range sensor, so it runs without a GPU and in
  containers; in simulation the wheels do not slip, so the odometry does not drift. The world
  and its map come from one list of obstacles in `scripts/make_nav2_world.py`.

## Requirements

ROS 2 Jazzy with `ros_gz_sim` and `ros_gz_bridge` (and Navigation2 for the Nav2 variant),
Gazebo Harmonic, and
`gz_ecm_battery_plugin` v1.4.0 or later on `GZ_SIM_SYSTEM_PLUGIN_PATH`.

## Run

```bash
source /opt/ros/jazzy/setup.bash
export GZ_SIM_SYSTEM_PLUGIN_PATH=/path/to/gz_ecm_battery_plugin/build
ros2 launch launch/rover_dock.launch.py                       # with the Gazebo GUI
ros2 launch launch/rover_dock.launch.py nav2:=true            # Nav2, world with obstacles
ros2 launch launch/rover_dock.launch.py initial_charge:=0.8   # start at 0.8 Ah
ros2 topic echo /battery_state
```

Arguments: `nav2` (false), `gui` (true), `fast` (false; as fast as possible, or 4× with Nav2,
whose 20 Hz control loop must keep up with simulated time), `initial_charge` (Ah; full by
default), `low_soc` (0.25). The world variant that the launch file writes goes to
`~/.cache/gz_ecm_battery_examples/ground_rover/`.

## Test

```bash
python3 test/test_dock_cycle.py          # go-to-point
python3 test/test_dock_cycle.py --nav2   # Nav2
```

Runs headless and fast, from 85 % with the return threshold at 83 %, and checks the whole
cycle; with `--nav2` it also checks that the rover never comes within 0.2 m of an obstacle.
Last runs (ROS 2 Jazzy, Navigation2 1.3.13, Gazebo Harmonic 8.15):

| | Go-to-point (2.0 min) | Nav2 (6.8 min) |
|---|---|---|
| States | PATROL → RETURN → CHARGING → PATROL | same |
| Return at state of charge | 82.998 % | 82.996 % |
| Distance to the dock while charging | ≤ 0.098 m | ≤ 0.094 m |
| Charge | CHARGING, then FULL at 1.000 | same |
| Maximum voltage (limit 16.8 V) | 16.740 V | 16.741 V |
| Charge current (1.365 A from the charger minus the idle load) | 1.246 A | 1.246 A |
| Closest approach to an obstacle | — | 0.53 m |
| Discharging again after resuming | yes | yes |

The charger is CC-CV to 16.8 V, but with this cell the constant-voltage phase is not reached:
the fitted open-circuit voltage is 4.145 V per cell at full charge, so at 1.25 A the pack ends
the charge at a full state of charge, in constant current, below 16.8 V. The
[`gazebo_only`](../gazebo_only/) charging example shows the same charge next to one with a
lower limit that does reach constant voltage.
