# PX4 x500 flying on an equivalent-circuit battery

PX4 SITL flies its x500 quadrotor in Gazebo while `gz_ecm_battery_plugin` simulates the
battery: a 4S2P pack of Panasonic NCR18650PF cells with the parameters validated in the
plugin's `validation_data/`. The load follows the rotor speeds that PX4 commands, and PX4
reads the battery back over MAVLink, so its low-battery warnings and failsafes react to the
voltage sag and state of charge of the equivalent-circuit model instead of PX4's own
simulated battery.

Nothing in PX4 is modified.

## How the loop is closed

```
PX4 ──motor_speed──▶ Gazebo (x500) ──▶ px4_battery_bridge.py ──power [W]──▶ ECM plugin
 ▲                                                                              │
 └────────────── MAVLink BATTERY_STATUS ◀── px4_battery_bridge.py ◀─BatteryState┘
```

- **Load.** Each rotor of the x500 (a `MulticopterMotorModel`) makes thrust `T = kF·ω²` and
  drag torque `Q = kM·T`, so its shaft power is `kM·kF·ω³`. The bridge sums the four rotors,
  divides by the propulsion efficiency and adds a constant avionics load. `kF` and `kM` are
  the x500 model's `motorConstant` and `momentConstant`. **The efficiency (0.75) and the
  avionics load (5 W) are assumptions**; set them for the propulsion system you want to
  represent (`--efficiency`, `--avionics`, through `BRIDGE_ARGS`).
- **Telemetry.** The bridge sends the plugin's `BatteryState` to PX4 as `BATTERY_STATUS` from
  a separate MAVLink component of the same system. PX4 publishes it as an external battery
  and derives its warnings from `BAT_LOW_THR`, `BAT_CRIT_THR` and `BAT_EMERGEN_THR`.
- PX4's own simulated battery is switched off (`SIM_BAT_ENABLE=0` in v1.17, `SIM_BAT_DRAIN=0`
  in later versions) and `COM_LOW_BAT_ACT=3` makes it return home at the critical level and
  land at the emergency level. Both are set through `PX4_PARAM_*` environment variables.

## Requirements

- PX4-Autopilot built for SITL (`make px4_sitl`); tested with v1.17.0.
- Gazebo Harmonic, for instance the one installed with ROS 2 Jazzy.
- `gz_ecm_battery_plugin` v1.4.0 or later: `sudo apt install ros-jazzy-gz-ecm-battery-plugin`
  on ROS 2 Jazzy, or built from source and on `GZ_SIM_SYSTEM_PLUGIN_PATH`.
- Python 3 with the Gazebo bindings (`python3-gz-transport13`, part of Gazebo Harmonic) and
  `pymavlink` (`pip install pymavlink`).

## Run

```bash
source /opt/ros/jazzy/setup.bash
# plugin built from source instead of the binary package:
# export GZ_SIM_SYSTEM_PLUGIN_PATH=/path/to/gz_ecm_battery_plugin/build
export PX4_DIR=~/PX4-Autopilot
./scripts/run_sitl.sh          # headless; add --gui for the Gazebo GUI
```

Connect QGroundControl as usual and fly. The battery state is on
`/model/x500_0/battery/pack/state` (`gz topic -e -t ...`). `INITIAL_CHARGE_AH` starts the
pack at a lower charge, for instance to reach the failsafe quickly.

`run_sitl.sh` writes the world, a copy of the model and PX4's working directory to
`~/.cache/gz_ecm_battery_examples/px4_x500/`, never into the PX4 tree.

## Test

```bash
PX4_DIR=~/PX4-Autopilot python3 test/test_px4_failsafe.py
```

Starts at 17 % state of charge (PX4 refuses to arm below `BAT_LOW_THR`, 15 %), arms, takes
off to 10 m and checks that PX4 reports the plugin's voltage, that the rotor load drains the
pack, and that PX4 switches to Return once the state of charge crosses `BAT_CRIT_THR`. Last
run (PX4 v1.17.0, Gazebo Sim 8.16 of ROS 2 Jazzy, plugin from the binary package): PX4 voltage
11.41 V against 11.40 V in the plugin,
median 337 W in flight, warnings "Low battery" then "Critical battery", Return at 5.7 %
state of charge.

## Files

| | |
|---|---|
| `models/x500_ecm/` | `model://x500` included unchanged, plus the battery plugin |
| `scripts/run_sitl.sh` | starts Gazebo with PX4's default world plus `x500_ecm`, PX4 attached to it, and the bridge |
| `scripts/px4_battery_bridge.py` | rotor speeds → power load; `BatteryState` → MAVLink |
| `test/test_px4_failsafe.py` | the end-to-end check above |
