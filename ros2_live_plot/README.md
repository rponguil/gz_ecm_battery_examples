# Live plots of the battery in ROS 2

A battery bench in Gazebo: a static model that carries only a 4S1P pack of Panasonic
NCR18650PF cells, loaded with a repeating profile of rests and discharge pulses. A ROS 2 node
plots the terminal voltage, current, power and state of charge as the simulation runs, so the
behaviour of the equivalent-circuit model can be seen directly: the ohmic drop at the start of
a pulse, the slower polarization of the RC branch, the relaxation during the rests and the
state of charge falling only while current flows.

The plot node, `scripts/battery_plot.py`, works with any `sensor_msgs/BatteryState` topic, so
it can also be attached to the [`ground_rover`](../ground_rover/) example or to a robot of
your own.

![Bench run: four pulses at 40 W and 80 W](doc/bench.png)

## Requirements

- ROS 2 Jazzy with `ros_gz_bridge`, and `python3-matplotlib` (with `python3-tk` for the window)
- Gazebo Harmonic (installed with ROS 2 Jazzy)
- `gz_ecm_battery_plugin` v1.4.0 or later: `sudo apt install ros-jazzy-gz-ecm-battery-plugin`, or
  built from source and on `GZ_SIM_SYSTEM_PLUGIN_PATH`

## Run

```bash
source /opt/ros/jazzy/setup.bash
# plugin built from source instead of the binary package:
# export GZ_SIM_SYSTEM_PLUGIN_PATH=/path/to/gz_ecm_battery_plugin/build
ros2 launch ros2_live_plot/launch/battery_bench.launch.py
```

| Argument | Default | Meaning |
|---|---|---|
| `speed` | `1.0` | real-time factor of the simulation |
| `initial_charge` | `2.2182` | charge at start [Ah] (80 % of 2.7728 Ah) |
| `profile` | `60,0,30,40,60,0,30,80` | pairs of duration [s] and power [W], repeated |
| `window` | `300` | seconds on screen; `0` shows the whole run |
| `headless` | `false` | no window; only `csv` and `save` |
| `duration` | `0` | stop the plot after this many simulated seconds (`0`: never) |
| `csv`, `save` | — | files the plot node writes when it stops |

The plot on its own, for any battery published on ROS 2:

```bash
python3 ros2_live_plot/scripts/battery_plot.py --ros-args -p use_sim_time:=true \
    -p topic:=/battery_state -p window:=120.0 -p csv:=run.csv -p save:=run.png
```

It draws the power request too if one is published as `std_msgs/Float64` on `load_topic`
(default `/power_load`, which is what the bench and the rover use).

The plugin publishes its state at most 50 times per second of wall-clock time. At real time
the plot gets 50 samples per simulated second; at `speed:=4`, 12.5; at `speed:=10`, 5.

## Reading the plot

With the default profile (about 1C at 40 W and 2C at 80 W for this pack):

| What you see | What it is | Value for this pack |
|---|---|---|
| Voltage step when a pulse starts or ends | ohmic drop, I·R0 | R0 = 4 × 25.4 mΩ = 101.6 mΩ: about 0.26 V at 2.5 A |
| Voltage keeps sagging during the pulse, then recovers slowly in the rest | polarization of the RC branch, I·R1, with time constant R1·C1 | R1 = 4 × 6.50 mΩ = 26.0 mΩ; τ = 6.15 s |
| Rest voltage lower after each pulse | open-circuit voltage at a lower state of charge | — |
| Delivered power lags the request by a fraction of a second | current smoothing of the plugin, `<smooth_current_tau>` | 0.1 s |
| State of charge falls only during pulses | coulomb counting | 0.76 % per 30 s pulse at 40 W, 1.55 % at 80 W |

Exercises for a lab session:

1. Read the voltage step at the start of a pulse and the current from the plot, and
   estimate R0. Repeat at both power levels.
2. From the recovery after a pulse, estimate the time constant: the time to recover 63 % of
   the slow part of the rise.
3. Change `profile` (for example `20,0,20,120`) and predict, before running it, the voltage
   step and the state of charge after ten minutes.
4. Attach the plot to the rover example and see how a real mission loads the battery.

## Test

```bash
python3 ros2_live_plot/test/test_bench.py
```

The test runs the bench headless at 4× for 425 simulated seconds (four pulses), lets the plot
node write its CSV and figure, and checks the numbers in that CSV against the parameters in
`worlds/battery_bench.sdf`. Result on Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, plugin v1.4.0
(1 min 52 s):

| Check | Expected | Measured (four pulses) |
|---|---|---|
| Voltage step 0.5 s into a pulse, as a resistance | 101.6 mΩ (R0), plus a little of the RC branch | 103.5–103.9 mΩ |
| Voltage recovered between 0.5 s and 59.5 s of rest | 60.5–125.1 mV (I·R1 decay) | 61.8–128.0 mV |
| Relaxation time constant | 6.15 s | 6.08–6.14 s |
| Delivered power | 40 W and 80 W | 40.00 W and 80.00 W |
| Drop in state of charge | 4.832 % from the current drawn | 4.834 % |
| Current during the rests | 0 | below 0.1 mA |

The plot node was also run with its window (on a virtual display) against the `ground_rover`
example, which it read without changes.

## What is assumed

The cell parameters (R0, R1, C1, capacity and the open-circuit voltage curve) are those fitted
and validated in gz_ecm_battery_plugin v1.4.0 for the Panasonic NCR18650PF. The load profile
is arbitrary, chosen only to show the dynamics at about 1C and 2C.
