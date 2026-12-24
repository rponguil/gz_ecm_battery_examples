# gz_ecm_battery_examples

Worked examples for [gz_ecm_battery_plugin](https://github.com/rponguil/gz_ecm_battery_plugin),
an equivalent-circuit battery model for Gazebo Sim. Each example runs as it is, comes with a
test that checks what it claims, and states which of its numbers are measured and which are
assumed.

| Example | What it shows | Status |
|---|---|---|
| [`px4_x500/`](px4_x500/) | PX4 SITL x500 flying on the battery model; load from the rotor speeds, PX4 failsafes driven by the model | tested with PX4 v1.17.0, Gazebo Harmonic; plugin from source and from the Jazzy binary package |
| [`ground_rover/`](ground_rover/) | ROS 2 rover that patrols, returns to its dock on low battery, recharges and resumes; with a simple controller or with Nav2 around obstacles | tested with ROS 2 Jazzy, Navigation2 1.3.13, Gazebo Harmonic; plugin from source and from the Jazzy binary package |
| [`gazebo_only/`](gazebo_only/) | No ROS: the same cell in 1S1P, 4S1P and 4S2P packs; CC-CV charging to two voltage limits; a rover stopped by a low-voltage cutoff and released by the charger | tested with Gazebo Harmonic; plugin from source, and from the Jazzy binary package with the Gazebo of ROS 2 Jazzy |
| [`ros2_live_plot/`](ros2_live_plot/) | Battery bench with a pulsed load and a live ROS 2 plot of voltage, current, power and state of charge; the plot node works with any `BatteryState` topic | tested with ROS 2 Jazzy, Gazebo Harmonic; plugin from source and from the Jazzy binary package |

## Requirements

Gazebo Harmonic or later and `gz_ecm_battery_plugin` v1.4.0 or later. On ROS 2 Jazzy the
plugin is a binary package, and sourcing ROS puts it on `GZ_SIM_SYSTEM_PLUGIN_PATH`:

```bash
sudo apt install ros-jazzy-gz-ecm-battery-plugin
source /opt/ros/jazzy/setup.bash
```

Otherwise, build it from source (see its README) and add the build folder to
`GZ_SIM_SYSTEM_PLUGIN_PATH`. Each example lists what else it needs and which installs it was
tested with.

## Citation

If you use the battery model, please cite the plugin:

R. Ponguillo-Intriago, O. Vanegas-Guillén, J. C. Yturralde-Villagómez, L. Vasquez-Cevallos,
"gz_ecm_battery_plugin: A chemistry-configurable equivalent-circuit battery model plugin for
Gazebo Sim", *SoftwareX* 36 (2026) 103143,
[doi:10.1016/j.softx.2026.103143](https://doi.org/10.1016/j.softx.2026.103143).

## License

MIT, see `LICENSE`. PX4 and its models, used here but not redistributed, are BSD-3-Clause.
