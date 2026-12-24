# Packs, charging and cutoff in Gazebo alone

Three worlds that show the pack, charger and low-voltage cutoff features of the plugin with
nothing but Gazebo: no ROS, no flight stack. Each runs from one script that drives it through
the gz-transport Python bindings, records every battery to CSV and draws a figure.

| World | What it shows |
|---|---|
| `packs.sdf` | the same cell alone (1S1P) and in two packs (4S1P, 4S2P) under 7.5 W per cell: the packs behave as their cells, scaled |
| `charging.sdf` | two 4S1P packs charged CC-CV from 20 % at 0.5C, one to 4.20 V per cell and one to 4.10 V per cell |
| `cutoff.sdf` | a rover on a 4S1P pack crosses a 3.0 V-per-cell cutoff and stops; the cutoff holds until a charger is connected |

All three use the Panasonic NCR18650PF cell with the parameters fitted and validated in
gz_ecm_battery_plugin v1.4.0. The worlds are generated from one definition of the cell by
`scripts/make_worlds.py`.

## Requirements

- Gazebo Harmonic, with its Python bindings (`python3-gz-transport13`, `python3-gz-msgs10`)
- `python3-matplotlib`
- `gz_ecm_battery_plugin` v1.4.0 or later on `GZ_SIM_SYSTEM_PLUGIN_PATH`, built from source

No ROS is needed. With ROS 2 Jazzy installed, the same runs work with its Gazebo, whose
packages include the Python bindings, and with the binary package of the plugin:
`sudo apt install ros-jazzy-gz-ecm-battery-plugin`, then `source /opt/ros/jazzy/setup.bash`
instead of the `export` below.

## Run

```bash
export GZ_SIM_SYSTEM_PLUGIN_PATH=/path/to/gz_ecm_battery_plugin/build
python3 gazebo_only/scripts/run_example.py packs
python3 gazebo_only/scripts/run_example.py charging
python3 gazebo_only/scripts/run_example.py cutoff --gui     # watch the rover stop
```

`--speed` sets the real-time factor (default 0, as fast as possible); `--out` the folder for
the CSV files, the figure and the Gazebo log (default
`~/.cache/gz_ecm_battery_examples/gazebo_only`). The packs run takes about 20 s, charging
30 s and cutoff 45 s.

The worlds can also be driven by hand with the `gz` command line, for example:

```bash
gz sim -r gazebo_only/worlds/charging.sdf
gz service -s /model/pack_4v10/battery/bat/recharge/start \
  --reqtype gz.msgs.Boolean --reptype gz.msgs.Empty --timeout 1000 --req "data: true"
gz topic -e -t /model/pack_4v10/battery/bat/state
```

The recharge services are one-way (they do not reply), so `gz service` reports a timeout even
though the charger is connected; the battery state shows `CHARGING`. Current is reported as
the plugin publishes it: positive while discharging, negative while charging.

## Packs

![Packs](doc/packs.png)

Every cell carries the same 7.5 W, so the 4S1P pack shows four times the cell voltage, the
4S2P pack also twice the cell current, and the three have the same state of charge. Divided
by the cells in series and in parallel, the three curves lie on top of each other, and the
three batteries are cut off at the same moment, at 3.0 V per cell, with 1.73 % of their
charge left.

## Charging

![Charging](doc/charging.png)

The charger delivers 1.365 A (0.5C) until the terminal voltage reaches its limit, then holds
that voltage while the current falls, and ends the charge at 55 mA.

- **4.10 V per cell (16.4 V):** constant current for 79 min, constant voltage from 84.1 % of
  charge, end at 87.2 %. A lower charge voltage trades capacity for cycle life.
- **4.20 V per cell (16.8 V), the datasheet value:** the limit is reached only at 99.2 % of
  charge, and the charge ends at full state of charge after about a minute of constant
  voltage, with the current still at 1.1 A. The fitted open-circuit voltage of this cell is
  4.165 V at full charge, and at 0.5C the resistances add about 44 mV per cell, so the
  terminal voltage meets 4.20 V only at the very end. A real cell normally reaches 4.20 V
  earlier and completes the charge in constant voltage; the parameters were fitted to
  discharge data.

## Cutoff

![Cutoff](doc/cutoff.png)

The rover drives at 0.5 m/s with an 80 W load from 6 % of charge. When the pack voltage falls
to 12.0 V, the pack is cut off: the current drops to zero, the plugin reports a zero state of
charge to Gazebo, and Gazebo's Physics system stops driving the wheels. The rover is still
commanded to drive for another 20 s but stays where it is, although the voltage recovers to
12.8 V. The charger releases the cutoff; after 600 s of charge the rover drives again.

Gazebo stops driving the joints of a model with no charge left; it does not brake them. The
wheel joints here have a damping of 0.05 N·m·s/rad, so the rover stops within about 2 s. A
model whose joints have no damping or friction keeps rolling after the cutoff.

## Test

```bash
python3 gazebo_only/test/test_gazebo_only.py            # or: packs charging cutoff
```

Result on Ubuntu 24.04, Gazebo Harmonic 8.15, plugin v1.4.0:

| Example | Check | Result |
|---|---|---|
| packs | cutoff at the same state of charge, 3.0 V per cell | 0.017255 for the three; 3.0000 V |
| packs | per-cell voltage, current and state of charge, at 61 instants | differences ≤ 0.02 mV, 0.01 mA, 0.000 % |
| charging | 4.20 V per cell: limit, CV phase, end | maximum 16.8000 V; CV from 99.2 % of charge; full at 98 min, with 1.11 A |
| charging | 4.10 V per cell: limit, CV phase, end | maximum 16.4000 V; CV from 79 min; current 1.35 → 0.056 A; end at 87.2 % |
| cutoff | cutoff, stop, hold | 11.9999 V; rover below 0.01 m/s 2.3 s after the cutoff; 5 mm moved in 18 s of driving command; 12.84 V and 0 A before the charger |
| cutoff | charge and drive again | +8.19 % in 600 s (8.19 % expected); 0.5 m/s at 6.3 A |

## What is assumed

The cell parameters, from the plugin's validation. The charger current and the 4.20 V limit
are from the cell datasheet; the 4.10 V limit, the 3.0 V-per-cell cutoff (a common setting of
speed controllers and battery management systems, above the 2.5 V datasheet minimum), the
loads and the wheel damping are chosen for the examples.
