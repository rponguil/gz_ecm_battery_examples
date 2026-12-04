#!/usr/bin/env python3
"""Run one of the Gazebo-only examples, record it and plot it. No ROS needed.

    python3 scripts/run_example.py packs
    python3 scripts/run_example.py charging
    python3 scripts/run_example.py cutoff --gui

Starts Gazebo on the example world, drives it through the gz-transport
Python bindings (charger service, velocity and power-load topics), records
every BatteryState topic to CSV and writes a figure, all in --out
(default ~/.cache/gz_ecm_battery_examples/gazebo_only).

  packs     runs until the three batteries are cut off
  charging  connects both chargers and runs until both packs report FULL
  cutoff    drives the rover at 0.5 m/s with an 80 W load until the pack is
            cut off, keeps commanding it for 20 s, then stops, charges for
            600 s, and drives again for 30 s

Options: --speed (real-time factor; 0 = as fast as possible, the default),
--gui (open the Gazebo window), --out DIR.

Current sign: as published by the plugin, positive while discharging and
negative while charging.
"""

import argparse
import csv
import math
import os
import subprocess
import sys
import threading
import time

os.environ.setdefault("GZ_IP", "127.0.0.1")
os.environ.setdefault("GZ_PARTITION", f"gazebo_only_{os.getpid()}")

from gz.msgs10.battery_state_pb2 import BatteryState  # noqa: E402
from gz.msgs10.boolean_pb2 import Boolean  # noqa: E402
from gz.msgs10.double_pb2 import Double  # noqa: E402
from gz.msgs10.empty_pb2 import Empty  # noqa: E402
from gz.msgs10.odometry_pb2 import Odometry  # noqa: E402
from gz.msgs10.twist_pb2 import Twist  # noqa: E402
from gz.transport13 import Node  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
CACHE = os.path.join(os.environ.get("XDG_CACHE_HOME",
                                    os.path.expanduser("~/.cache")),
                     "gz_ecm_battery_examples", "gazebo_only")
STATUS = {0: "UNKNOWN", 1: "CHARGING", 2: "DISCHARGING", 3: "NOT_CHARGING",
          4: "FULL"}
PACKS = [("cell_1s1p", 1, 1), ("pack_4s1p", 4, 1), ("pack_4s2p", 4, 2)]
CHARGERS = [("pack_4v20", 16.8), ("pack_4v10", 16.4)]   # model, limit [V]


def battery_topic(model):
    return f"/model/{model}/battery/bat"


class Recorder:
    """Keeps every BatteryState (and odometry) message it receives."""

    def __init__(self, node, models, odom_model=None):
        self.lock = threading.Lock()
        self.rows = {m: [] for m in models}
        self.odom = []
        for m in models:
            node.subscribe(BatteryState, battery_topic(m) + "/state",
                           lambda msg, m=m: self.on_state(m, msg))
        if odom_model:
            node.subscribe(Odometry, f"/model/{odom_model}/odometry",
                           self.on_odom)

    def on_state(self, model, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        with self.lock:
            self.rows[model].append(
                (t, msg.voltage, msg.current, msg.percentage,
                 STATUS.get(msg.power_supply_status, "?")))

    def on_odom(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        with self.lock:
            self.odom.append((t, msg.pose.position.x, msg.twist.linear.x))

    def last(self, model):
        with self.lock:
            return self.rows[model][-1] if self.rows[model] else None

    def write(self, out, name):
        with self.lock:
            for model, rows in self.rows.items():
                with open(os.path.join(out, f"{name}_{model}.csv"), "w",
                          newline="") as f:
                    w = csv.writer(f)
                    w.writerow(["time_s", "voltage_v", "current_a",
                                "state_of_charge", "status"])
                    w.writerows(rows)
            if self.odom:
                with open(os.path.join(out, f"{name}_odometry.csv"), "w",
                          newline="") as f:
                    w = csv.writer(f)
                    w.writerow(["time_s", "x_m", "speed_m_s"])
                    w.writerows(self.odom)


class Gazebo:
    """gz sim on a copy of the world with the requested real-time factor."""

    def __init__(self, name, speed, gui, out):
        text = open(os.path.join(ROOT, "worlds", f"{name}.sdf")).read()
        text = text.replace("<real_time_factor>1.0</real_time_factor>",
                            f"<real_time_factor>{speed}</real_time_factor>")
        world = os.path.join(out, f"{name}.sdf")
        with open(world, "w") as f:
            f.write(text)
        self.log_path = os.path.join(out, f"{name}_gazebo.log")
        cmd = ["gz", "sim", "-r", "-v", "3", world]
        if not gui:
            cmd.insert(3, "-s")
        self.proc = subprocess.Popen(cmd, stdout=open(self.log_path, "w"),
                                     stderr=subprocess.STDOUT,
                                     start_new_session=True)

    def log(self):
        return open(self.log_path, errors="replace").read()

    def stop(self):
        os.killpg(self.proc.pid, 2)
        try:
            self.proc.wait(timeout=20)
        except subprocess.TimeoutExpired:
            os.killpg(self.proc.pid, 9)


def wait_for(cond, timeout, what):
    t0 = time.time()
    while not cond():
        if time.time() - t0 > timeout:
            raise RuntimeError(f"timed out waiting for {what}")
        time.sleep(0.05)


def charger(node, rec, model, on):
    """Connect or disconnect the charger and wait until the state shows it.

    The recharge services are one-way (no reply), so the request times out
    by design; whether it took effect is read from the battery state.
    """
    service = battery_topic(model) + ("/recharge/start" if on
                                      else "/recharge/stop")
    node.request(service, Boolean(data=True), Boolean, Empty, 200)
    wait_for(lambda: (rec.last(model)[4] in ("CHARGING", "FULL")) == on,
             30, f"{service} to take effect")


# --- examples --------------------------------------------------------------

def run_packs(node, gz, rec, out):
    wait_for(lambda: gz.log().count("cut off at") >= 3, 600,
             "the three cutoffs")
    time.sleep(1)
    return {"events": {}}


def run_charging(node, gz, rec, out):
    for model, _ in CHARGERS:
        wait_for(lambda: rec.last(model), 60, "the battery state")
        charger(node, rec, model, True)
    for model, _ in CHARGERS:
        wait_for(lambda: rec.last(model)[4] == "FULL", 900, "the end of charge")
    time.sleep(1)
    return {"events": {}}


def run_cutoff(node, gz, rec, out):
    model = "rover"
    cmd = node.advertise("/model/rover/cmd_vel", Twist)
    load = node.advertise(battery_topic(model) + "/power_load", Double)

    def drive(speed, watts):
        for _ in range(3):
            cmd.publish(Twist(linear={"x": speed}))
            load.publish(Double(data=watts))
            time.sleep(0.05)

    def sim_time():
        return rec.last(model)[0]

    def wait_sim(seconds):
        t_end = sim_time() + seconds
        wait_for(lambda: sim_time() >= t_end, 600, f"{seconds} s of sim")

    wait_for(lambda: rec.last(model), 60, "the battery state")
    events = {}
    drive(0.5, 80.0)
    events["drive"] = sim_time()
    wait_for(lambda: "cut off at" in gz.log(), 600, "the cutoff")
    events["cutoff"] = sim_time()
    wait_sim(20)                       # still commanded, but cut off
    events["stop"] = sim_time()
    drive(0.0, 0.0)
    charger(node, rec, model, True)
    events["charger_on"] = sim_time()
    wait_sim(600)
    events["charger_off"] = sim_time()
    charger(node, rec, model, False)
    drive(0.5, 80.0)
    events["drive_again"] = sim_time()
    wait_sim(30)
    drive(0.0, 0.0)
    return {"events": events}


# --- figures ---------------------------------------------------------------

def figure(name, rec, events, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    def cols(rows):
        return [list(c) for c in zip(*rows)]

    if name == "packs":
        fig, ax = plt.subplots(4, 1, sharex=True, figsize=(8, 8))
        styles = [dict(linewidth=3.5, alpha=0.5),
                  dict(linewidth=2, linestyle="--"),
                  dict(linewidth=1, linestyle=":", color="black")]
        for (model, ns, np_), st in zip(PACKS, styles):
            t, v, i, soc, _ = cols(rec.rows[model])
            t = [x / 60 for x in t]
            st = dict(st, label=f"{ns}S{np_}P")
            ax[0].plot(t, v, **st)
            ax[1].plot(t, [x / ns for x in v], **st)
            ax[2].plot(t, [x / np_ for x in i], **st)
            ax[3].plot(t, [100 * x for x in soc], **st)
        ax[0].set_ylabel("pack voltage [V]")
        ax[1].set_ylabel("voltage per cell [V]")
        ax[2].set_ylabel("current per cell [A]")
        ax[3].set_ylabel("state of charge [%]")
        ax[3].set_xlabel("simulated time [min]")
        ax[0].legend(fontsize="small")
        fig.suptitle("Same cell, three packs, 7.5 W per cell")
    elif name == "charging":
        fig, ax = plt.subplots(3, 1, sharex=True, figsize=(8, 7))
        for (model, limit), color in zip(CHARGERS, ("tab:blue", "tab:orange")):
            t, v, i, soc, st = cols(rec.rows[model])
            t = [x / 60 for x in t]
            label = f"limit {limit} V"
            ax[0].plot(t, v, color=color, label=label)
            ax[0].axhline(limit, color=color, linestyle="--", linewidth=0.8)
            ax[1].plot(t, [-x for x in i], color=color, label=label)
            ax[2].plot(t, [100 * x for x in soc], color=color, label=label)
        ax[0].set_ylabel("voltage [V]")
        ax[1].set_ylabel("charge current [A]")
        ax[2].set_ylabel("state of charge [%]")
        ax[2].set_xlabel("simulated time [min]")
        ax[0].legend(fontsize="small")
        fig.suptitle("4S1P packs, CC-CV charge at 1.365 A")
    else:
        t, v, i, soc, _ = cols(rec.rows["rover"])
        to, _, speed = cols(rec.odom)
        fig, ax = plt.subplots(4, 1, sharex=True, figsize=(8, 8.5))
        ax[0].plot(t, v, color="tab:blue")
        ax[0].axhline(12.0, color="gray", linestyle="--", linewidth=1)
        ax[1].plot(t, i, color="tab:red")
        ax[2].plot(to, speed, color="tab:green")
        ax[3].plot(t, [100 * x for x in soc], color="tab:purple")
        ax[0].set_ylabel("voltage [V]")
        ax[1].set_ylabel("current [A]")
        ax[2].set_ylabel("rover speed [m/s]")
        ax[3].set_ylabel("state of charge [%]")
        ax[3].set_xlabel("simulated time [s]")
        for k, (label, x) in enumerate(events.items()):
            for a in ax:
                a.axvline(x, color="black", linewidth=0.6, alpha=0.5)
            ax[0].annotate(label.replace("_", " "), (x, 1.03 + 0.11 * (k % 3)),
                           xycoords=("data", "axes fraction"),
                           fontsize="x-small", ha="center")
        fig.suptitle("Rover on a 4S1P pack with a 12.0 V cutoff")
    for a in fig.axes:
        a.grid(True, alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=110)


EXAMPLES = {"packs": (run_packs, [m for m, _, _ in PACKS], None),
            "charging": (run_charging, [m for m, _ in CHARGERS], None),
            "cutoff": (run_cutoff, ["rover"], "rover")}


def run(name, speed=0, gui=False, out=CACHE):
    os.makedirs(out, exist_ok=True)
    run_fn, models, odom = EXAMPLES[name]
    node = Node()
    rec = Recorder(node, models, odom)
    gz = Gazebo(name, speed, gui, out)
    try:
        result = run_fn(node, gz, rec, out)
    finally:
        gz.stop()
    rec.write(out, name)
    result["log"] = gz.log()
    result["rows"] = rec.rows
    result["odom"] = rec.odom
    result["figure"] = os.path.join(out, f"{name}.png")
    figure(name, rec, result["events"], result["figure"])
    return result


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("example", choices=sorted(EXAMPLES))
    ap.add_argument("--speed", type=float, default=0.0)
    ap.add_argument("--gui", action="store_true")
    ap.add_argument("--out", default=CACHE)
    a = ap.parse_args()
    r = run(a.example, a.speed, a.gui, a.out)
    for line in r["log"].splitlines():
        if "cut off at" in line or "out of battery" in line:
            print(line.strip())
    for model, rows in r["rows"].items():
        t, v, i, soc, st = rows[-1]
        print(f"{model}: t = {t:.0f} s, {v:.3f} V, {i:+.3f} A, "
              f"{100 * soc:.2f} %, {st}")
    print(f"CSV and figure in {a.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
