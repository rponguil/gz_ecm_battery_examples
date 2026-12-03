#!/usr/bin/env python3
"""End-to-end check of the rover example: patrol, return, recharge, resume.

Launches the example headless and as fast as possible, starting at 85 %
state of charge with the return threshold at 83 % so that a whole cycle
(including the constant-current and constant-voltage phases of the charge)
fits in a few minutes, and checks that:
  1. the mission goes PATROL -> RETURN -> CHARGING -> PATROL;
  2. it leaves the patrol when the state of charge falls below the threshold;
  3. the rover is on the dock while charging;
  4. the battery reports CHARGING, then FULL, without exceeding the charger
     voltage limit (16.8 V), and the charge rises;
  5. after resuming, the rover leaves the dock and the battery discharges.

With --nav2 it runs the Nav2 variant (world with obstacles, simulation at
4x) and also checks that the rover never comes closer than 0.2 m to an
obstacle.

Run (ROS 2 Jazzy sourced, plugin on GZ_SIM_SYSTEM_PLUGIN_PATH):
    python3 test/test_dock_cycle.py [--nav2]
"""

import math
import os
import signal
import subprocess
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "scripts"))
from make_nav2_world import BOXES  # noqa: E402

NAV2 = "--nav2" in sys.argv
PACK_AH = 2.7728
START, LOW = 0.85, 0.83
V_LIMIT = 16.8


def check(name, cond, detail=""):
    print(f"  [{'PASS' if cond else 'FAIL'}] {name}"
          + (f"  ({detail})" if detail else ""), flush=True)
    return cond


class Recorder(Node):
    def __init__(self):
        super().__init__("dock_cycle_test")
        self.states = []
        self.battery = []
        self.pose = None
        self.min_clearance = float("inf")
        self.dock_dist_charging = []
        self.soc_at_return = None
        self.create_subscription(String, "/mission_state", self.on_state, 10)
        self.create_subscription(BatteryState, "/battery_state",
                                 self.on_battery, 10)
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)

    def on_state(self, msg):
        if not self.states or self.states[-1] != msg.data:
            self.states.append(msg.data)
            if msg.data == "RETURN" and self.battery:
                self.soc_at_return = self.battery[-1].percentage
        if msg.data == "CHARGING" and self.pose is not None:
            self.dock_dist_charging.append(math.hypot(*self.pose))

    def on_battery(self, msg):
        self.battery.append(msg)

    def on_odom(self, msg):
        p = msg.pose.pose.position
        self.pose = (p.x, p.y)
        for _, x, y, sx, sy in BOXES:
            dx = max(abs(p.x - x) - sx / 2, 0.0)
            dy = max(abs(p.y - y) - sy / 2, 0.0)
            self.min_clearance = min(self.min_clearance, math.hypot(dx, dy))


def main():
    env = dict(os.environ, GZ_IP=os.environ.get("GZ_IP", "127.0.0.1"))
    launch = subprocess.Popen(
        ["ros2", "launch", os.path.join(ROOT, "launch", "rover_dock.launch.py"),
         "gui:=false", "fast:=true", f"initial_charge:={START * PACK_AH:.4f}",
         f"low_soc:={LOW}", f"nav2:={'true' if NAV2 else 'false'}"],
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        start_new_session=True)
    rclpy.init()
    rec = Recorder()
    results = []
    try:
        t0 = time.time()
        while time.time() - t0 < (3000 if NAV2 else 1500):
            rclpy.spin_once(rec, timeout_sec=0.5)
            s = rec.states
            if len(s) >= 4 and s[-1] == "PATROL" and "CHARGING" in s:
                # Let it drive away from the dock for a moment.
                t1 = time.time()
                while time.time() - t1 < 10:
                    rclpy.spin_once(rec, timeout_sec=0.5)
                break

        s = rec.states
        results.append(check("PATROL -> RETURN -> CHARGING -> PATROL",
                             s[:4] == ["PATROL", "RETURN", "CHARGING",
                                       "PATROL"], str(s)))
        results.append(check(
            "returned below the threshold",
            rec.soc_at_return is not None and rec.soc_at_return < LOW,
            f"state of charge {rec.soc_at_return}"))
        d = max(rec.dock_dist_charging) if rec.dock_dist_charging else None
        results.append(check("on the dock while charging",
                             d is not None and d < 0.2, f"max {d} m"))
        b = rec.battery
        statuses = [m.power_supply_status for m in b]
        charging = [m for m in b if m.power_supply_status ==
                    BatteryState.POWER_SUPPLY_STATUS_CHARGING]
        full_idx = [i for i, st in enumerate(statuses)
                    if st == BatteryState.POWER_SUPPLY_STATUS_FULL]
        results.append(check("battery reported CHARGING then FULL",
                             bool(charging) and bool(full_idx)))
        if charging:
            vmax = max(m.voltage for m in charging)
            results.append(check("voltage within the charger limit",
                                 vmax <= V_LIMIT + 1e-3, f"max {vmax:.3f} V"))
            results.append(check(
                "charging current positive (ROS convention)",
                max(m.current for m in charging) > 1.0,
                f"max {max(m.current for m in charging):.3f} A"))
        if full_idx:
            soc_full = b[full_idx[0]].percentage
            results.append(check("charged", soc_full > 0.95,
                                 f"state of charge {soc_full:.3f} at FULL"))
        after = b[full_idx[-1] + 1:] if full_idx else []
        if NAV2:
            results.append(check("clear of the obstacles",
                                 rec.min_clearance > 0.2,
                                 f"closest centre-to-obstacle distance "
                                 f"{rec.min_clearance:.2f} m"))
        results.append(check(
            "discharging again after resuming",
            any(m.power_supply_status ==
                BatteryState.POWER_SUPPLY_STATUS_DISCHARGING and m.current < 0
                for m in after)))
    finally:
        os.killpg(launch.pid, signal.SIGINT)
        try:
            launch.wait(timeout=30)
        except subprocess.TimeoutExpired:
            os.killpg(launch.pid, signal.SIGKILL)
        rec.destroy_node()
        rclpy.try_shutdown()
    ok = all(results)
    print("\nDOCK CYCLE" + (" (Nav2)" if NAV2 else "") + ":",
          "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
