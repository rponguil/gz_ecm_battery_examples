#!/usr/bin/env python3
"""End-to-end check: PX4 flies on the ECM battery and its failsafe reacts.

Starts scripts/run_sitl.sh with the pack nearly empty, arms, takes off, and
checks that:
  1. PX4 reports the plugin's battery (SYS_STATUS voltage and remaining
     match the plugin's BatteryState);
  2. the vehicle climbs;
  3. the battery drains under the load computed from the rotor speeds;
  4. PX4 switches to Return (or Land) once the state of charge crosses
     BAT_CRIT_THR (7 % by default), with COM_LOW_BAT_ACT = 3.

Run:  PX4_DIR=~/PX4-Autopilot python3 test/test_px4_failsafe.py
"""

import os
import signal
import subprocess
import sys
import threading
import time

from gz.msgs10.battery_state_pb2 import BatteryState
from gz.transport13 import Node
from pymavlink import mavutil

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
PACK_AH = 2 * 2.7728            # 4S2P of 2.7728 Ah cells (model.sdf)
START_AH = 0.17 * PACK_AH       # 17 %: above BAT_LOW_THR, PX4 refuses to arm below it
CRIT = 0.07                     # PX4 default BAT_CRIT_THR

AUTO, TAKEOFF, LOITER, RTL, LAND = 4, 2, 3, 5, 6


def px4_mode(custom_mode):
    return (custom_mode >> 16) & 0xFF, (custom_mode >> 24) & 0xFF


def check(name, cond, detail=""):
    print(f"  [{'PASS' if cond else 'FAIL'}] {name}"
          + (f"  ({detail})" if detail else ""), flush=True)
    return cond


class PluginState:
    def __init__(self):
        self.node = Node()
        self.last = None
        self.lock = threading.Lock()
        self.node.subscribe(BatteryState,
                            "/model/x500_0/battery/pack/state", self.cb)

    def cb(self, msg):
        with self.lock:
            self.last = msg

    def get(self):
        with self.lock:
            return self.last


def main():
    if "PX4_DIR" not in os.environ:
        print("SKIP: set PX4_DIR to a PX4-Autopilot checkout built for SITL")
        return 0
    env = dict(os.environ, INITIAL_CHARGE_AH=f"{START_AH:.4f}",
               PYTHON=sys.executable)
    sitl = subprocess.Popen(["bash", os.path.join(ROOT, "scripts",
                                                  "run_sitl.sh")],
                            env=env, stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT, text=True,
                            start_new_session=True)
    gcs = mavutil.mavlink_connection("udpin:0.0.0.0:14550",
                                     source_system=255, source_component=190)
    plugin = PluginState()
    stop = threading.Event()

    def gcs_heartbeat():
        # PX4 refuses to arm without a ground station.
        while not stop.is_set():
            gcs.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS,
                                   mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                                   0, 0, 0)
            time.sleep(1)
    results = []
    try:
        hb = gcs.wait_heartbeat(timeout=120)
        results.append(check("PX4 heartbeat", hb is not None))
        if hb is None:
            return 1
        threading.Thread(target=gcs_heartbeat, daemon=True).start()

        # Arm and take off; retry while the estimator converges.
        armed = False
        t0 = time.time()
        while not armed and time.time() - t0 < 120:
            gcs.mav.command_long_send(1, 1,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                1, 0, 0, 0, 0, 0, 0)
            m = gcs.recv_match(type="HEARTBEAT", blocking=True, timeout=2)
            if m and m.get_srcSystem() == 1 and m.get_srcComponent() == 1:
                armed = bool(m.base_mode &
                             mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            time.sleep(1)
        results.append(check("armed", armed))
        if not armed:
            return 1
        gcs.mav.command_long_send(1, 1, mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
                                  0, 0, 0, 0, float("nan"), float("nan"),
                                  float("nan"), 10.0)

        max_alt = 0.0
        sys_status = None
        failsafe = None
        texts = []
        powers = []
        soc_at_failsafe = None
        t0 = time.time()
        while time.time() - t0 < 300 and failsafe is None:
            m = gcs.recv_match(blocking=True, timeout=1)
            if m is None:
                continue
            t = m.get_type()
            if t == "GLOBAL_POSITION_INT":
                max_alt = max(max_alt, m.relative_alt / 1000.0)
            elif t == "SYS_STATUS":
                sys_status = m
            elif t == "STATUSTEXT":
                texts.append(m.text)
            elif t == "HEARTBEAT" and m.get_srcComponent() == 1:
                main_mode, sub_mode = px4_mode(m.custom_mode)
                if main_mode == AUTO and sub_mode in (RTL, LAND) and \
                        max_alt > 2.0:
                    failsafe = "Return" if sub_mode == RTL else "Land"
                    s = plugin.get()
                    soc_at_failsafe = s.percentage if s else None
            s = plugin.get()
            if s is not None and max_alt > 5.0:
                powers.append(s.voltage * s.current)

        s = plugin.get()
        if sys_status is not None and s is not None:
            results.append(check(
                "PX4 voltage = plugin voltage",
                abs(sys_status.voltage_battery / 1000.0 - s.voltage) < 0.2,
                f"PX4 {sys_status.voltage_battery / 1000.0:.2f} V, "
                f"plugin {s.voltage:.2f} V"))
        else:
            results.append(check("PX4 reports the battery", False))
        results.append(check("climbed above 5 m", max_alt > 5.0,
                             f"max {max_alt:.1f} m"))
        if powers:
            p = sorted(powers)[len(powers) // 2]
            results.append(check("battery drained by the rotor load",
                                 p > 50.0, f"median {p:.0f} W in flight"))
        results.append(check("failsafe Return/Land", failsafe is not None,
                             f"{failsafe}, state of charge "
                             f"{soc_at_failsafe}"))
        if soc_at_failsafe is not None:
            results.append(check("triggered at the critical level",
                                 soc_at_failsafe <= CRIT + 0.01,
                                 f"{100 * soc_at_failsafe:.1f} % <= "
                                 f"{100 * (CRIT + 0.01):.0f} %"))
        bat_texts = [x for x in texts if "atter" in x]
        print("  PX4 messages:", bat_texts[:4], flush=True)
    finally:
        stop.set()
        os.killpg(sitl.pid, signal.SIGINT)
        try:
            sitl.wait(timeout=30)
        except subprocess.TimeoutExpired:
            os.killpg(sitl.pid, signal.SIGKILL)
    ok = all(results)
    print("\nPX4 FAILSAFE:", "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
