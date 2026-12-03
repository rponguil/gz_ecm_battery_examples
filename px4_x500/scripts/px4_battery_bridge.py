#!/usr/bin/env python3
"""Close the loop between PX4 SITL and gz_ecm_battery_plugin.

1. Load: PX4 commands the rotor speeds on /<model>/command/motor_speed
   (gz.msgs.Actuators, rad/s). Each rotor of a MulticopterMotorModel produces
   thrust T = kF * w^2 and drag torque Q = kM * T, so its shaft power is
   Q * w = kM * kF * w^3. The electrical power drawn from the battery is the
   sum over rotors divided by the propulsion efficiency, plus a constant
   avionics load. It is published on the plugin's power-load topic.

2. Telemetry: the plugin's BatteryState is sent to PX4 as a MAVLink
   BATTERY_STATUS from a separate component of the same system. PX4 publishes
   it as an external battery and derives its low/critical/emergency warnings
   (BAT_LOW_THR, BAT_CRIT_THR, BAT_EMERGEN_THR) and failsafes from it.
   Start PX4 with its own simulated battery off (SIM_BAT_ENABLE=0 in v1.17;
   SIM_BAT_DRAIN=0 in later versions), or it reports two batteries.

kF and kM default to the motorConstant and momentConstant of PX4's x500
model. The efficiency and the avionics power are assumptions: set them from
the propulsion system you want to represent.
"""

import argparse
import math
import threading
import time

from gz.msgs10.actuators_pb2 import Actuators
from gz.msgs10.battery_state_pb2 import BatteryState
from gz.msgs10.double_pb2 import Double
from gz.transport13 import Node
from pymavlink import mavutil


def parse_args():
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("--model", default="x500_0", help="Gazebo model name")
    p.add_argument("--battery", default="pack", help="<battery_name> in SDF")
    p.add_argument("--kf", type=float, default=8.54858e-06,
                   help="rotor thrust constant [N/(rad/s)^2]")
    p.add_argument("--km", type=float, default=0.016,
                   help="rotor drag-torque to thrust ratio [m]")
    p.add_argument("--efficiency", type=float, default=0.75,
                   help="motor and ESC efficiency (assumed)")
    p.add_argument("--avionics", type=float, default=5.0,
                   help="constant avionics load [W] (assumed)")
    p.add_argument("--cells", type=int, default=4,
                   help="cells in series, for the per-cell voltages")
    p.add_argument("--mavlink", default="udpout:127.0.0.1:14580",
                   help="PX4 MAVLink endpoint (14580 = onboard link, "
                        "instance 0)")
    p.add_argument("--rate", type=float, default=5.0,
                   help="BATTERY_STATUS rate [Hz]")
    return p.parse_args()


class Bridge:
    def __init__(self, a):
        self.a = a
        self.lock = threading.Lock()
        self.state = None
        self.power = 0.0
        prefix = f"/model/{a.model}/battery/{a.battery}"
        self.node = Node()
        self.pub = self.node.advertise(prefix + "/power_load", Double)
        ok1 = self.node.subscribe(Actuators, f"/{a.model}/command/motor_speed",
                                  self.on_motors)
        ok2 = self.node.subscribe(BatteryState, prefix + "/state",
                                  self.on_state)
        if not (ok1 and ok2):
            raise RuntimeError("could not subscribe to the Gazebo topics")
        self.mav = mavutil.mavlink_connection(
            a.mavlink, source_system=1,
            source_component=mavutil.mavlink.MAV_COMP_ID_BATTERY)

    def on_motors(self, msg):
        shaft = sum(self.a.km * self.a.kf * abs(w) ** 3 for w in msg.velocity)
        watts = shaft / self.a.efficiency + self.a.avionics
        with self.lock:
            self.power = watts
        out = Double()
        out.data = watts
        self.pub.publish(out)

    def on_state(self, msg):
        with self.lock:
            self.state = msg

    def send_battery_status(self):
        with self.lock:
            s = self.state
        if s is None:
            return
        cell_mv = int(round(1000.0 * s.voltage / self.a.cells))
        voltages = [min(cell_mv, 65534)] * min(self.a.cells, 10)
        voltages += [65535] * (10 - len(voltages))
        consumed_mah = int(round(1000.0 * (s.capacity - s.charge)))
        self.mav.mav.battery_status_send(
            0,                                          # id
            mavutil.mavlink.MAV_BATTERY_FUNCTION_ALL,
            mavutil.mavlink.MAV_BATTERY_TYPE_LION,
            32767,                                      # temperature unknown
            voltages,
            int(max(min(s.current * 100.0, 32767), -32768)),  # cA
            consumed_mah,
            -1,                                         # energy unknown
            int(max(min(round(100.0 * s.percentage), 100), 0)))

    def run(self):
        period = 1.0 / self.a.rate
        last_hb = 0.0
        while True:
            now = time.monotonic()
            if now - last_hb > 1.0:
                self.mav.mav.heartbeat_send(
                    mavutil.mavlink.MAV_TYPE_BATTERY,
                    mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                last_hb = now
            self.send_battery_status()
            time.sleep(period)


def main():
    a = parse_args()
    if not (0.0 < a.efficiency <= 1.0) or not math.isfinite(a.efficiency):
        raise SystemExit("--efficiency must be in (0, 1]")
    print(f"bridge: model {a.model}, battery {a.battery}, "
          f"efficiency {a.efficiency}, avionics {a.avionics} W, "
          f"MAVLink {a.mavlink}", flush=True)
    Bridge(a).run()


if __name__ == "__main__":
    main()
