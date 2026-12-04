#!/usr/bin/env python3
"""Publish a repeating power-load profile on /power_load (std_msgs/Float64, W).

The profile is a list of (duration [s], power [W]) steps, flattened into the
`profile` parameter and repeated forever. The default alternates rests with
discharge pulses of about 1C and 2C for the 4S1P bench pack:

    60 s at 0 W, 30 s at 40 W, 60 s at 0 W, 30 s at 80 W

so that the plot shows the ohmic drop at the start of a pulse, the slower
polarization of the RC branch and the relaxation during the rests.

    python3 load_profile.py --ros-args -p use_sim_time:=true \
        -p profile:="[60.0, 0.0, 30.0, 40.0, 60.0, 0.0, 30.0, 80.0]"
"""

import signal

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64

DEFAULT = [60.0, 0.0, 30.0, 40.0, 60.0, 0.0, 30.0, 80.0]


class LoadProfile(Node):
    def __init__(self):
        super().__init__("load_profile")
        flat = list(self.declare_parameter("profile", DEFAULT).value)
        if len(flat) < 2 or len(flat) % 2:
            raise ValueError("profile must be pairs of (duration, power)")
        self.steps = list(zip(flat[0::2], flat[1::2]))
        self.period = sum(d for d, _ in self.steps)
        self.pub = self.create_publisher(Float64, "/power_load", 10)
        self.t0 = None
        self.create_timer(0.05, self.tick)

    def power_at(self, t):
        t = t % self.period
        for duration, power in self.steps:
            if t < duration:
                return power
            t -= duration
        return self.steps[-1][1]

    def tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now == 0.0:          # simulation clock not received yet
            return
        if self.t0 is None:
            self.t0 = now
        self.pub.publish(Float64(data=float(self.power_at(now - self.t0))))


def main():
    rclpy.init()
    node = LoadProfile()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
