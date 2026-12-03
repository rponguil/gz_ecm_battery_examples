#!/usr/bin/env python3
"""Patrol, return to the dock on low battery, recharge, resume.

States: PATROL -> RETURN (state of charge below `low_soc`) -> CHARGING
(charger connected on the dock) -> PATROL (battery reports FULL).

The electrical load published for the battery plugin is
    P = base_power + (c_rr * mass * g * |v| + c_turn * |w|) / efficiency
i.e. the on-board electronics plus the drive power to overcome rolling
resistance and to turn; on the dock the robot idles at dock_power. The
charger supplies that load first, so it slows the charge. base_power,
dock_power, c_rr, c_turn and efficiency are assumptions (ROS parameters);
set them for the robot you represent.

Topics (bridged to Gazebo by config/bridge.yaml):
  sub /odom (nav_msgs/Odometry), /battery_state (sensor_msgs/BatteryState)
  pub /cmd_vel (geometry_msgs/Twist), /power_load (std_msgs/Float64, W),
      /charger/start and /charger/stop (std_msgs/Bool),
      /mission_state (std_msgs/String)
"""

import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool, Float64, String

G = 9.81


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class RoverMission(Node):
    def __init__(self):
        super().__init__("rover_mission")
        p = self.declare_parameter
        self.waypoints = [(4.0, 0.0), (4.0, 4.0), (-4.0, 4.0), (-4.0, -2.0)]
        self.dock = (0.0, 0.0)
        self.low_soc = p("low_soc", 0.25).value
        self.max_v = p("max_speed", 0.6).value
        self.max_w = p("max_turn_rate", 1.2).value
        self.base_power = p("base_power", 15.0).value     # W, assumed
        self.dock_power = p("dock_power", 2.0).value      # W on the dock, assumed
        self.mass = p("mass", 5.1).value                  # kg, as in the SDF
        self.c_rr = p("rolling_resistance", 0.03).value   # assumed
        self.c_turn = p("turn_power", 4.0).value          # W per rad/s, assumed
        self.efficiency = p("efficiency", 0.7).value      # assumed

        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.load_pub = self.create_publisher(Float64, "/power_load", 10)
        self.start_pub = self.create_publisher(Bool, "/charger/start", 10)
        self.stop_pub = self.create_publisher(Bool, "/charger/stop", 10)
        self.state_pub = self.create_publisher(String, "/mission_state", 10)
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.create_subscription(BatteryState, "/battery_state",
                                 self.on_battery, 10)

        self.pose = None
        self.battery = None
        self.state = "PATROL"
        self.wp = 0
        self.v = 0.0
        self.w = 0.0
        self.create_timer(0.05, self.step)

    def on_odom(self, msg):
        o = msg.pose.pose
        self.pose = (o.position.x, o.position.y, yaw_of(o.orientation))

    def on_battery(self, msg):
        self.battery = msg

    def set_state(self, s):
        if s != self.state:
            self.get_logger().info(f"{self.state} -> {s}")
            self.state = s

    def drive_to(self, target, tol=0.2):
        x, y, th = self.pose
        dx, dy = target[0] - x, target[1] - y
        dist = math.hypot(dx, dy)
        if dist < tol:
            return True
        err = wrap(math.atan2(dy, dx) - th)
        self.w = max(-self.max_w, min(self.max_w, 2.0 * err))
        self.v = self.max_v * max(0.0, math.cos(err)) * min(1.0, dist)
        return False

    def step(self):
        if self.pose is None or self.battery is None:
            return
        soc = self.battery.percentage
        status = self.battery.power_supply_status
        self.v = self.w = 0.0

        if self.state == "PATROL":
            if soc < self.low_soc:
                self.set_state("RETURN")
            elif self.drive_to(self.waypoints[self.wp]):
                self.wp = (self.wp + 1) % len(self.waypoints)
        elif self.state == "RETURN":
            if self.drive_to(self.dock, tol=0.1):
                self.start_pub.publish(Bool(data=True))
                self.set_state("CHARGING")
        elif self.state == "CHARGING":
            if status == BatteryState.POWER_SUPPLY_STATUS_FULL:
                self.stop_pub.publish(Bool(data=True))
                self.set_state("PATROL")
            elif status != BatteryState.POWER_SUPPLY_STATUS_CHARGING:
                self.start_pub.publish(Bool(data=True))   # until it connects

        cmd = Twist()
        cmd.linear.x = self.v
        cmd.angular.z = self.w
        self.cmd_pub.publish(cmd)
        drive = self.c_rr * self.mass * G * abs(self.v) + \
            self.c_turn * abs(self.w)
        base = self.dock_power if self.state == "CHARGING" else self.base_power
        self.load_pub.publish(Float64(data=base + drive / self.efficiency))
        self.state_pub.publish(String(data=self.state))


def main():
    rclpy.init()
    node = RoverMission()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
