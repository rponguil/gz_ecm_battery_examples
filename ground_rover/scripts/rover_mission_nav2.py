#!/usr/bin/env python3
"""Nav2 version of rover_mission.py: same battery logic, Nav2 drives.

PATROL (NavigateToPose through the waypoints) -> RETURN (state of charge
below `low_soc`: the current goal is cancelled and Nav2 drives to the dock)
-> CHARGING (charger connected) -> PATROL (battery reports FULL).

The power load is the same model as in rover_mission.py, computed from the
velocity in the odometry; see that file for the assumptions.
"""

import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool, Float64, String

G = 9.81
WAYPOINTS = [(4.0, 0.0), (4.0, 4.0), (-4.0, 4.0), (-4.0, -2.0)]
DOCK = (0.0, 0.0)


class Mission:
    def __init__(self):
        self.nav = BasicNavigator(node_name="rover_mission")
        n = self.nav
        p = n.declare_parameter
        self.low_soc = p("low_soc", 0.25).value
        self.base_power = p("base_power", 15.0).value     # W, assumed
        self.dock_power = p("dock_power", 2.0).value      # W, assumed
        self.mass = p("mass", 5.1).value                  # kg, as in the SDF
        self.c_rr = p("rolling_resistance", 0.03).value   # assumed
        self.c_turn = p("turn_power", 4.0).value          # W per rad/s, assumed
        self.efficiency = p("efficiency", 0.7).value      # assumed

        self.load_pub = n.create_publisher(Float64, "/power_load", 10)
        self.start_pub = n.create_publisher(Bool, "/charger/start", 10)
        self.stop_pub = n.create_publisher(Bool, "/charger/stop", 10)
        self.state_pub = n.create_publisher(String, "/mission_state", 10)
        n.create_subscription(Odometry, "/odom", self.on_odom, 10)
        n.create_subscription(BatteryState, "/battery_state",
                              self.on_battery, 10)
        n.create_timer(0.1, self.publish_load)
        self.v = self.w = 0.0
        self.pos = None
        self.battery = None
        self.state = "PATROL"
        self.wp = 0

    def on_odom(self, msg):
        self.v = msg.twist.twist.linear.x
        self.w = msg.twist.twist.angular.z
        p = msg.pose.pose.position
        self.pos = (p.x, p.y)

    def on_battery(self, msg):
        self.battery = msg

    def publish_load(self):
        drive = self.c_rr * self.mass * G * abs(self.v) + \
            self.c_turn * abs(self.w)
        base = self.dock_power if self.state == "CHARGING" else self.base_power
        self.load_pub.publish(Float64(data=base + drive / self.efficiency))
        self.state_pub.publish(String(data=self.state))

    def set_state(self, s):
        if s != self.state:
            self.nav.get_logger().info(f"{self.state} -> {s}")
            self.state = s

    def pose(self, xy):
        ps = PoseStamped()
        ps.header.frame_id = "map"
        ps.header.stamp = self.nav.get_clock().now().to_msg()
        ps.pose.position.x, ps.pose.position.y = xy
        ps.pose.orientation.w = 1.0
        return ps

    def spin(self, seconds=0.1):
        rclpy.spin_once(self.nav, timeout_sec=seconds)

    def run(self):
        # No localizer: map -> odom is a fixed transform.
        self.nav.waitUntilNav2Active(localizer="robot_localization")
        while self.battery is None:
            self.spin()
        self.nav.goToPose(self.pose(WAYPOINTS[self.wp]))
        while rclpy.ok():
            self.spin()
            soc = self.battery.percentage
            status = self.battery.power_supply_status
            if self.state == "PATROL":
                if soc < self.low_soc:
                    self.nav.cancelTask()
                    self.set_state("RETURN")
                    self.nav.goToPose(self.pose(DOCK))
                elif self.nav.isTaskComplete():
                    if self.nav.getResult() == TaskResult.SUCCEEDED:
                        self.wp = (self.wp + 1) % len(WAYPOINTS)
                    self.nav.goToPose(self.pose(WAYPOINTS[self.wp]))
            elif self.state == "RETURN":
                if self.nav.isTaskComplete():
                    d = math.hypot(*self.pos) if self.pos else 1e9
                    if self.nav.getResult() == TaskResult.SUCCEEDED and d < 0.2:
                        self.start_pub.publish(Bool(data=True))
                        self.set_state("CHARGING")
                    else:
                        self.nav.goToPose(self.pose(DOCK))
            elif self.state == "CHARGING":
                if status == BatteryState.POWER_SUPPLY_STATUS_FULL:
                    self.stop_pub.publish(Bool(data=True))
                    self.set_state("PATROL")
                    self.nav.goToPose(self.pose(WAYPOINTS[self.wp]))
                elif status != BatteryState.POWER_SUPPLY_STATUS_CHARGING:
                    self.start_pub.publish(Bool(data=True))


def main():
    rclpy.init()
    m = Mission()
    try:
        m.run()
    except KeyboardInterrupt:
        pass
    finally:
        m.nav.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
