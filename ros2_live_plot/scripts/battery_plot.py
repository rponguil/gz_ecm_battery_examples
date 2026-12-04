#!/usr/bin/env python3
"""Live plot of a sensor_msgs/BatteryState topic, with optional CSV and PNG.

Works with any battery that publishes BatteryState on ROS 2: the bench of
this example, the ground_rover example, or a robot of your own bridged from
gz_ecm_battery_plugin. Four panels share the simulated time axis (from the
message header): terminal voltage, current, power and state of charge. If a
std_msgs/Float64 power request is published on `load_topic`, it is drawn
over the power that the battery actually delivers.

    python3 battery_plot.py --ros-args -p use_sim_time:=true
    python3 battery_plot.py --ros-args -p topic:=/battery_state \
        -p window:=120.0 -p csv:=run.csv -p save:=run.png

Parameters:
  topic          BatteryState topic (/battery_state)
  load_topic     power request [W], drawn if published (/power_load)
  window         seconds of simulated time on screen; 0 = everything (300)
  sample_period  keep one sample every this many simulated seconds (0.02)
  csv            write all kept samples to this file on exit ('')
  save           save the figure to this file on exit ('')
  duration       stop after this many simulated seconds; 0 = run until the
                 window is closed or Ctrl+C (0)
  headless       no window, only csv/save (false)

Sign convention: ROS (REP 147 / sensor_msgs), current negative while
discharging, so the power out of the battery is -V*I.
"""

import csv
import signal
import threading

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Float64

STATUS = {BatteryState.POWER_SUPPLY_STATUS_UNKNOWN: "UNKNOWN",
          BatteryState.POWER_SUPPLY_STATUS_CHARGING: "CHARGING",
          BatteryState.POWER_SUPPLY_STATUS_DISCHARGING: "DISCHARGING",
          BatteryState.POWER_SUPPLY_STATUS_NOT_CHARGING: "NOT_CHARGING",
          BatteryState.POWER_SUPPLY_STATUS_FULL: "FULL"}
COLUMNS = ["time_s", "voltage_v", "current_a", "state_of_charge",
           "power_out_w", "power_request_w", "status"]


class Recorder(Node):
    def __init__(self):
        super().__init__("battery_plot")
        p = self.declare_parameter
        self.topic = p("topic", "/battery_state").value
        self.load_topic = p("load_topic", "/power_load").value
        self.window = p("window", 300.0).value
        self.sample_period = p("sample_period", 0.02).value
        self.csv_path = p("csv", "").value
        self.save_path = p("save", "").value
        self.duration = p("duration", 0.0).value
        self.headless = p("headless", False).value

        self.lock = threading.Lock()
        self.rows = []               # one tuple per kept sample, as COLUMNS
        self.request = float("nan")  # latest power request [W]
        self.t_first = None
        self.create_subscription(BatteryState, self.topic, self.on_battery,
                                 qos_profile_sensor_data)
        self.create_subscription(Float64, self.load_topic, self.on_load, 10)

    def on_load(self, msg):
        self.request = msg.data

    def on_battery(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        with self.lock:
            if self.rows and t - self.rows[-1][0] < self.sample_period:
                return
            if self.t_first is None:
                self.t_first = t
            self.rows.append((t, msg.voltage, msg.current, msg.percentage,
                              -msg.voltage * msg.current, self.request,
                              STATUS.get(msg.power_supply_status, "?")))

    def snapshot(self):
        with self.lock:
            return list(self.rows)

    def finished(self):
        with self.lock:
            return (self.duration > 0 and self.rows and
                    self.rows[-1][0] - self.t_first >= self.duration)

    def write_csv(self):
        rows = self.snapshot()
        with open(self.csv_path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(COLUMNS)
            w.writerows(rows)
        self.get_logger().info(f"{len(rows)} samples written to "
                               f"{self.csv_path}")


class Figure:
    def __init__(self, plt, rec):
        self.plt, self.rec = plt, rec
        self.fig, axes = plt.subplots(4, 1, sharex=True, figsize=(9, 8))
        self.ax_v, self.ax_i, self.ax_p, self.ax_s = axes
        self.l_v, = self.ax_v.plot([], [], color="tab:blue")
        self.l_i, = self.ax_i.plot([], [], color="tab:red")
        self.l_p, = self.ax_p.plot([], [], color="tab:green",
                                   label="delivered (-V*I)")
        self.l_r, = self.ax_p.plot([], [], color="black", linestyle="--",
                                   linewidth=1, label="requested")
        self.l_s, = self.ax_s.plot([], [], color="tab:purple")
        self.ax_v.set_ylabel("voltage [V]")
        self.ax_i.set_ylabel("current [A]")
        self.ax_p.set_ylabel("power [W]")
        self.ax_s.set_ylabel("state of charge [%]")
        self.ax_s.set_xlabel("simulated time [s]")
        self.ax_p.legend(loc="upper left", fontsize="small")
        for ax in axes:
            ax.grid(True, alpha=0.3)
        self.title = self.fig.suptitle(f"{rec.topic}: waiting for data")
        self.fig.tight_layout()

    def update(self):
        rows = self.rec.snapshot()
        if not rows:
            return
        t_end = rows[-1][0]
        if self.rec.window > 0:
            t_start = t_end - self.rec.window
            rows = [r for r in rows if r[0] >= t_start]
        cols = list(zip(*rows))
        t = [x - self.rec.t_first for x in cols[0]]
        self.l_v.set_data(t, cols[1])
        self.l_i.set_data(t, cols[2])
        self.l_p.set_data(t, cols[4])
        self.l_r.set_data(t, cols[5])
        self.l_s.set_data(t, [100 * s for s in cols[3]])
        for ax in (self.ax_v, self.ax_i, self.ax_p, self.ax_s):
            ax.relim()
            ax.autoscale_view()
        self.ax_s.set_xlim(t[0], max(t[-1], t[0] + 1))
        last = rows[-1]
        self.title.set_text(
            f"{self.rec.topic}   {last[6]}   {last[1]:.2f} V   "
            f"{last[2]:+.2f} A   {100 * last[3]:.1f} %")


def spin(node):
    try:
        rclpy.spin(node)
    except ExternalShutdownException:   # Ctrl+C: the main thread saves
        pass


def main():
    rclpy.init()
    rec = Recorder()
    import matplotlib
    if rec.headless:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    spinner = threading.Thread(target=spin, args=(rec,), daemon=True)
    spinner.start()
    fig = Figure(plt, rec)
    try:
        if rec.headless:
            while rclpy.ok() and not rec.finished():
                spinner.join(timeout=0.5)
        else:
            plt.show(block=False)
            while (rclpy.ok() and plt.fignum_exists(fig.fig.number)
                   and not rec.finished()):
                fig.update()
                plt.pause(0.2)
    except KeyboardInterrupt:
        pass
    finally:
        # ros2 launch and the terminal may both deliver Ctrl+C: ignore the
        # second one so that it does not interrupt the files being written.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        if rec.csv_path:
            rec.write_csv()
        if rec.save_path:
            fig.update()
            fig.fig.savefig(rec.save_path, dpi=120)
            rec.get_logger().info(f"figure saved to {rec.save_path}")
        rec.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
