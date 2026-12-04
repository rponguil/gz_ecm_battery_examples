#!/usr/bin/env python3
"""End-to-end check of the live-plot example: what the plot shows is the model.

Runs the bench headless at 4x for 425 simulated seconds (four pulses, two
at 40 W and two at 80 W, each followed by a 60 s rest), lets battery_plot.py write its CSV and figure, and
checks against the parameters in worlds/battery_bench.sdf that:
  1. the voltage step at the start of each pulse is the ohmic drop, I*R0;
  2. after each pulse the voltage relaxes with the time constant R1*C1 and
     recovers I*R1, the polarization of the RC branch;
  3. the battery delivers the requested power (-V*I);
  4. the state of charge falls by the charge drawn (coulomb counting) and
     stays constant during the rests;
  5. the plot node kept up (no gaps) and wrote the figure.
R0, R1 and C1 are per cell; the 4S1P pack has 4*R0 and 4*R1 and the same
time constant.

Run (ROS 2 Jazzy sourced, plugin on GZ_SIM_SYSTEM_PLUGIN_PATH):
    python3 test/test_bench.py
"""

import csv
import math
import os
import re
import signal
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
DURATION = 425.0
SPEED = 4     # 50 state messages per wall second -> 12.5 per simulated s
OUT = os.path.join(os.environ.get("XDG_CACHE_HOME",
                                  os.path.expanduser("~/.cache")),
                   "gz_ecm_battery_examples", "ros2_live_plot")


def check(name, cond, detail=""):
    print(f"  [{'PASS' if cond else 'FAIL'}] {name}"
          + (f"  ({detail})" if detail else ""), flush=True)
    return cond


def world_params():
    text = open(os.path.join(ROOT, "worlds", "battery_bench.sdf")).read()

    def get(tag):
        return float(re.search(rf"<{tag}>([^<]+)</{tag}>", text).group(1))
    ns, np_ = get("series_cells"), get("parallel_cells")
    return {"r0": get("r0") * ns / np_, "r1": get("r1") * ns / np_,
            "tau": get("r1") * get("c1"), "capacity": get("capacity") * np_}


def run_bench(csv_path, png_path):
    for f in (csv_path, png_path):
        if os.path.exists(f):
            os.remove(f)
    env = dict(os.environ, GZ_IP=os.environ.get("GZ_IP", "127.0.0.1"))
    launch = subprocess.Popen(
        ["ros2", "launch",
         os.path.join(ROOT, "launch", "battery_bench.launch.py"),
         "headless:=true", f"speed:={SPEED}", "window:=0",
         f"duration:={DURATION}", f"csv:={csv_path}", f"save:={png_path}"],
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        start_new_session=True)
    try:
        t0 = time.time()
        while time.time() - t0 < 300 and not os.path.exists(png_path):
            time.sleep(1)
        time.sleep(2)               # let the figure finish writing
    finally:
        os.killpg(launch.pid, signal.SIGINT)
        try:
            launch.wait(timeout=30)
        except subprocess.TimeoutExpired:
            os.killpg(launch.pid, signal.SIGKILL)


def at(rows, t):
    """First sample at or after time t."""
    return next(r for r in rows if r["t"] >= t)


def main():
    p = world_params()
    os.makedirs(OUT, exist_ok=True)
    csv_path = os.path.join(OUT, "test_bench.csv")
    png_path = os.path.join(OUT, "test_bench.png")
    run_bench(csv_path, png_path)

    results = []
    if not check("plot node wrote the CSV", os.path.exists(csv_path)):
        print("\nBENCH: FAIL")
        return 1
    rows = []
    for r in csv.DictReader(open(csv_path)):
        req = float(r["power_request_w"])
        rows.append({"t": float(r["time_s"]), "v": float(r["voltage_v"]),
                     "i": float(r["current_a"]),
                     "soc": float(r["state_of_charge"]),
                     "p": float(r["power_out_w"]),
                     "req": 0.0 if math.isnan(req) else req})

    gaps = max(b["t"] - a["t"] for a, b in zip(rows, rows[1:]))
    span = rows[-1]["t"] - rows[0]["t"]
    results.append(check("plot node kept up with the simulation",
                         span >= DURATION - 1 and gaps < 0.2,
                         f"{len(rows)} samples over {span:.0f} s, "
                         f"largest gap {gaps:.2f} s"))
    size = os.path.getsize(png_path) if os.path.exists(png_path) else 0
    results.append(check("figure written", size > 20000, f"{size} bytes"))

    starts = [b["t"] for a, b in zip(rows, rows[1:])
              if a["req"] == 0 and b["req"] > 0]
    ends = [b["t"] for a, b in zip(rows, rows[1:])
            if a["req"] > 0 and b["req"] == 0]
    pulses = [(s, e) for s, e in zip(starts, ends) if e > s]
    results.append(check("four pulses seen", len(pulses) == 4,
                         f"{[(round(s), round(e)) for s, e in pulses]}"))

    print(f"  pack: R0 {p['r0'] * 1e3:.1f} mOhm, R1 {p['r1'] * 1e3:.1f} "
          f"mOhm, tau {p['tau']:.2f} s")
    for k, (s, e) in enumerate(pulses):
        before = [r for r in rows if r["t"] < s][-1]
        step = at(rows, s + 0.5)
        r_step = (before["v"] - step["v"]) / abs(step["i"] - before["i"])
        req = step["req"]
        results.append(check(
            f"pulse {k + 1} ({req:.0f} W): voltage step = I*R0",
            abs(r_step - p["r0"]) / p["r0"] < 0.05,
            f"{(before['v'] - step['v']) * 1e3:.0f} mV at "
            f"{abs(step['i']):.2f} A -> {r_step * 1e3:.1f} mOhm"))

        inside = [r for r in rows if s + 2 <= r["t"] < e - 0.1]
        delivered = sum(r["p"] for r in inside) / len(inside)
        results.append(check(
            f"pulse {k + 1}: delivered power = requested",
            abs(delivered - req) / req < 0.01,
            f"{delivered:.2f} W of {req:.0f} W"))

        i_end = abs([r for r in rows if r["t"] < e][-1]["i"])
        a, b = at(rows, e + 0.5), at(rows, e + 59.5)
        rise = b["v"] - a["v"]
        # Branch current at the end of a 30 s pulse, then its decay between
        # 0.5 s and 59.5 s into the rest.
        i_rc = i_end * (1 - math.exp(-(e - s) / p["tau"]))
        expected = i_rc * p["r1"] * (math.exp(-0.5 / p["tau"])
                                     - math.exp(-59.5 / p["tau"]))
        results.append(check(
            f"pulse {k + 1}: relaxation recovers I*R1",
            abs(rise - expected) / expected < 0.15,
            f"{rise * 1e3:.1f} mV, expected {expected * 1e3:.1f} mV"))
        target = a["v"] + (1 - math.exp(-1)) * rise
        t63 = next(r["t"] for r in rows if r["t"] >= a["t"]
                   and r["v"] >= target) - a["t"]
        results.append(check(
            f"pulse {k + 1}: relaxation time constant = R1*C1",
            abs(t63 - p["tau"]) / p["tau"] < 0.15,
            f"{t63:.2f} s"))

    rest = [r for r in rows if r["req"] == 0 and
            all(not (s - 0.1 <= r["t"] <= s + 0.5 or e <= r["t"] <= e + 1)
                for s, e in pulses)]
    results.append(check("no current during the rests",
                         max(abs(r["i"]) for r in rest) < 1e-3,
                         f"max {max(abs(r['i']) for r in rest):.1e} A"))
    drawn = sum(-a["i"] * (b["t"] - a["t"]) for a, b in zip(rows, rows[1:]))
    d_soc = rows[0]["soc"] - rows[-1]["soc"]
    expected = drawn / 3600 / p["capacity"]
    results.append(check(
        "state of charge falls by the charge drawn",
        abs(d_soc - expected) / expected < 0.01,
        f"{100 * d_soc:.3f} % vs {100 * expected:.3f} % from the current"))

    ok = all(results)
    print(f"\nfiles: {csv_path}\n       {png_path}")
    print("BENCH:", "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
