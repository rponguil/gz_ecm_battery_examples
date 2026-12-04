#!/usr/bin/env python3
"""Run the three Gazebo-only examples and check what each one claims.

packs     the three batteries are cut off at the same state of charge and
          at 3.0 V per cell; throughout the run, voltage per cell, current
          per cell and state of charge agree between them.
charging  4.20 V per cell: with this cell the limit is reached only at the
          very end, and the charge ends at full state of charge before the
          current falls to 55 mA. 4.10 V per cell: constant current up to
          16.4 V, then constant voltage with a falling current, ending at
          55 mA short of full.
cutoff    the rover stops after the cutoff although it is still commanded
          to drive (Gazebo stops driving its wheels, and their damping stops
          it); the cutoff holds after the voltage recovers above it;
          the charger releases it and the rover drives again.

Run (plugin on GZ_SIM_SYSTEM_PLUGIN_PATH; no ROS needed):
    python3 test/test_gazebo_only.py [packs] [charging] [cutoff]
"""

import bisect
import os
import re
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "scripts"))
import run_example as ex  # noqa: E402

ANSI = re.compile(r"\x1b\[[0-9;]*m")


def check(name, cond, detail=""):
    print(f"  [{'PASS' if cond else 'FAIL'}] {name}"
          + (f"  ({detail})" if detail else ""), flush=True)
    return cond


def cutoffs(log):
    """(model, voltage, state of charge) of every 'cut off at' line."""
    return [(m, float(v), float(s)) for m, v, s in re.findall(
        r"Model (\S+): battery \[\w+\] cut off at ([\d.]+) V "
        r"\(state of charge ([\d.e-]+)\)", ANSI.sub("", log))]


def interp(rows, col, t):
    ts = [r[0] for r in rows]
    k = bisect.bisect_left(ts, t)
    if k == 0 or k == len(ts):
        return None
    (t0, *a), (t1, *b) = rows[k - 1], rows[k]
    w = (t - t0) / (t1 - t0)
    return a[col - 1] + w * (b[col - 1] - a[col - 1])


def test_packs():
    r = ex.run("packs")
    ok = []
    cuts = {m: (v, s) for m, v, s in cutoffs(r["log"])}
    ok.append(check("three cutoffs", len(cuts) == 3, str(sorted(cuts))))
    socs = [s for _, s in cuts.values()]
    ok.append(check("cut off at the same state of charge",
                    max(socs) - min(socs) < 1e-6, f"{socs[0]:.6f}"))
    per_cell = [cuts[m][0] / ns for m, ns, _ in ex.PACKS if m in cuts]
    ok.append(check("cut off at 3.0 V per cell",
                    all(abs(v - 3.0) < 1e-3 for v in per_cell),
                    ", ".join(f"{v:.4f}" for v in per_cell)))

    ref = r["rows"]["cell_1s1p"]
    t_cut = next(row[0] for row in ref if row[0] > 5 and row[2] < 1e-3)
    times = [t for t in range(60, int(t_cut) - 30, 60)]
    dv = di = ds = 0.0
    for m, ns, np_ in ex.PACKS[1:]:
        rows = r["rows"][m]
        for t in times:
            a = [interp(ref, c, t) for c in (1, 2, 3)]
            b = [interp(rows, c, t) for c in (1, 2, 3)]
            if None in a or None in b:
                continue
            dv = max(dv, abs(b[0] / ns - a[0]))
            di = max(di, abs(b[1] / np_ - a[1]))
            ds = max(ds, abs(b[2] - a[2]))
    detail = (f"{len(times)} instants over {t_cut / 60:.0f} min; largest "
              f"differences {dv * 1e3:.2f} mV, {di * 1e3:.2f} mA, "
              f"{ds * 100:.3f} %")
    ok.append(check("packs agree with the cell, per cell",
                    dv < 2e-3 and di < 2e-3 and ds < 2e-4, detail))
    return all(ok)


def test_charging():
    r = ex.run("charging")
    ok = []
    hi = r["rows"]["pack_4v20"]
    chg = [x for x in hi if x[4] == "CHARGING"]
    full = next(x for x in hi if x[4] == "FULL")
    cv = [x for x in chg if abs(x[2]) < 1.364]
    ok.append(check("4.20 V/cell: voltage within the limit",
                    max(x[1] for x in chg) <= 16.8 + 1e-3,
                    f"max {max(x[1] for x in chg):.4f} V"))
    ok.append(check("4.20 V/cell: limit reached only at the end of the charge",
                    bool(cv) and cv[0][3] > 0.98,
                    f"CV from state of charge {cv[0][3]:.3f}" if cv
                    else "no CV phase"))
    ok.append(check("4.20 V/cell: ends full, before the end-of-charge current",
                    full[3] > 0.9995 and abs(chg[-1][2]) > 0.5,
                    f"state of charge {full[3]:.4f} at FULL with "
                    f"{abs(chg[-1][2]):.2f} A, t = {full[0] / 60:.0f} min"))

    lo = r["rows"]["pack_4v10"]
    chg = [x for x in lo if x[4] == "CHARGING"]
    cv = [x for x in chg if abs(x[2]) < 1.364]
    full = next(x for x in lo if x[4] == "FULL")
    ok.append(check("4.10 V/cell: voltage within the limit",
                    max(x[1] for x in chg) <= 16.4 + 1e-3,
                    f"max {max(x[1] for x in chg):.4f} V"))
    ok.append(check("4.10 V/cell: constant current, then constant voltage",
                    bool(cv) and all(abs(x[1] - 16.4) < 2e-3 for x in cv),
                    f"CV from {cv[0][0] / 60:.0f} min at state of charge "
                    f"{cv[0][3]:.3f}" if cv else "no CV phase"))
    falling = all(b[2] >= a[2] - 1e-4 for a, b in zip(cv, cv[1:]))
    ok.append(check("4.10 V/cell: current falls during CV",
                    falling and abs(cv[-1][2]) < 0.06,
                    f"{abs(cv[0][2]):.3f} A -> {abs(cv[-1][2]):.4f} A"))
    ok.append(check("4.10 V/cell: stops short of full",
                    0.80 < full[3] < 0.95,
                    f"state of charge {full[3]:.3f} at FULL, "
                    f"t = {full[0] / 60:.0f} min"))
    return all(ok)


def test_cutoff():
    r = ex.run("cutoff")
    ev, bat, odom = r["events"], r["rows"]["rover"], r["odom"]
    ok = []
    cuts = cutoffs(r["log"])
    ok.append(check("cut off at 12.0 V", len(cuts) == 1 and
                    abs(cuts[0][1] - 12.0) < 1e-3,
                    f"{cuts[0][1]:.4f} V, state of charge {cuts[0][2]:.4f}"
                    if cuts else "no cutoff"))
    t_cut = next(x[0] for x in bat if x[0] > ev["drive"] + 1
                 and abs(x[2]) < 1e-3)
    before = [o for o in odom if t_cut - 12 < o[0] < t_cut - 2]
    ok.append(check("driving at 0.5 m/s before the cutoff",
                    all(abs(o[2] - 0.5) < 0.01 for o in before)))
    t_stop = next((o[0] for o in odom if o[0] > t_cut and abs(o[2]) < 0.01),
                  None)
    ok.append(check("rover stops after the cutoff, still commanded",
                    t_stop is not None and t_stop - t_cut < 5,
                    f"below 0.01 m/s {t_stop - t_cut:.1f} s after the cutoff"
                    if t_stop else "never stopped"))
    held = [o for o in odom if t_stop and t_stop < o[0] < ev["stop"]]
    moved = max(o[1] for o in held) - min(o[1] for o in held)
    ok.append(check("stays stopped until the charger is connected",
                    moved < 0.01, f"moved {moved * 1e3:.1f} mm in "
                    f"{ev['stop'] - t_stop:.0f} s of driving command"))
    last = [x for x in bat if x[0] < ev["stop"]][-1]
    ok.append(check("cutoff holds after the voltage recovers",
                    last[1] > 12.0 and abs(last[2]) < 1e-3,
                    f"{last[1]:.3f} V, {last[2]:.4f} A"))
    chg = [x for x in bat if ev["charger_on"] + 1 < x[0] < ev["charger_off"]]
    gain = chg[-1][3] - chg[0][3]
    expected = 1.365 * (chg[-1][0] - chg[0][0]) / 3600 / 2.7728
    ok.append(check("charger releases the cutoff and charges",
                    all(x[4] == "CHARGING" for x in chg)
                    and abs(gain - expected) / expected < 0.01,
                    f"+{100 * gain:.2f} % (expected {100 * expected:.2f} %)"))
    again = [o for o in odom if ev["drive_again"] + 5 < o[0]
             < ev["drive_again"] + 25]
    cur = [x for x in bat if ev["drive_again"] + 5 < x[0]
           < ev["drive_again"] + 25]
    ok.append(check("drives again after charging",
                    all(abs(o[2] - 0.5) < 0.01 for o in again)
                    and min(x[2] for x in cur) > 5,
                    f"{min(x[2] for x in cur):.2f}-{max(x[2] for x in cur):.2f}"
                    " A at 80 W"))
    return all(ok)


TESTS = {"packs": test_packs, "charging": test_charging,
         "cutoff": test_cutoff}


def main(names):
    results = {}
    for name in names or list(TESTS):
        print(f"\n{name}:", flush=True)
        t0 = time.time()
        results[name] = TESTS[name]()
        print(f"  ({time.time() - t0:.0f} s)")
    print("\nGAZEBO-ONLY:", "PASS" if all(results.values()) else "FAIL",
          {k: "PASS" if v else "FAIL" for k, v in results.items()})
    return 0 if all(results.values()) else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
