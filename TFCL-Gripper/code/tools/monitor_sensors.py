#!/usr/bin/env python3
"""Print per-second activity of both FlexiTacs and both load cells (no GUI).

  python3 tools/monitor_sensors.py --seconds 45

FlexiTac: sum / max of (frame - baseline) over the active 12 x 32 taxels.
Load cell: largest |counts - tare| within each second.
Do not touch the fingers for the first few seconds (baseline / tare).
"""
import argparse
import time

import numpy as np

from sensors import open_all


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seconds", type=float, default=30)
    args = ap.parse_args()
    readers = open_all()
    names = list(readers)
    while not all(r.ready for r in readers.values()):
        time.sleep(0.1)
    print("   t  " + "".join(f"{n + (' sum/max' if n.startswith('flexitac') else ''):>25s}" for n in names),
          flush=True)

    t0 = time.time()
    peak = {n: [0.0, 0.0] for n in names}
    next_print = t0 + 1.0
    while time.time() - t0 < args.seconds:
        for n, r in readers.items():
            if n.startswith("flexitac"):
                d = np.clip(r.frame, 0, None)
                peak[n] = [max(peak[n][0], float(d.sum())), max(peak[n][1], float(d.max()))]
            else:
                peak[n][0] = max(peak[n][0], abs(r.value))
        if time.time() >= next_print:
            cells = [f"{p[0]:.0f}/{p[1]:.0f}" if n.startswith("flexitac") else f"{p[0]:.0f}"
                     for n, p in peak.items()]
            print(f"{time.time() - t0:4.0f}s " + "".join(f"{c:>25s}" for c in cells), flush=True)
            peak = {n: [0.0, 0.0] for n in names}
            next_print += 1.0
        time.sleep(0.01)


if __name__ == "__main__":
    main()
