#!/usr/bin/env python3
"""Live view of both FlexiTacs (heatmaps) and both load cells (traces).

  python3 tools/visualize_sensors.py

On start it initializes for a few seconds: do NOT touch the fingers until the banner
turns green ("READY"). Then press a finger and see which heatmap / trace reacts.
Keys: r = re-initialize (new baseline / tare), q = quit.
"""
import time

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FuncAnimation

from sensors import ACTIVE_ROWS, COLS, open_all

HEAT_MAX = 60           # heatmap color scale (counts above baseline)
TRACE_SECONDS = 10
TRACE_MIN_RANGE = 2000  # keep y-range at least this, so noise does not look like a press


def main():
    readers = open_all()
    tac_names, lc_names = ["flexitac_left", "flexitac_right"], ["loadcell_left", "loadcell_right"]

    fig, axes = plt.subplots(2, 2, figsize=(13, 7))
    banner = fig.suptitle("", fontsize=18, fontweight="bold")
    ims, lines = {}, {}
    for ax, n in zip(axes[0], tac_names):
        ims[n] = ax.imshow(np.zeros((ACTIVE_ROWS, COLS)), vmin=0, vmax=HEAT_MAX, cmap="inferno", aspect="auto")
        ax.set_xticks([]); ax.set_yticks([])
    for ax, n in zip(axes[1], lc_names):
        lines[n], = ax.plot([], [], lw=2)
        ax.set_xlim(-TRACE_SECONDS, 0); ax.set_xlabel("time (s)"); ax.set_ylabel("counts - tare")
        ax.grid(alpha=0.3)
    fig.colorbar(ims[tac_names[1]], ax=axes[0].tolist(), shrink=0.8, label="counts above baseline")

    def on_key(e):
        if e.key == "r":
            for r in readers.values():
                r.reinit()
        elif e.key == "q":
            plt.close(fig)
    fig.canvas.mpl_connect("key_press_event", on_key)

    def update(_):
        if all(r.ready for r in readers.values()):
            banner.set_text("READY - press a finger    (r = re-init, q = quit)")
            banner.set_color("green")
        else:
            banner.set_text("INITIALIZING - do NOT touch the fingers")
            banner.set_color("red")
        for ax, n in zip(axes[0], tac_names):
            t = readers[n]
            d = np.clip(t.frame, 0, None) if t.ready else np.zeros((ACTIVE_ROWS, COLS))
            ims[n].set_data(d)
            rows = f"rows {t.rows.start}-{t.rows.stop - 1}" if t.rows else ""
            ax.set_title(f"{n} ({rows})   max {d.max():.0f}   sum {d.sum():.0f}   {t.fps:.0f} fps",
                         color="crimson" if d.max() > 25 else "black")
        now = time.time()
        for ax, n in zip(axes[1], lc_names):
            tr = list(readers[n].trace)
            if tr:
                t = np.array([p[0] - now for p in tr]); y = np.array([p[1] for p in tr])
                lines[n].set_data(t, y)
                lo, hi = min(y.min(), -TRACE_MIN_RANGE / 2), max(y.max(), TRACE_MIN_RANGE / 2)
                ax.set_ylim(lo - 0.1 * (hi - lo), hi + 0.1 * (hi - lo))
            else:
                lines[n].set_data([], [])
            cur = readers[n].value
            ax.set_title(f"{n}   now {cur:+.0f}", color="crimson" if abs(cur) > 5000 else "black")
        return []

    anim = FuncAnimation(fig, update, interval=50, cache_frame_data=False)  # noqa: F841 (keep ref)
    plt.show()


if __name__ == "__main__":
    main()
