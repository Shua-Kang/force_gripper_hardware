#!/usr/bin/env python3
"""Host driver for the OpenRB-150 gripper (firmware/control_gripper_width_force).

Two ports:
  command  OpenRB-150 USB CDC   <initialization> | <open> | <"pos",l,r> | <"pwm",l,r>
  status   CP2102 @ 1 Mbps      50 Hz "<1,pos,tgt,pwm,2,pos,tgt,pwm>"
Positions are normalized per finger, 0 = open, 1 = closed (limits found by
<initialization>); PWM is normalized to -1..1. Motor ID 1 = left, ID 2 = right.

Usage:
  python3 tools/gripper.py test        # initialize, close/open each finger, print status + load cells
  python3 tools/gripper.py init        # run the open/close limit calibration only
  python3 tools/gripper.py pos 0.3 0.3 # move both fingers to a normalized position
"""
import glob
import os
import re
import sys
import threading
import time

import serial

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from sensors import _vidpid  # noqa: E402

CP2102 = "10c4:ea60"
STATUS = re.compile(rb"<1,([-\d.]+),([-\d.]+),([-\d.]+),2,([-\d.]+),([-\d.]+),([-\d.]+)>")


def find_gripper_ports():
    cmd = glob.glob("/dev/serial/by-id/usb-ROBOTIS_OpenRB-150*")
    stat = [p for p in sorted(glob.glob("/dev/ttyUSB*")) if _vidpid(p) == CP2102]
    if not cmd or not stat:
        raise RuntimeError(f"gripper ports not found: command={cmd} status={stat}")
    return cmd[0], stat[0]


class Gripper:
    """`state` = {'left': (pos, tgt, pwm), 'right': (pos, tgt, pwm), 't': time}, updated at 50 Hz."""

    def __init__(self, cmd_port=None, status_port=None, verbose=False):
        if cmd_port is None or status_port is None:
            cmd_port, status_port = find_gripper_ports()
        self.cmd = serial.Serial(cmd_port, 1_000_000, timeout=0.1)
        self.stat = serial.Serial(status_port, 1_000_000, timeout=0.1)
        self.verbose = verbose
        self.state, self.rate, self.log = None, 0.0, []
        self._init_done = threading.Event()
        for fn in (self._read_status, self._read_cmd):
            threading.Thread(target=fn, daemon=True).start()

    def _read_status(self):
        buf, n, t0 = b"", 0, time.time()
        while True:
            buf += self.stat.read(4096)
            for m in STATUS.finditer(buf):
                v = [float(x) for x in m.groups()]
                self.state = {"left": tuple(v[:3]), "right": tuple(v[3:]), "t": time.time()}
                n += 1
            buf = buf[buf.rfind(b">") + 1:] if b">" in buf else buf[-200:]
            if time.time() - t0 > 1.0:
                self.rate, n, t0 = n / (time.time() - t0), 0, time.time()

    def _read_cmd(self):
        while True:
            line = self.cmd.readline().decode(errors="replace").strip()
            if not line:
                continue
            self.log.append(line)
            if self.verbose:
                print(f"  [openrb] {line}", flush=True)
            if line.startswith("[init] done"):
                self._init_done.set()

    def send(self, text):
        self.cmd.write((text + "\n").encode())

    def initialize(self, timeout=40.0):
        """Find open/close limits (fingers sweep fully closed, one at a time). Blocks until done."""
        self._init_done.clear()
        self.send("<initialization>")
        if not self._init_done.wait(timeout):
            raise TimeoutError("gripper initialization did not finish")

    def move(self, left, right=None):
        """Normalized target per finger, 0 = open, 1 = closed (position mode, P control)."""
        right = left if right is None else right
        self.send(f'<"pos",{left:.4f},{right:.4f}>')

    def open(self):
        self.send("<open>")

    def pwm(self, left, right=None):
        """Open-loop normalized PWM (-1..1); negative closes. No load-cell interlock."""
        right = left if right is None else right
        self.send(f'<"pwm",{left:.4f},{right:.4f}>')

    def wait_for(self, left, right=None, tol=0.03, timeout=3.0):
        right = left if right is None else right
        t0 = time.time()
        while time.time() - t0 < timeout:
            s = self.state
            if s and abs(s["left"][0] - left) < tol and abs(s["right"][0] - right) < tol:
                return True
            time.sleep(0.02)
        return False

    def close(self):
        self.cmd.close()
        self.stat.close()


def _fmt(s):
    return "  ".join(f"{k}: pos {s[k][0]:.3f} tgt {s[k][1]:.3f} pwm {s[k][2]:+.3f}" for k in ("left", "right"))


def main():
    if len(sys.argv) < 2 or sys.argv[1] not in ("init", "test", "pos"):
        raise SystemExit("Choose init, test or pos. All three move the jaws.")
    action = sys.argv[1]
    if action == "pos" and (len(sys.argv) not in (3,4) or
                            not all(0 <= float(v) <= 1 for v in sys.argv[2:])):
        raise SystemExit("pos requires one or two positions in [0, 1]")
    g = Gripper(verbose=True)
    time.sleep(1.0)
    print(f"status {g.rate:.0f} Hz", _fmt(g.state) if g.state else "(no status)")
    if action == "pos":
        g.move(float(sys.argv[2]), float(sys.argv[3]) if len(sys.argv) > 3 else None)
        time.sleep(1.5)
        print(_fmt(g.state))
        return
    g.initialize()
    print("initialized:", _fmt(g.state))
    if action == "init":
        return

    from sensors import open_all
    readers = open_all(("loadcell_left", "loadcell_right"))
    while not all(r.ready for r in readers.values()):
        time.sleep(0.1)
    for left, right in ((0.5, 0.0), (0.0, 0.5), (0.5, 0.5), (0.0, 0.0)):
        g.move(left, right)
        ok = g.wait_for(left, right)
        time.sleep(0.3)
        lc = "  ".join(f"{n}: {r.value:+.0f}" for n, r in readers.items())
        print(f"target ({left:.1f},{right:.1f}) {'ok ' if ok else 'MISS'} {_fmt(g.state)}  |  {lc}")
    g.close()


if __name__ == "__main__":
    main()
