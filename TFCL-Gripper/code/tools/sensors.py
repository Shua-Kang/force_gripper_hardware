"""Background readers for the gripper's FlexiTac pads and HX711 load cells.

FlexiTac: the firmware scans 16 x 32, but each pad only wires 12 rows. Unwired rows
read exactly 0, so the active 12-row window (first 12 or last 12) is detected from
the baseline frames and every frame is cropped to 12 x 32.

Every board reports its side (FlexiTac frame 0xAA 0x55 'L'/'R' + 512 bytes, HX711 line
"<side>,<millis>,<raw>"). `find_ports` locates boards by that side, so a board moved to
another USB port is still found, and readers refuse data from the wrong side.
"""
import collections
import glob
import os
import re
import threading
import time

import numpy as np
import serial
import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SCAN_ROWS, COLS = 16, 32
ACTIVE_ROWS = 12
FRAME = SCAN_ROWS * COLS
MAGIC = b"\xaa\x55"
SIDE_BYTE = {"left": b"L", "right": b"R"}
HX711_LINE = re.compile(rb"^(left|right),\d+,-?\d+\r?$", re.M)
CH340 = "1a86:7523"


def load_devices():
    with open(os.path.join(ROOT, "config", "devices.yaml")) as f:
        return yaml.safe_load(f)


def detect_active_rows(baseline):
    """Return the slice of the 12-row window (top or bottom) that carries signal."""
    row_mean = baseline.mean(axis=1)
    top, bottom = row_mean[:ACTIVE_ROWS].sum(), row_mean[-ACTIVE_ROWS:].sum()
    return slice(0, ACTIVE_ROWS) if top >= bottom else slice(SCAN_ROWS - ACTIVE_ROWS, SCAN_ROWS)


def flexitac_side(buf):
    """Side of a FlexiTac stream ('left'/'right'), or None if no valid frames."""
    for side, b in SIDE_BYTE.items():
        hdr = MAGIC + b
        i = buf.find(hdr)
        if i >= 0 and buf[i + 3 + FRAME:i + 6 + FRAME] == hdr:
            return side
    return None


def _vidpid(tty):
    path = os.path.realpath(f"/sys/class/tty/{os.path.basename(tty)}/device")
    while path != "/" and not os.path.exists(os.path.join(path, "idVendor")):
        path = os.path.dirname(path)
    try:
        return "{}:{}".format(*(open(os.path.join(path, f)).read().strip() for f in ("idVendor", "idProduct")))
    except OSError:
        return ""


def _identify(port, out):
    """Open at both bauds and record ('flexitac'|'loadcell', side) for this port."""
    for kind, baud, read_s in (("flexitac", 2_000_000, 0.3), ("loadcell", 115200, 1.5)):
        try:
            with serial.Serial(port, baud, timeout=0.1) as s:
                time.sleep(2.0)  # Arduino resets on open
                s.reset_input_buffer()
                buf, t0 = b"", time.time()
                while time.time() - t0 < read_s:
                    buf += s.read(8192)
        except serial.SerialException:
            return
        side = flexitac_side(buf) if kind == "flexitac" else (
            HX711_LINE.search(buf).group(1).decode() if HX711_LINE.search(buf) else None)
        if side:
            out[port] = f"{kind}_{side}"
            return


def find_ports():
    """Map device name (e.g. 'flexitac_left') -> /dev/ttyUSB* by the side each board reports."""
    ports = [p for p in sorted(glob.glob("/dev/ttyUSB*")) if _vidpid(p) == CH340]
    found, results = {}, {}
    threads = [threading.Thread(target=_identify, args=(p, results)) for p in ports]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    for port, name in results.items():
        if name in found:
            raise RuntimeError(f"two boards report {name}: {found[name]} and {port}")
        found[name] = port
    return found


class FlexiTac(threading.Thread):
    """Streams frames; `frame` is the latest (frame - baseline), cropped to 12 x 32."""

    def __init__(self, port, side, baud=2_000_000, init_frames=30):
        super().__init__(daemon=True)
        self.ser = serial.Serial(port, baud, timeout=0.02)
        self.side, self.hdr = side, MAGIC + SIDE_BYTE[side]
        self.init_frames = init_frames
        self.frame = np.zeros((ACTIVE_ROWS, COLS), np.float32)
        self.rows = None  # active row slice, set after init
        self.base, self.warm, self.fps = None, [], 0.0

    def reinit(self):
        self.base, self.warm = None, []

    @property
    def ready(self):
        return self.base is not None

    def run(self):
        time.sleep(2.0)  # Nano resets on open
        self.ser.reset_input_buffer()
        buf, n, t0 = bytearray(), 0, time.time()
        while True:
            buf += self.ser.read(8192)
            while True:
                i = buf.find(self.hdr)
                # require the next header right after this frame -> rejects the pattern inside data
                if i < 0 or len(buf) < i + 6 + FRAME:
                    break
                if buf[i + 3 + FRAME:i + 6 + FRAME] != self.hdr:
                    del buf[:i + 1]
                    continue
                f = np.frombuffer(bytes(buf[i + 3:i + 3 + FRAME]), np.uint8)
                del buf[:i + 3 + FRAME]
                self._on_frame(f.reshape(SCAN_ROWS, COLS).astype(np.float32))
                n += 1
            if len(buf) > 50000:
                del buf[:-2000]
            if time.time() - t0 > 1.0:
                self.fps, n, t0 = n / (time.time() - t0), 0, time.time()

    def _on_frame(self, f):
        if self.base is None:
            self.warm.append(f)
            if len(self.warm) >= self.init_frames:
                full = np.median(self.warm, axis=0)
                self.rows = detect_active_rows(full)
                self.base = full[self.rows]
            return
        self.frame = f[self.rows] - self.base


class LoadCell(threading.Thread):
    """Streams HX711 samples; `trace` holds (time, counts - tare) for the last seconds."""

    def __init__(self, port, side, baud=115200, init_samples=20, keep_seconds=10.0):
        super().__init__(daemon=True)
        self.ser = serial.Serial(port, baud, timeout=0.2)
        self.side = side
        self.init_samples, self.keep_seconds = init_samples, keep_seconds
        self.trace = collections.deque()
        self.tare, self.warm = None, []

    def reinit(self):
        self.tare, self.warm = None, []
        self.trace.clear()

    @property
    def ready(self):
        return self.tare is not None

    @property
    def value(self):
        return self.trace[-1][1] if self.trace else 0.0

    def run(self):
        time.sleep(2.0)
        self.ser.reset_input_buffer()
        while True:
            parts = self.ser.readline().decode(errors="replace").strip().split(",")
            if len(parts) != 3 or parts[0] != self.side or not parts[2].lstrip("-").isdigit():
                continue
            v, now = int(parts[2]), time.time()
            if self.tare is None:
                self.warm.append(v)
                if len(self.warm) >= self.init_samples:
                    self.tare = float(np.mean(self.warm))
                continue
            self.trace.append((now, v - self.tare))
            while self.trace and now - self.trace[0][0] > self.keep_seconds:
                self.trace.popleft()


def open_all(names=("flexitac_left", "flexitac_right", "loadcell_left", "loadcell_right")):
    """Find the named boards by their reported side and start a reader for each."""
    dev = load_devices()
    ports = find_ports()
    missing = [n for n in names if n not in ports]
    if missing:
        raise RuntimeError(f"not found: {missing} (found {ports}); flash with tools/flash.sh <name>")
    readers = {}
    for n in names:
        cls = FlexiTac if n.startswith("flexitac") else LoadCell
        readers[n] = cls(ports[n], dev[n]["side"], dev[n]["baud"])
        readers[n].start()
    return readers
