"""Read one side-tagged HX711 via an explicit port. No motor commands."""
import argparse
import math
import statistics
import time
import serial


def parse(line, side):
    fields = line.strip().split(b",")
    if len(fields) != 3 or not fields[1].isdigit():
        return None
    if fields[0] != side.encode():
        if fields[0] in (b"left", b"right"):
            raise ValueError("Wrong board on this port. Check the side tag.")
        return None
    try:
        raw = int(fields[2])
    except ValueError:
        return None
    if not -8388608 < raw < 8388607:
        raise ValueError("ADC clipped or out of range")
    return raw


def newtons(delta, counts_per_n):
    if not math.isfinite(counts_per_n) or not counts_per_n:
        raise ValueError("Use a finite, nonzero calibration slope")
    return delta / counts_per_n


def sample(port, side):
    end = time.monotonic() + 3
    while time.monotonic() < end:
        value = parse(port.readline(), side)
        if value is not None:
            return value
    raise TimeoutError("No valid HX711 lines for three seconds")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("side", choices=("left", "right"))
    ap.add_argument("port", help="COM5 or /dev/ttyUSB0")
    ap.add_argument("--counts-per-n", type=float)
    args = ap.parse_args()
    if args.counts_per_n is not None:
        newtons(0, args.counts_per_n)
    with serial.Serial(args.port, 115200, timeout=.25) as port:
        print("Keep the finger unloaded while zeroing.")
        time.sleep(2)
        port.reset_input_buffer()
        zero = statistics.median(sample(port, args.side) for _ in range(20))
        print(f"Tare {zero:g} counts")
        while True:
            delta = sample(port, args.side) - zero
            if args.counts_per_n is None:
                print(f"{delta:+.1f} counts", flush=True)
            else:
                print(f"{newtons(delta, args.counts_per_n):+.4f} N", flush=True)


if __name__ == "__main__":
    main()
