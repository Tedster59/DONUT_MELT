"""Timing jitter of the RSSI (link stats) samples in a run log.

The receiver's packets sit on the transmitter's fixed schedule (1 kHz), so the spread of the 'R'
record timestamps around that grid is the timing error the RSSI rpm / heading code sees.
Since the CRSF interrupt timestamps frames on arrival, what's left is the receiver's side (the
ELRS loop sending link stats, UART queueing); before that it also included the Pico main loop.

    python tools/rssi_jitter.py run.csv [more.csv ...]

At 2000 rpm one degree of rotation is ~83 us. Errors beyond half a period (500 us) wrap around and
show up as early instead of late, so the tails are underestimated.
"""
import csv
import sys

import numpy as np

RPM_BANDS = ((0, 300), (300, 1800), (1800, 5000))


def grid_error(t):
    """(period, error of each sample vs. the grid in us, relative to the most common phase)."""
    periods = np.arange(995, 1005, 0.01)
    strength = [abs(np.exp(2j * np.pi * t / p).mean()) for p in periods]
    period = periods[int(np.argmax(strength))]
    phase = np.angle(np.exp(2j * np.pi * t / period))
    hist, edges = np.histogram(phase, bins=100, range=(-np.pi, np.pi))
    peak = (edges[np.argmax(hist)] + edges[np.argmax(hist) + 1]) / 2
    return period, np.angle(np.exp(1j * (phase - peak))) * period / (2 * np.pi)


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    for path in sys.argv[1:]:
        with open(path) as f:
            rows = list(csv.DictReader(f))
        t = np.array([int(r["t_us"]) for r in rows if r["kind"] == "R"], dtype=float)
        if len(t) < 1000:
            print(f"{path}: only {len(t)} RSSI samples")
            continue
        period, err = grid_error(t)
        accel = [(int(r["t_us"]), float(r["accel_rpm"])) for r in rows if r["kind"] == "A" and r["accel_rpm"]]
        print(f"{path}: {len(t)} samples over {(t[-1] - t[0]) / 1e6:.1f} s, grid period {period:.2f} us")
        bands = [("all", np.ones(len(t), bool))]
        if accel:
            rpm = np.interp(t, [a[0] for a in accel], [a[1] for a in accel])
            bands += [(f"{lo}-{hi} rpm", (rpm >= lo) & (rpm < hi)) for lo, hi in RPM_BANDS]
        for name, m in bands:
            if m.sum() < 200:
                continue
            e = err[m]
            p = np.percentile(e, [5, 50, 95])
            print(f"  {name:>13}: n={m.sum():6d}  p5 {p[0]:+5.0f}  median {p[1]:+5.0f}  p95 {p[2]:+5.0f} us"
                  f"  | within 100 us {100 * np.mean(abs(e) < 100):3.0f}%  beyond 300 us {100 * np.mean(abs(e) > 300):4.1f}%")


if __name__ == "__main__":
    main()
