"""Scores the heading the firmware would steer by against a heading worked out offline.

    python tools/c_replay/heading_score.py board2_1lb_match.csv --at 66.9 83.5 [--against HEAD~1]

replay.py can only say how well the tracker's own matches agree with it. This works out where the bot
was really pointing from the whole stretch at once, forwards and backwards (accelerometer rpm summed up,
then the smoothest path that fits the RSSI pattern), and compares the C code's heading with that.

Pick stretches without a big hit: across one, nothing in the log says how far the bot was turned.
To check the reference itself, start it from different moments (--seed): it should agree with itself.
The reference is relative too, so a constant offset is taken out, and slow drift of both is not seen.

Needs numpy, and gcc like replay.py.
"""
import argparse
import csv

import numpy as np

import replay

BINS, HARM = 72, 4
WINDOW_S, STEP_S = 0.2, 0.05
DRIFT_DEG, WEIGHT, TEMPLATE_TAU_S = 12.0, 12.0, 1.5


def reference(log, start, end, seed):
    """(time, model phase) and (time, shift) in turns: bot angle = phase - shift"""
    rows = list(csv.DictReader(open(log)))

    def get(kind, *cols):
        return np.array([[int(r["t_us"]) / 1e6] + [float(r[c] or 0) for c in cols] for r in rows if r["kind"] == kind])

    rssi, fast, slow, est = get("R", "rssi"), get("T", "tc_accel_rpm"), get("C", "accel_rpm_corrected"), get("P", "rssi_rpm", "confidence")
    grid = np.arange(start - 0.3, end + 0.3, 0.001)
    i = np.clip(np.searchsorted(fast[:, 0], grid), 1, len(fast) - 1)
    near = np.minimum(abs(fast[i, 0] - grid), abs(fast[i - 1, 0] - grid)) < 0.03
    rpm = np.where(near, np.interp(grid, fast[:, 0], fast[:, 1]), np.interp(grid, slow[:, 0], slow[:, 1]))
    m = (est[:, 0] > start) & (est[:, 0] < end) & (est[:, 2] > 0.25)
    ratio = est[m, 1] / np.interp(est[m, 0] - 0.256, grid, rpm)
    ratio = ratio[abs(ratio - 1) < 0.1]
    phase = np.cumsum(rpm * (np.median(ratio) if len(ratio) else 1) / 60 * 0.001)

    # harmonic phasors of each window
    h = np.arange(1, HARM + 1)
    rp = np.interp(rssi[:, 0], grid, phase)
    mid = np.arange(start + WINDOW_S / 2, end - WINDOW_S / 2, STEP_S)
    z, ok = np.zeros((len(mid), HARM), complex), np.zeros(len(mid), bool)
    for i, t in enumerate(mid):
        k = (rssi[:, 0] >= t - WINDOW_S / 2) & (rssi[:, 0] < t + WINDOW_S / 2)
        if k.sum() >= WINDOW_S * 600:
            v = rssi[k, 1] - rssi[k, 1].mean()
            z[i], ok[i] = (v[:, None] * np.exp(-2j * np.pi * np.outer(rp[k], h))).mean(0), True
    size = np.linalg.norm(z, axis=1) + 1e-9
    turn = np.exp(2j * np.pi * np.outer(h, np.arange(BINS) / BINS))

    def fit(template, i):
        return (np.conj(template)[:, None] * z[i][:, None] * turn).real.sum(0) / (np.linalg.norm(template) * size[i] + 1e-9)

    # first guess: follow the pattern outwards from the seed
    first = int(np.argmin(abs(mid - seed)))
    shift = np.zeros(len(mid))
    for way in (1, -1):
        template, cur, i = z[first].copy(), 0.0, first
        while 0 <= i < len(mid):
            if ok[i]:
                off = ((np.arange(BINS) / BINS - cur + 0.5) % 1 - 0.5) * 360
                cur = np.argmax(fit(template, i) - 0.15 * (off / 40) ** 2) / BINS
                template = 0.97 * template + 0.03 * z[i] * np.exp(2j * np.pi * h * cur)
            shift[i] = cur
            i += way
    # then in turns: the pattern around each moment from the path, and the likeliest path from the pattern
    step = (np.arange(BINS)[:, None] - np.arange(BINS)[None] + BINS // 2) % BINS - BINS // 2
    cost = -0.5 * (step * 360 / BINS / DRIFT_DEG) ** 2
    kernel = np.exp(-abs(np.arange(-80, 81)) * STEP_S / TEMPLATE_TAU_S)
    for _ in range(6):
        turned = z * np.exp(2j * np.pi * np.outer(shift, h))
        # (full convolution cut to size: "same" returns the kernel's length on short stretches)
        templates = np.stack([np.convolve(turned[:, q], kernel)[80:80 + len(mid)] for q in range(HARM)], 1)
        s = np.stack([fit(templates[i] - turned[i], i) if ok[i] else np.zeros(BINS) for i in range(len(mid))]) * WEIGHT
        v, back = s[0].copy(), np.zeros((len(mid), BINS), int)
        for i in range(1, len(mid)):
            m = v[None] + cost
            back[i] = m.argmax(1)
            v = m.max(1) + s[i]
        path = np.zeros(len(mid), int)
        path[-1] = v.argmax()
        for i in range(len(mid) - 1, 0, -1):
            path[i - 1] = back[i, path[i]]
        shift = path / BINS
    return (grid, phase), (mid, np.unwrap(shift * 2 * np.pi) / 2 / np.pi)


def compare(ups, start, end, ref):
    """steered %, within 45 deg %, over 90 deg off %, jumps"""
    (grid, phase), (mid, shift) = ref
    start, end = start + 0.1, end - 0.1
    n = (end - start) / STEP_S
    u = np.array([x for x in ups if start < x[0] / 1e6 < end and x[7] >= 0])
    if len(u) < 2:
        return 100 * len(u) / n, 0, 0, 0
    t = u[:, 0] / 1e6
    z = np.exp(2j * np.pi * (u[:, 7] - np.interp(t, grid, phase) + np.interp(t, mid, shift)))
    offsets = np.exp(2j * np.pi * np.arange(BINS) / BINS)
    best = max(offsets, key=lambda o: (abs(np.angle(z * np.conj(o))) < np.pi / 4).sum())
    err = np.degrees(np.angle(z * np.conj(best)))
    change = abs((np.diff(err) + 180) % 360 - 180)
    return (100 * len(u) / n, 100 * (abs(err) < 45).sum() / n, 100 * (abs(err) >= 90).sum() / n,
            ((change > 75) & (np.diff(t) < 0.12)).sum())


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log")
    ap.add_argument("--at", nargs=2, type=float, action="append", required=True, metavar=("START", "END"),
                    help="stretch to score, in s, without a big hit in it (repeatable)")
    ap.add_argument("--seed", type=float, help="where the reference starts (s, default: the middle)")
    ap.add_argument("--against", metavar="REF", help="also score this commit's code")
    ap.add_argument("--runs", type=int, default=10)
    ap.add_argument("--clockwise", action="store_true")
    a = ap.parse_args()
    _, _, text = replay.load(a.log)
    direction = "c" if a.clockwise else "a"
    versions = []
    if a.against:
        tree, sha = replay.checkout(a.against)
        versions.append((f"C code at {sha}", replay.replay(tree, sha, text, direction, a.runs)))
    versions.append(("C code, working tree", replay.replay(replay.ROOT, "working_tree", text, direction, a.runs)))
    for start, end in a.at:
        ref = reference(a.log, start, end, a.seed if a.seed and start < a.seed < end else (start + end) / 2)
        print(f"{start:.1f}-{end:.1f} s")
        for name, runs in versions:
            r = np.mean([compare(ups, start, end, ref) for ups in runs], 0)
            print(f"  {name:22s} steered {r[0]:3.0f}%  within 45 deg {r[1]:3.0f}%  over 90 deg off {r[2]:3.0f}%  jumps {r[3]:.1f}")


if __name__ == "__main__":
    main()
