"""Replay a dumped log through the firmware's own C code, compiled for this PC.

    python tools/c_replay/replay.py run1.csv                  # the working tree's code
    python tools/c_replay/replay.py run1.csv --against HEAD   # ...next to the code of any commit
    python tools/c_replay/replay.py run1.csv --at 147 151 --at 163.5 169   # chosen stretches (s)
    python tools/c_replay/replay.py run1.csv --out updates.csv   # every tracker update

Compiles src/donut_rssi_rpm.c and src/donut_rssi_heading.c unchanged, so edit those (or
donut_config.h) and run it again: there is no Python copy of the logic to keep in step.
Needs gcc (on PATH, in C:/msys64, or named by the CC environment variable); no Python packages.

steered = the tracker drives the heading (locked or holding). wrong = steered while a good match
(quality >= 0.6) puts the pattern more than 60 deg from the model.
"""
import argparse
import csv
import io
import os
import pathlib
import shutil
import subprocess
import sys
import zipfile

HERE = pathlib.Path(__file__).resolve().parent
ROOT = HERE.parent.parent
OUT = ROOT / "build" / "c_replay"
FILES = ("donut_rssi_rpm.c", "donut_rssi_heading.c")


def find_gcc():
    for c in (os.environ.get("CC"), shutil.which("gcc"), "C:/msys64/ucrt64/bin/gcc.exe", "C:/msys64/mingw64/bin/gcc.exe"):
        if c and (shutil.which(c) or pathlib.Path(c).exists()):
            return shutil.which(c) or c
    sys.exit("No gcc found. Install one (e.g. MSYS2) or set CC to a C compiler.")


def build(tree, name):
    OUT.mkdir(parents=True, exist_ok=True)
    exe = OUT / (name + ".exe")
    gcc = find_gcc()
    env = dict(os.environ, PATH=str(pathlib.Path(gcc).parent) + os.pathsep + os.environ["PATH"])
    cmd = [gcc, "-std=gnu11", "-O2", "-Wall", "-I", HERE / "stub", "-I", tree / "src",
           "-I", tree / "lib/pico_H3LIS331DL/include", "-I", tree / "lib/pico_crsf", HERE / "replay.c", *(tree / "src" / f for f in FILES),
           "-lm", "-o", exe]
    if subprocess.run([str(c) for c in cmd], env=env).returncode:
        sys.exit(f"{name}: the C code did not compile")
    return exe, env


def checkout(ref):
    """src/ and lib/ of a commit, without touching the working tree"""
    sha = subprocess.run(["git", "rev-parse", "--short", ref], cwd=ROOT, capture_output=True, text=True, check=True).stdout.strip()
    tree = OUT / sha
    if tree.exists():
        shutil.rmtree(tree)
    data = subprocess.run(["git", "archive", "--format=zip", ref, "src", "lib"], cwd=ROOT,
                          capture_output=True, check=True).stdout
    zipfile.ZipFile(io.BytesIO(data)).extractall(tree)
    return tree, sha


def replay(tree, name, text, direction):
    exe, env = build(tree, name)
    r = subprocess.run([str(exe), direction], input=text, capture_output=True, text=True, env=env)
    if r.returncode:
        sys.exit(f"{name}: the replay crashed (exit code {r.returncode})")
    return [tuple(float(x) for x in line.split()) for line in r.stdout.splitlines()]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log")
    ap.add_argument("--against", metavar="REF", help="also replay this commit's code")
    ap.add_argument("--at", nargs=2, type=float, action="append", metavar=("START", "END"),
                    help="stretch to report, in s (repeatable; default: every stretch spinning >= 800 rpm)")
    ap.add_argument("--clockwise", action="store_true", help="the run was spun clockwise")
    ap.add_argument("--out", help="write the working tree's tracker updates to this CSV")
    a = ap.parse_args()

    rows = [r for r in csv.DictReader(open(a.log)) if r["kind"] in "RACHJ"]
    for r in rows:
        r["t"] = int(r["t_us"])
    rows.sort(key=lambda r: r["t"])
    lines, accel = [], []
    for r in rows:
        if r["kind"] == "R":
            lines.append(f"R {r['t']} {r['rssi']} 0")
        elif r["kind"] == "A":
            lines.append(f"A {r['t']} {r['accel_rpm']} 0")
            accel.append((r["t"] / 1e6, int(r["accel_rpm"])))
        elif r["kind"] == "C":
            lines.append(f"C {r['t']} {r['accel_rpm_corrected']} {r['correction']}")
    text = "\n".join(lines) + "\n"

    parts = a.at
    if not parts:
        parts = []
        for t, rpm in accel:
            if rpm >= 800:
                if parts and t - parts[-1][1] < 0.5:
                    parts[-1][1] = t
                else:
                    parts.append([t, t])
        parts = [p for p in parts if p[1] - p[0] >= 1.0]

    direction = "c" if a.clockwise else "a"
    runs = []
    h = [r for r in rows if r["kind"] == "H"]
    jl = [r for r in rows if r["kind"] == "J"]
    if h and len(h) == len(jl):
        runs.append(("logged on the bot", [(x["t"], float(x["hd_state"]), float(x["hd_rpm"]), float(y["hd_quality"]),
                                            float(y["hd_err_deg"])) for x, y in zip(h, jl)]))
    if a.against:
        tree, sha = checkout(a.against)
        runs.append((f"C code at {sha}", replay(tree, sha, text, direction)))
    now = replay(ROOT, "working_tree", text, direction)
    runs.append(("C code, working tree", now))

    for start, end in parts:
        n = (end - start) / 0.05  # the tracker updates at 20 Hz (RSSI_HEADING_UPDATE_US)
        print(f"{start:.1f}-{end:.1f} s")
        for name, ups in runs:
            w = [u for u in ups if start <= u[0] / 1e6 < end]
            steer = [u for u in w if u[1] >= 2]
            wrong = sum(1 for u in steer if u[3] >= 0.6 and abs(u[4]) > 60)
            pct = lambda k: min(100, 100 * k / n)
            print(f"  {name:24s} locked {pct(sum(u[1] == 2 for u in w)):3.0f}%   steered {pct(len(steer)):3.0f}%   "
                  f"wrong {pct(wrong):3.0f}%")
    if a.out:
        with open(a.out, "w", newline="") as f:
            wr = csv.writer(f)
            wr.writerow(["t_us", "hd_state", "hd_rpm", "hd_quality", "hd_err_deg", "rssi_valid", "rssi_rpm"])
            wr.writerows(now)


if __name__ == "__main__":
    main()
