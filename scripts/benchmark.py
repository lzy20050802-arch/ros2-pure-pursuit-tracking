"""Run paired Gazebo trials. All lengths in m, angles in rad and times in s."""

import argparse
import csv
import itertools
import math
import os
import subprocess
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from statistics import fmean

SHAPES = ("line", "arc", "sine")
METHODS = ("fixed", "speed", "combined")
SPEEDS = (0.3, 0.5, 0.8)
LENGTHS = (0.2, 0.4, 0.6, 0.8, 1.0)


def read_trace(path):
    with path.open() as f:
        rows = [{k: float(v) for k, v in row.items()} for row in csv.DictReader(f)]
    if not rows or any(not math.isfinite(v) for row in rows for v in row.values()):
        raise ValueError(f"Invalid data in {path}")
    for i, r in enumerate(rows):
        if abs(r["t"] - i / 30) > 1e-6 or not (
            0 <= r["v"] <= 1 and abs(r["w"]) <= 2.000001
        ):
            raise ValueError(f"Invalid timestep or velocity at {path}:{i}")
    return rows


def score(rows):
    end = next((i for i, row in enumerate(rows) if row["arrived"]), None)
    active = rows if end is None else rows[: end + 1]
    tail = [r for r in active if r["s"] >= 1]
    if end is not None and (
        len(rows) - end != 13
        or any(r["v"] or r["w"] or not r["arrived"] for r in rows[end:])
    ):
        raise ValueError("Missing stationary samples or invalid stop latch")

    def rms(data, key="cte"):
        return math.sqrt(fmean(row[key] ** 2 for row in data)) if data else None

    return {
        "rmse": rms(active),
        "peak": max(r["cte"] for r in active),
        "after_1m": rms(tail),
        "time": active[-1]["t"],
        "final": rows[-1]["goal_error"],
        "odom_rmse": rms(active, "odom_cte"),
        "drift": rows[-1]["drift"],
        "angular_tv": sum(abs(b["w"] - a["w"]) for a, b in itertools.pairwise(active)),
        "arrived": int(end is not None),
        "success": int(end is not None and rows[-1]["goal_error"] <= 0.05),
    }


def cases(split, baseline):
    if split == "calibration":
        for shape, speed, length in itertools.product(SHAPES, SPEEDS, LENGTHS):
            yield shape, speed, "constant", 0.08, "fixed", length
    else:
        profiles = [(v, "constant") for v in SPEEDS] + [(0.8, "variable")]
        for shape, (speed, profile), offset, method in itertools.product(
            SHAPES, profiles, (0.0, 0.1, 0.2), METHODS
        ):
            yield shape, speed, profile, offset, method, baseline


def select_baseline(rows):
    def rank(length):
        group = [r for r in rows if float(r["fixed_L"]) == length]
        if len(group) != 9:
            raise ValueError("Incomplete calibration")
        return -sum(int(r["success"]) for r in group), fmean(
            float(r["rmse"]) for r in group
        )

    return min(LENGTHS, key=rank)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out", type=Path, default=Path("runs"))
    p.add_argument("--jobs", type=int, default=2)
    p.add_argument("--split", choices=("all", "calibration", "test"), default="all")
    args = p.parse_args()
    prefix = Path(
        subprocess.check_output(
            ["ros2", "pkg", "prefix", "drive_lab"], text=True
        ).strip()
    )
    exe = prefix / "lib/drive_lab/gz_trial"
    world = prefix / "share/drive_lab/worlds/drive.sdf"
    args.out.mkdir(parents=True, exist_ok=True)
    for split in ("calibration", "test"):
        if args.split not in ("all", split):
            continue
        baseline = None
        if split == "test":
            with (args.out / "calibration.csv").open() as f:
                baseline = select_baseline(list(csv.DictReader(f)))
            print("Selected fixed lookahead", baseline, flush=True)
        directory = args.out / split
        directory.mkdir(exist_ok=True)

        def run(item, split=split):
            i, (shape, speed, profile, offset, method, length) = item
            name = f"{split}/{i:03d}.csv"
            trace = args.out / name
            cmd = [
                str(exe),
                str(world),
                str(trace),
                "--shape",
                shape,
                "--speed",
                str(speed),
                "--profile",
                profile,
                "--offset",
                str(offset),
                "--method",
                method,
                "--lookahead",
                str(length),
            ]
            if split == "calibration":
                cmd.append("--calibration")
            env = dict(os.environ, GZ_PARTITION=f"drive_{os.getpid()}_{i}")
            result = subprocess.run(
                cmd, check=False, env=env, capture_output=True, text=True, timeout=180
            )
            if result.returncode not in (0, 3):
                raise RuntimeError(f"{cmd}: {result.stderr[-1200:]}")
            return dict(
                trace=name,
                shape=shape,
                speed=speed,
                profile=profile,
                offset=offset,
                method=method,
                fixed_L=length if method == "fixed" else "",
                **score(read_trace(trace)),
            )

        with ThreadPoolExecutor(args.jobs) as pool:
            rows = []
            for row in pool.map(run, enumerate(cases(split, baseline), 1)):
                rows.append(row)
                if len(rows) % 9 == 0:
                    print(split, len(rows), flush=True)
        with (args.out / f"{split}.csv").open("w", newline="") as f:
            writer = csv.DictWriter(f, list(rows[0]), lineterminator="\n")
            writer.writeheader()
            writer.writerows(rows)
        if split == "calibration":
            print("Best fixed length", select_baseline(rows), flush=True)


if __name__ == "__main__":
    main()
