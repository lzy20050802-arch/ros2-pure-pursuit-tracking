"""Independent geometry check, summary figures and browser replay data."""

import argparse
import csv
import json
import math
from pathlib import Path
from statistics import fmean

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from benchmark import (
    LENGTHS,
    METHODS,
    SHAPES,
    SPEEDS,
    cases,
    read_trace,
    score,
    select_baseline,
)

INK, GRID = "#152a43", "#dee6ee"
NAMES = ["Fixed", "Speed", "Speed + curvature"]
COLORS = ["#355dbb", "#0a897a", "#d26532"]


def reference(shape, offset, calibration=False):
    t = np.linspace(0, 1, 801)
    length, radius, amplitude = (7.2, 1.7, 0.68) if calibration else (8, 2, 0.8)
    x, y = length * t, 0 * t
    if shape == "arc":
        x, y = radius * np.sin(np.pi * t), radius * (1 - np.cos(np.pi * t))
    elif shape == "sine":
        curve = (x + 1j * amplitude * np.sin(2 * np.pi * t)) * np.exp(
            -1j * np.arctan(2 * np.pi * amplitude / length)
        )
        x, y = curve.real, curve.imag
    return np.stack([x, y - offset], axis=1)


def verify_geometry(rows, ref):
    # Recompute closest segment distances independently from x,y in the CSV.
    x, y = ref[:-1].T
    dx, dy = np.diff(ref, axis=0).T
    pts = np.array([[r[k] for k in ("x", "y", "cte", "goal_error")] for r in rows])
    for chunk in np.array_split(pts, 1 + len(pts) // 128):
        a = chunk[:, 0, None] - x
        b = chunk[:, 1, None] - y
        u = ((a * dx + b * dy) / (dx * dx + dy * dy)).clip(0, 1)
        distance = np.sqrt(((a - u * dx) ** 2 + (b - u * dy) ** 2).min(axis=1))
        np.testing.assert_allclose(chunk[:, 2], distance, atol=1e-8)
    np.testing.assert_allclose(
        pts[:, 3], np.linalg.norm(pts[:, :2] - ref[-1], axis=1), atol=1e-8
    )


def load(folder, split, baseline, demo):
    with (folder / (split + ".csv")).open() as f:
        table = list(csv.DictReader(f))
    design = list(cases(split, baseline))
    if len(table) != len(design):
        raise ValueError("Missing rows")
    result = []
    for i, (entry, case) in enumerate(zip(table, design), 1):
        shape, speed, profile, offset, method, length = case
        label = f"{split}/{i:03d}.csv"
        expected = (shape, speed, profile, offset, method)
        actual = (
            entry["shape"],
            float(entry["speed"]),
            entry["profile"],
            float(entry["offset"]),
            entry["method"],
        )
        if (
            entry["trace"] != label
            or actual != expected
            or (method == "fixed" and float(entry["fixed_L"]) != length)
        ):
            raise ValueError(f"Unexpected case {entry}")
        rows = read_trace(folder / label)
        ref = reference(shape, offset, split == "calibration")
        verify_geometry(rows, ref)
        metrics = score(rows)
        for k, v in metrics.items():
            if v is None or not math.isclose(float(entry[k]), v, abs_tol=1e-10):
                raise ValueError(f"Metric mismatch in {label}: {k}")
        result.append(dict(entry, **metrics))
        if split == "test":
            # 10 Hz for browser; keep the last frame. Scores use full 30 Hz.
            keys = [
                "t",
                "x",
                "y",
                "yaw",
                "ox",
                "oy",
                "v",
                "w",
                "lookahead",
                "gx",
                "gy",
                "cte",
                "drift",
            ]
            frames = [[round(r[k], 5) for k in keys] for r in rows[::3]]
            if (len(rows) - 1) % 3:
                frames.append([round(rows[-1][k], 5) for k in keys])
            demo.append(
                [
                    shape,
                    "var" if profile == "variable" else speed,
                    offset,
                    method,
                    [
                        round(metrics[k], 6)
                        for k in (
                            "rmse",
                            "peak",
                            "time",
                            "final",
                            "angular_tv",
                            "success",
                        )
                    ],
                    frames,
                ]
            )
    print(split, len(result), "runs verified")
    return result


def mean(rows, key):
    return fmean(r[key] for r in rows)


def plots(folder, dest, train, test):
    plt.rcParams.update(
        {
            "axes.spines.top": False,
            "axes.spines.right": False,
            "axes.edgecolor": GRID,
            "axes.labelcolor": INK,
            "text.color": INK,
            "xtick.color": INK,
            "ytick.color": INK,
            "font.size": 10,
            "axes.titleweight": "bold",
            "axes.titlepad": 14,
        }
    )
    fig, axes = plt.subplots(2, 3, figsize=(13, 6.8))
    fig.subplots_adjust(
        left=0.07, right=0.976, top=0.8, bottom=0.1, hspace=0.46, wspace=0.26
    )
    fig.text(
        0.07,
        0.93,
        "Path tracking   /   Gazebo ground truth",
        fontsize=19,
        weight="bold",
    )
    fig.text(
        0.07,
        0.88,
        "0.5 m/s cruise   •   0.10 m initial offset   •   30 Hz   •   first 4 s shown below",
    )
    for col, shape in enumerate(SHAPES):
        ax, err = axes[:, col]
        ax.set_title(
            ["01    Straight", "02    Semicircle", "03    S-curve"][col], loc="left"
        )
        ref = reference(shape, 0.1)
        ax.plot(*ref.T, color="#a5b3c7", lw=5, label="Reference")
        for j, method in enumerate(METHODS):
            (case,) = [
                r
                for r in test
                if r["shape"] == shape
                and r["method"] == method
                and r["speed"] == "0.5"
                and r["offset"] == "0.1"
            ]
            rows = read_trace(folder / case["trace"])
            t, x, y, e = np.array(
                [[r[k] for k in ("t", "x", "y", "cte")] for r in rows]
            ).T
            ax.plot(
                x, y, color=COLORS[j], label=NAMES[j], lw=1.6, ls=["-", "--", ":"][j]
            )
            err.plot(t, 1000 * e, color=COLORS[j], lw=1.8)
        ax.scatter(*ref[-1], color=INK, s=26, zorder=8)
        if col:
            ax.set_aspect("equal", adjustable="datalim")
        ax.set_xlabel("x (m)")
        err.set(xlim=(0, 4), ylim=(-2, 105), xlabel="Time (s)")
        if not col:
            ax.set_ylabel("y (m)")
            err.set_ylabel("Cross-track error (mm)")
        for a in (ax, err):
            a.grid(color=GRID, lw=0.65)
            a.set_axisbelow(True)
    fig.legend(
        *axes[0, 0].get_legend_handles_labels(),
        loc="upper right",
        bbox_to_anchor=(0.99, 0.97),
        ncol=2,
        frameon=False,
    )
    fig.savefig(dest / "tracking.png", dpi=160)
    plt.close(fig)

    fig = plt.figure(figsize=(12, 6.1))
    fig.text(
        0.06, 0.90, "Lookahead selection and test results", fontsize=19, weight="bold"
    )
    fig.text(
        0.06,
        0.845,
        "45 calibration runs     /     36 paired test conditions × 3 controllers",
    )
    ax = fig.add_axes([0.085, 0.16, 0.34, 0.57])
    grid = np.array(
        [
            [
                1000
                * mean(
                    [
                        r
                        for r in train
                        if r["shape"] == s
                        and float(r["speed"]) == v
                        and float(r["fixed_L"]) == L
                    ],
                    "rmse",
                )
                for L in LENGTHS
            ]
            for s in SHAPES
            for v in SPEEDS
        ]
    )
    ax.imshow(grid, aspect="auto", cmap="Blues", vmin=9, vmax=43)
    ax.set_xticks(range(5), LENGTHS)
    ax.set_yticks(range(9), [f"{s}  {v}" for s in ("Line", "Arc", "S") for v in SPEEDS])
    ax.set_xlabel("Fixed lookahead (m)")
    ax.set_title("Calibration   /   RMSE (mm)", loc="left")
    for (y, x), val in np.ndenumerate(grid):
        ax.text(
            x,
            y,
            f"{val:.1f}",
            color="white" if val > 27 else INK,
            ha="center",
            va="center",
        )
    for j, (k, title, mul) in enumerate(
        [
            ("rmse", "RMSE (mm)", 1000),
            ("angular_tv", "Angular TV (rad/s)", 1),
            ("time", "Time (s)", 1),
            ("final", "Final error (mm)", 1000),
        ]
    ):
        ax = fig.add_axes([0.5 + 0.24 * (j % 2), 0.52 - 0.36 * (j // 2), 0.18, 0.21])
        vals = [mul * mean([r for r in test if r["method"] == m], k) for m in METHODS]
        bars = ax.bar(["Fixed", "Speed", "Both"], vals, color=COLORS, width=0.65)
        ax.bar_label(bars, fmt="%.2f", padding=3)
        ax.set_ylim(0, 1.25 * max(vals))
        ax.set_yticks([])
        ax.spines["left"].set_visible(False)
        ax.set_title(title, loc="left", fontsize=11)
    fig.text(
        0.5,
        0.048,
        "Test means include all trials. Both = speed + curvature.",
        fontsize=9,
    )
    fig.savefig(dest / "comparison.png", dpi=160)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path)
    parser.add_argument("--dest", type=Path, default=Path("report"))
    args = parser.parse_args()
    args.dest.mkdir(exist_ok=True, parents=True)
    demo = []
    train = load(args.runs, "calibration", None, demo)
    length = select_baseline(train)
    test = load(args.runs, "test", length, demo)
    print("Fixed L", length)
    for m in METHODS:
        g = [r for r in test if r["method"] == m]
        print(
            m,
            sum(r["success"] for r in g),
            "/",
            len(g),
            {
                k: round(mean(g, k), 7)
                for k in ("rmse", "peak", "after_1m", "time", "final", "angular_tv")
            },
        )
    plots(args.runs, args.dest, train, test)
    data = {"length": length, "cases": demo}
    (args.dest / "traces.js").write_text(
        "const RUNS=" + json.dumps(data, separators=(",", ":")) + ";\n",
        encoding="utf-8",
    )


if __name__ == "__main__":
    main()
