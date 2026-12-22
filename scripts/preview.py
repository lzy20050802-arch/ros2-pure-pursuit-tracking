"""Draw a top-down animated plot from recorded ground truth and encoder feedback."""

import argparse
from pathlib import Path

import matplotlib.pyplot as plt
from benchmark import read_trace
from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.patches import Circle, Rectangle
from matplotlib.transforms import Affine2D
from report import reference

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("runs", type=Path)
parser.add_argument("--output", type=Path, default=Path("preview.gif"))
args = parser.parse_args()
rows = read_trace(args.runs / "test/087.csv")
ref = reference("sine", 0.1)
bg, teal, gold, text = "#102537", "#3ddcbd", "#ffbd57", "#d5e5ef"
fig = plt.figure(figsize=(9, 4.1), facecolor=bg)
ax = fig.add_axes([0.025, 0.07, 0.59, 0.83], facecolor=bg)
ax.set(xlim=(-0.6, 7.4), ylim=(-4.9, 0.6), aspect="equal")
ax.set_axis_off()
for i in range(-5, 8):
    ax.axhline(i, color="#203b4e", lw=0.7)
    ax.axvline(i, color="#203b4e", lw=0.7)
fig.text(
    0.04, 0.915, "DRIVE LAB    /    PURE PURSUIT", color=teal, weight="bold", size=13
)
fig.text(
    0.04,
    0.045,
    "S-curve     /     0.5 m/s cruise     /     0.10 m initial offset",
    color=text,
)
fig.text(0.66, 0.83, "Speed + curvature", color="white", weight="bold", size=15)
ax.plot(*ref.T, ls="--", color="#acc2d0")
ax.scatter(*ref[-1], color=text, s=36)
(trail,) = ax.plot([], [], color=teal, lw=2.6)
(target,) = ax.plot([], [], color=gold, marker="o", markevery=[1], lw=1.6, zorder=6)
ring = Circle((0, 0), 0, ec=gold, fc="none", alpha=0.7)
ax.add_patch(ring)
parts = [
    Rectangle((-0.2, -0.13), 0.4, 0.26, color=teal),
    Rectangle((0.115, -0.1), 0.048, 0.2, color=bg),
]
parts += [
    Rectangle((-0.08, d - 0.02), 0.16, 0.04, color="white") for d in (-0.16, 0.16)
]
for part in parts:
    ax.add_patch(part)
trace = fig.add_axes([0.665, 0.18, 0.29, 0.25], facecolor=bg)
trace.plot([r["t"] for r in rows], [r["cte"] * 1000 for r in rows], color=teal)
cursor = trace.axvline(0, color=gold)
trace.spines[:].set_color("#587281")
trace.tick_params(colors=text, labelsize=9)
trace.set(xlim=(0, 18.4), ylim=(-3, 105), xticks=[0, 6, 12, 18], yticks=[0, 50, 100])
trace.set_xlabel("Simulation time (s)", color=text)
labels = [
    fig.text(0.66, y, "", color=col, size=12)
    for y, col in zip([0.72, 0.63, 0.52], [text, gold, teal])
]


def draw(i):
    row = rows[i]
    trail.set_data([r["x"] for r in rows[: i + 1]], [r["y"] for r in rows[: i + 1]])
    ring.center = (row["ox"], row["oy"])
    ring.radius = row["lookahead"]
    target.set_data([row["ox"], row["gx"]], [row["oy"], row["gy"]])
    tf = Affine2D().rotate(row["yaw"]).translate(row["x"], row["y"])
    for part in parts:
        part.set_transform(tf + ax.transData)
    cursor.set_xdata([row["t"]] * 2)
    labels[0].set_text(f"Time  {row['t']:5.1f} s")
    labels[1].set_text(f"Lookahead  {row['lookahead']:.2f} m")
    labels[2].set_text(f"Cross-track error  {1000 * row['cte']:.1f} mm")


frames = list(range(0, len(rows), 6)) + [len(rows) - 1] * 7
movie = FuncAnimation(fig, draw, frames=frames, interval=80)
movie.save(
    args.output, writer=PillowWriter(fps=12), dpi=100, savefig_kwargs={"facecolor": bg}
)
