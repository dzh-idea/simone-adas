"""Compare two compact-bay runs using only the recorded rear axle pose and signed speed."""
import argparse
import csv
from itertools import groupby
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Rectangle


def measurements(path, expected_shifts):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        records = list(csv.DictReader(stream))
    if not records or any(r["task"] != "compact" for r in records):
        raise ValueError("record a single --task compact run")
    if sum(a["gear"] != b["gear"] for a, b in zip(records, records[1:])) != expected_shifts:
        raise ValueError("check the configuration and order of the two traces")
    rows = []
    for row in records:
        t, x, y, angle, speed = [float(row[k]) for k in ("time_s", "x_m", "y_m", "yaw_rad", "v_m_s")]
        if not all(map(math.isfinite, (t, x, y, angle, speed))) or (rows and t <= rows[-1][0]):
            raise ValueError("invalid pose, speed or time")
        # The reference point in the controller is the rear axle, 1.35 m behind the centre.
        rows.append((t, x + 1.35 * math.cos(angle), y + 1.35 * math.sin(angle), angle, speed))
    stops = [list(g) for still, g in groupby(rows, lambda q: abs(q[4]) < 0.01) if still]
    dwell = max(stops, key=lambda g: g[-1][0] - g[0][0])
    _, x, y, heading, _ = dwell[len(dwell) // 2]
    if dwell[-1][0] - dwell[0][0] < 10 or abs(y + 2.9) > 1.25 or abs(x) > 2.9:
        raise ValueError("missing 10 s dwell in the compact bay")
    return rows, (x, y, heading), (dwell[0][0], dwell[-1][0])


def body(x, y, angle):
    c, s = math.cos(angle), math.sin(angle)
    return [(x + c * a - s * b, y + s * a + c * b)
            for a, b in ((-2.25, -0.9), (2.25, -0.9), (2.25, 0.9), (-2.25, 0.9))]


def render(paths, output):
    ink, muted, grid = "#132e45", "#41596c", "#d8e1e6"
    fig = plt.figure(figsize=(12, 6.6), facecolor="white")
    fig.text(0.06, 0.925, "Parking in a 5.8 m parallel bay", fontsize=21, weight="bold", color=ink)
    fig.text(0.06, 0.866, "The same 4.5 m vehicle, occupied neighbours and walls in both runs",
             fontsize=12, color=muted)
    speed = fig.add_axes([0.083, 0.114, 0.868, 0.225])
    for i, (path, colour, label) in enumerate(zip(
        paths, ("#bd632d", "#00766b"), ("Direct entry", "With a pull-up")
    )):
        rows, pose, interval = measurements(path, 2 + 2 * i)
        x, y, angle = pose
        offset = math.hypot(x, y + 2.9)
        x0 = 0.057 + 0.472 * i
        fig.text(x0, 0.775, f"{label}   /   {2 + 2 * i} shifts", color=colour, fontsize=13, weight="bold")
        fig.text(x0, 0.725, f"Centre error  {1000 * offset:.1f} mm", color=ink, fontsize=12)
        ax = fig.add_axes([x0, 0.406, 0.42, 0.29])
        ax.set_xlim(-5.6, 5.6)
        ax.set_ylim(-4.4, -0.37)
        ax.set_aspect("equal")
        ax.axis("off")
        ax.add_patch(Rectangle((-5.6, -4.15), 11.2, 3.8, facecolor="#f0f4f7"))
        ax.add_patch(Rectangle((-2.9, -4.15), 5.8, 2.5, fill=False, ec=muted, ls="--", lw=1.25))
        for cx in (-5.8, 5.8):
            ax.add_patch(Polygon(body(cx, -2.9, 0), color="#acbbc7"))
        ax.plot([-5.6, 5.6], [-4.15, -4.15], lw=3, color=ink)
        ax.add_patch(Polygon(body(x, y, angle), facecolor="white", ec=colour, lw=2))
        ax.add_patch(Polygon(body(x, y, angle), facecolor=colour, alpha=0.13))
        ax.plot([z[1] for z in rows if z[0] < interval[0]],
                [z[2] for z in rows if z[0] < interval[0]], color=colour, lw=1.85)
        ax.plot(x, y, "o", color=colour, ms=7)
        ax.plot(0, -2.9, "+", color=ink, ms=12, markeredgewidth=1.7)
        ax.text(-5.32, -0.98, "Entry path", color=colour, fontsize=9)
        ax.text(x + 1.55, y, "→", color=colour, fontsize=17, ha="center", va="center")
        speed.plot([z[0] for z in rows], [z[4] for z in rows], color=colour, lw=2,
                   ls="--" if i == 0 else "-", label=label)
    fig.text(0.06, 0.37, "Each outline shows the stopped vehicle. The cross marks the centre of the bay.",
             color=muted, fontsize=10)
    speed.spines[["top", "right", "left"]].set_visible(False)
    speed.spines["bottom"].set_color(grid)
    speed.tick_params(length=0, pad=6, colors=muted)
    speed.set_ylabel("Signed speed (m/s)", color=ink)
    speed.set_xlabel("Time (s)", color=ink)
    speed.margins(x=0, y=0.13)
    speed.grid(axis="y", color=grid)
    speed.legend(frameon=False, ncol=2, loc="lower right", bbox_to_anchor=(1, 1.02), fontsize=10)
    fig.savefig(output, dpi=145)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("direct", type=Path)
    parser.add_argument("centred", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    if args.output.exists() or args.output.suffix.lower() != ".png":
        parser.error("choose a new .png file")
    render([args.direct, args.centred], args.output)


if __name__ == "__main__":
    main()
