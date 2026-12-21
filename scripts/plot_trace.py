"""Plot the four independent tasks in an adas_offline --task all trace."""
import argparse
import csv
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


def read(path):
    trials = {task: [] for task in ("lka", "aeb", "acc", "apa")}
    with path.open(encoding="utf-8-sig", newline="") as f:
        for line in csv.DictReader(f):
            group = trials[line["task"]]
            for key in ("time_s", "x_m", "y_m", "lateral_m", "v_m_s", "gap_m"):
                value = float(line[key])
                if not math.isfinite(value) and (key != "gap_m" or value != math.inf):
                    raise ValueError("invalid measurement in " + key)
                line[key] = value
            if group and line["time_s"] <= group[-1]["time_s"]:
                raise ValueError("expected an increasing clock for each task")
            group.append(line)
    if not all(trials.values()):
        raise ValueError("supply a complete --task all trace")
    return trials


def draw(trials, output):
    dark, label, teal, rust = "#152C42", "#455971", "#007D77", "#C24A23"
    plt.rcParams.update({"font.size": 10.5, "text.color": dark, "axes.labelcolor": label,
                         "xtick.color": label, "ytick.color": label, "axes.edgecolor": "#A3B4C3",
                         "axes.spines.top": False, "axes.spines.right": False})
    fig, axes = plt.subplots(2, 2, figsize=(12, 7.35), facecolor="white")
    fig.subplots_adjust(left=.084, right=.97, bottom=.115, top=.803, hspace=.68, wspace=.26)
    fig.text(.044, .936, "ADAS   /   OFFLINE VEHICLE MODEL", color=teal, weight="bold", fontsize=11)
    fig.text(.044, .869, "Four control tasks in closed loop", fontsize=22, weight="bold")
    fig.text(.965, .884, "Synthetic inputs   •   50 ms steps", ha="right", color=label)
    for ax, (task, rows), title in zip(axes.flat, trials.items(), [
            "Lane keeping", "Emergency braking", "Adaptive cruise", "Parking and exit"]):
        ax.set_axisbelow(True)
        ax.grid(axis="y", color="#E0E9EE")
        ax.set_title(task.upper() + "    " + title, loc="left", pad=12, weight="bold", fontsize=13)
        t = [row["time_s"] for row in rows]
        if task != "apa":
            ax.set_xlim(0, t[-1])
            ax.set_xlabel("Time (s)")
        if task == "lka":
            ax.plot(t, [r["lateral_m"] * 100 for r in rows], color=teal, lw=2)
            ax.axhline(0, ls=":", lw=1, color=label)
            ax.set_ylabel("Lateral estimate (cm)")
        elif task == "aeb":
            ax.plot(t, [r["v_m_s"] for r in rows], color=dark, lw=2)
            ax.fill_between(t, 0, 1, where=[r["mode"] == "aeb" for r in rows], step="post",
                            transform=ax.get_xaxis_transform(), color="#FBE4D9", label="AEB active")
            ax.set_ylabel("Ego speed (m/s)")
            ax.legend(loc="upper center", frameon=False)
        elif task == "acc":
            gap = [r["gap_m"] if math.isfinite(r["gap_m"]) else math.nan for r in rows]
            ax.plot(t, gap, color=teal, lw=2)
            ax.set_ylabel("Lead gap (m)")
            ax.ticklabel_format(style="plain", axis="y", useOffset=False)
            ax.text(.96, .85, "Blank = no lead", ha="right", transform=ax.transAxes, color=label)
        else:
            for gear, color, name in [("D", teal, "Drive"), ("R", rust, "Reverse")]:
                ax.plot([r["x_m"] if r["gear"] == gear else math.nan for r in rows],
                        [r["y_m"] for r in rows], color=color, label=name, lw=2.4)
            ax.set_xlabel("Rear axle x (m)")
            ax.set_ylabel("Rear axle y (m)")
            ax.axis("equal")
            ax.legend(loc="lower right", frameon=False)
    fig.savefig(output, dpi=144)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    if args.output.exists() or args.output.suffix.lower() != ".png":
        parser.error("choose a new .png output file")
    try:
        draw(read(args.trace), args.output)
    except (OSError, KeyError, TypeError, ValueError, csv.Error) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
