"""Plot one initial condition from a native run (matplotlib is optional)."""
import argparse
import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--start", type=float, default=-0.45)
    args = parser.parse_args()
    with args.trace.open(encoding="utf-8") as file:
        rows = [r for r in csv.DictReader(file) if float(r["start_rad"]) == args.start]
    if not rows:
        parser.error(f"No trace for start {args.start}")
    fig, (angle, clock) = plt.subplots(2, 1, figsize=(7.8, 4.8),
                                      height_ratios=(3, 1), layout="constrained")
    goal = float(rows[0]["goal_rad"])
    angle.axhspan(goal - .05, goal + .05, color="#e5efe7", label="Допуск ±0,05 рад")
    angle.axhline(goal, color="#375640", lw=1.1, ls="--", label="Цель")
    series = [("probe", "Проба одной командой", "#536171"),
              ("nominal", "Политика каждые 20 мс", "#00747d"),
              ("incident", "Политика каждые 100 мс", "#ae5108")]
    for mode, label, color in series:
        selected = [r for r in rows if r["mode"] == mode]
        if not selected:
            continue
        angle.plot([float(r["obs_sim_ms"])/1000 for r in selected],
                   [float(r["q_rad"]) for r in selected], lw=2.2, color=color, label=label)
        if mode != "probe":
            stamps = [float(r["command_sim_ms"]) for r in selected if r["command_sim_ms"]]
            clock.eventplot([t for t in stamps if t <= 400], lineoffsets=int(mode == "nominal"),
                            linelengths=.62, linewidths=1.7, colors=[color])
    angle.set(xlabel="Модельное время, с", ylabel="Угол, рад", xlim=(0, 4))
    angle.legend(fontsize=8, loc="upper right", ncol=2)
    clock.set(xlabel="Метки решений в начале эпизода, мс", xlim=(-5, 405),
              ylim=(-.55, 1.55), yticks=[0, 1], yticklabels=["100 мс", "20 мс"])
    for ax in (angle, clock):
        ax.spines[["top", "right"]].set_visible(False)
        ax.tick_params(axis="both", labelsize=9)
    fig.savefig(args.out, dpi=160)


if __name__ == "__main__":
    main()
