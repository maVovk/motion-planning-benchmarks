#!/usr/bin/env python3
"""Render the C++ bootstrap table as two report-ready runtime figures."""

import argparse
import csv
from collections import defaultdict
from pathlib import Path

import matplotlib

matplotlib.use("Agg")

from matplotlib import pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.ticker import FixedLocator, FuncFormatter


METHODS = {
    "CAPT": ("CAPT · пересборка", "#414b5a", "s"),
    "MVT": ("MVT · пересборка", "#008773", "D"),
    "A": ("A · k-d-дерево", "#1d5bc3", "o"),
    "B-lazy-16": ("B · lazy-16", "#7c43bd", "^"),
    "B-eager": ("B · eager", "#b66b00", "v"),
}
SCENES = {"ur5": "UR5 / стол", "panda": "Panda / высокий стеллаж", "fetch": "Fetch / клетка"}
MODES = {"resample": "пересэмплирование", "sweep": "сдвиг слоёв"}


def points(path, queries, closeup):
    series = defaultdict(list)
    with path.open(newline="") as stream:
        for row in csv.DictReader(stream):
            if int(row["Q"]) != queries or row["method"] not in METHODS:
                continue
            if row["condition"] == "fine" and (not closeup or int(row["t"]) in (0, 6)):
                continue
            if closeup and row["method"] not in {"MVT", "A", "B-lazy-16"}:
                continue
            delta = float(row["delta_percent"])
            if delta == 0 and row["t"] != "0":
                continue
            if closeup and delta > 20:
                continue
            point = [delta] + [float(row[field]) / 1e6 for field in ("median_frame_ns", "ci_low_ns", "ci_high_ns")]
            series[row["mode"], row["robot"], row["method"]].append(point)
    return series


def plot(path, destination, queries, closeup=False):
    colors = {"background": "#ffffff", "foreground": "#161f30", "muted": "#536178", "grid": "#e6eaf0"}
    plt.rcParams.update({
        "font.family": "DejaVu Sans", "font.size": 10,
        "text.color": colors["foreground"], "axes.labelcolor": colors["foreground"],
        "xtick.color": colors["muted"], "ytick.color": colors["muted"],
        "axes.spines.top": False, "axes.spines.right": False,
        "axes.edgecolor": "#c7cfda", "figure.facecolor": colors["background"],
        "savefig.facecolor": colors["background"],
    })
    series = points(path, queries, closeup)
    if not series:
        raise ValueError(f"No runtime observations for {queries:,} queries")
    fig, axes = plt.subplots(2, 3, figsize=(14, 8), sharey=not closeup)
    methods = [method for method in METHODS if any(key[-1] == method for key in series)]
    fig.subplots_adjust(left=.085, right=.97, top=.80, bottom=.12, wspace=.28, hspace=.36)
    title = "Время кадра при небольших изменениях" if closeup else "Время кадра в зависимости от доли изменений"
    fig.text(.085, .94, title, size=22, weight="bold")
    scale = "линейная шкала, до 20%" if closeup else "логарифмическая шкала, все штатные кадры"
    query_count = f"{queries:,}".replace(",", " ")
    fig.text(.085, .893, f"Запросов на кадр: {query_count} · медиана и точечные 95%-е доверительные интервалы · {scale}",
             size=10, color=colors["muted"])
    fig.legend(
        handles=[Line2D([0], [0], color=METHODS[m][1], marker=METHODS[m][2], lw=1.6, label=METHODS[m][0]) for m in methods],
        loc="upper left", bbox_to_anchor=(.08, .873), ncols=len(methods), frameon=False, handlelength=2.2,
    )

    for column, (robot, scene) in enumerate(SCENES.items()):
        for row, (mode, mode_label) in enumerate(MODES.items()):
            ax = axes[row, column]
            ax.set_title(f"{scene} · {mode_label}", loc="left", fontsize=11, weight="bold", pad=10)
            ax.grid(True, color=colors["grid"], lw=.75)
            ax.set_axisbelow(True)
            ax.set_xlim((-.15, 20.15) if closeup else (-.5, 100.5))
            ax.xaxis.set_major_locator(FixedLocator([0, 5, 10, 15, 20] if closeup else [0, 25, 50, 75, 100]))
            ax.xaxis.set_major_formatter(FuncFormatter(lambda x, _pos: f"{x:g}%"))
            if not closeup:
                ax.set_yscale("log")
                ax.yaxis.set_major_formatter(FuncFormatter(lambda y, _pos: f"{y:g}".replace(".", ",")))
            for method in methods:
                values = series.get((mode, robot, method))
                if not values:
                    continue
                x, y, low, high = zip(*sorted(values))
                _, color, marker = METHODS[method]
                ax.fill_between(x, low, high, color=color, alpha=.18, linewidth=0)
                ax.plot(x, y, color=color, marker=marker, markersize=3.4, linewidth=1.3)
            if closeup:
                ax.set_ylim(bottom=0)
                ax.yaxis.set_major_formatter(FuncFormatter(lambda y, _pos: f"{y:g}".replace(".", ",")))

    fig.supxlabel("Доля изменённых точек после CenterVox (%)", y=.058, fontsize=11, weight="normal")
    fig.supylabel("Время кадра (мс)", x=.023, fontsize=11, weight="normal")
    fig.savefig(destination, dpi=175)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runtime_csv", type=Path)
    parser.add_argument("output_directory", type=Path)
    parser.add_argument("--queries", type=int, default=4096)
    args = parser.parse_args()
    args.output_directory.mkdir(parents=True, exist_ok=True)
    plot(args.runtime_csv, args.output_directory / "frame-runtime.png", args.queries)
    plot(args.runtime_csv, args.output_directory / "frame-runtime-linear.png", args.queries, closeup=True)


if __name__ == "__main__":
    main()
