"""Plot measured expansion counts, including repeated expansions."""
import csv
import sys
from statistics import median
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.ticker import StrMethodFormatter

from benchmark import METHODS


def plot(source):
    with source.open(encoding="utf8") as f:
        rows = list(csv.DictReader(f))
    if not rows or any(r["valid"] != "True" for r in rows):
        raise ValueError("Provide a complete, validated benchmark CSV")
    fig, axes = plt.subplots(1, 2, figsize=(13, 5.4))
    fig.subplots_adjust(left=.14, right=.97, bottom=.14, top=.77, wspace=.52)
    fig.text(.025, .91, "How much of the grid did each search expand?",
             fontsize=18, weight="bold", color="#192e45")
    for ax, suite, title in zip(axes, ["mazes", "search"], ["Mazes", "Search maps"]):
        cases = list(dict.fromkeys(r["case"] for r in rows if r["suite"] == suite))
        for i, (method, color) in enumerate(zip(METHODS, ["#91a6b8", "#33435c", "#d87531", "#008374"])):
            counts = [median(int(r["expanded"]) for r in rows if r["suite"] == suite
                             and r["method"] == method and r["case"] == case) for case in cases]
            ax.barh([j + (i-1.5)*.19 for j in range(len(cases))], counts, .17,
                    label=method, color=color)
        ax.set_yticks(range(len(cases)), [c.replace("_", " ") for c in cases])
        ax.invert_yaxis()
        ax.set_title(title, loc="left", weight="bold")
        ax.set_xlabel("Expansion events per run")
        ax.xaxis.set_major_formatter(StrMethodFormatter("{x:,.0f}"))
        ax.locator_params(axis="x", nbins=5)
        ax.set_axisbelow(True)
        ax.grid(axis="x", color="#e4e9ee")
        ax.spines[:].set_visible(False)
        ax.tick_params(length=0, pad=5)
    fig.legend(*axes[0].get_legend_handles_labels(), loc="upper right",
               bbox_to_anchor=(.98, .90), ncol=4, frameon=False)
    fig.savefig(source.with_suffix(".png"), dpi=145)


if __name__ == "__main__":
    plot(Path(sys.argv[1]))
