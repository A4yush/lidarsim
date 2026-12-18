#!/usr/bin/env python3
"""plot_results.py - turn lidarsim result files into figures (PNG for viewing, PDF for papers).

Usage:
    python tools/plot_results.py out_sweep          (folder that contains sweep.csv and/or v2x.csv)
    python tools/plot_results.py out_sweep --dark   (dark background, for slides)

Writes into <folder>/plots/:
    recall_vs_bandwidth   early-fusion recall for each voxel size, with ego / late / ideal for reference
    ontime_vs_bandwidth   share of early-fusion messages that arrived before the deadline
    recall_vs_datarate    what each voxel size costs (Mbit/s offered) against the recall it gives
    recall_per_frame      (from v2x.csv) recall of ego / early / late / ideal over time

Needs: matplotlib (pip install matplotlib). Uses only the Python standard library otherwise.
"""
import argparse
import csv
import os
import sys

try:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
except ImportError:
    sys.exit("matplotlib is missing: run  pip install matplotlib")

# Categorical colours in a fixed order (checked for colour-blind separation); every series also gets its
# own marker shape so it can be told apart in black-and-white print.
LIGHT = {"surface": "#ffffff", "text": "#191919", "muted": "#666666", "grid": "#e6e6e6",
         "series": ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17"]}
DARK = {"surface": "#191919", "text": "#efefef", "muted": "#9c9c9c", "grid": "#333333",
        "series": ["#338ced", "#e76624", "#00a888", "#d28e05", "#e24d8b", "#0aac23"]}
MARKERS = ["o", "s", "^", "D", "v", "P"]


def read_csv(path):
    with open(path, newline="") as f:
        return [{k: float(v) for k, v in row.items()} for row in csv.DictReader(f)]


def style(theme):
    plt.rcParams.update({
        "figure.facecolor": theme["surface"], "axes.facecolor": theme["surface"],
        "axes.edgecolor": theme["muted"], "axes.labelcolor": theme["text"], "text.color": theme["text"],
        "xtick.color": theme["muted"], "ytick.color": theme["muted"], "axes.grid": True,
        "grid.color": theme["grid"], "grid.linewidth": 0.8, "axes.spines.top": False,
        "axes.spines.right": False, "font.size": 10, "legend.frameon": False, "lines.linewidth": 2,
        "font.family": "serif", "font.serif": ["Times New Roman", "Times", "DejaVu Serif"],
    })


def save(fig, out, name):
    fig.tight_layout()
    for ext in ("png", "pdf"):
        fig.savefig(os.path.join(out, f"{name}.{ext}"), dpi=200, bbox_inches="tight")
    plt.close(fig)
    print("wrote", os.path.join(out, name + ".png / .pdf"))


def reference_lines(ax, rows, theme):
    """Ego alone, late fusion and ideal do not depend on the voxel size: draw them once, labelled at the right."""
    x_right = max(r["bandwidth_mbps"] for r in rows)
    def mean(key):
        return sum(r[key] for r in rows) / len(rows)
    for key, label, ls in (("recall_ideal", "ideal (no network)", "-"), ("recall_late", "late fusion", "--"),
                           ("recall_ego", "ego car alone", ":")):
        y = mean(key)
        ax.axhline(y, color=theme["muted"], linestyle=ls, linewidth=1.2, zorder=1)
        ax.annotate(f"{label} {y:.3f}", (x_right, y), xytext=(10, 0), textcoords="offset points",
                    va="center", fontsize=8, color=theme["muted"], annotation_clip=False)


def plot_sweep(rows, out, theme):
    voxels = sorted({r["voxel_m"] for r in rows})
    by_voxel = {v: sorted((r for r in rows if r["voxel_m"] == v), key=lambda r: r["bandwidth_mbps"]) for v in voxels}
    if len(voxels) > len(theme["series"]):
        print(f"note: only the first {len(theme['series'])} voxel sizes are plotted")
        voxels = voxels[: len(theme["series"])]

    def vlabel(v):
        return "raw cloud" if v == 0 else f"voxel {v:g} m"

    # 1. recall vs bandwidth
    fig, ax = plt.subplots(figsize=(6.4, 4.4))
    reference_lines(ax, rows, theme)
    for i, v in enumerate(voxels):
        rs = by_voxel[v]
        ax.plot([r["bandwidth_mbps"] for r in rs], [r["recall_early"] for r in rs], color=theme["series"][i],
                marker=MARKERS[i], markersize=6, markeredgecolor=theme["surface"], markeredgewidth=1,
                label=f"early fusion, {vlabel(v)}", zorder=3)
    ax.set_xscale("log")
    bws = sorted({r["bandwidth_mbps"] for r in rows})
    ax.set_xticks(bws)
    ax.set_xticklabels([f"{b:g}" for b in bws])
    ax.set_xlabel("link bandwidth per sender (Mbit/s, log scale)")
    ax.set_ylabel("recall (share of objects detected)")
    ax.set_title("Cooperative detection vs link bandwidth", loc="left", fontsize=11)
    ax.legend(loc="upper left", bbox_to_anchor=(0, -0.16), ncol=2, fontsize=8)
    save(fig, out, "recall_vs_bandwidth")

    # 2. on-time messages vs bandwidth
    fig, ax = plt.subplots(figsize=(6.4, 3.6))
    for i, v in enumerate(voxels):
        rs = by_voxel[v]
        ax.plot([r["bandwidth_mbps"] for r in rs], [100 * r["early_usable"] for r in rs], color=theme["series"][i],
                marker=MARKERS[i], markersize=6, markeredgecolor=theme["surface"], markeredgewidth=1,
                label=vlabel(v), zorder=3)
    ax.set_xscale("log")
    ax.set_xticks(bws)
    ax.set_xticklabels([f"{b:g}" for b in bws])
    ax.set_ylim(-3, 103)
    ax.set_xlabel("link bandwidth per sender (Mbit/s, log scale)")
    ax.set_ylabel("messages on time (%)")
    ax.set_title("Early-fusion messages that beat the deadline", loc="left", fontsize=11)
    ax.legend(loc="upper left", bbox_to_anchor=(0, -0.18), ncol=4, fontsize=8)
    save(fig, out, "ontime_vs_bandwidth")

    # 3. cost vs benefit: one point per voxel size, at the highest bandwidth (network not limiting)
    fig, ax = plt.subplots(figsize=(6.4, 3.8))
    top = max(bws)
    for i, v in enumerate(voxels):
        r = next(r for r in by_voxel[v] if r["bandwidth_mbps"] == top)
        ax.scatter(r["early_mbps"], r["recall_early"], s=60, color=theme["series"][i], marker=MARKERS[i],
                   edgecolors=theme["surface"], linewidths=1, zorder=3)
        ax.annotate(vlabel(v), (r["early_mbps"], r["recall_early"]), xytext=(6, 4), textcoords="offset points",
                    fontsize=8, color=theme["text"])
    ax.set_xlabel("data offered to the ego car, all senders together (Mbit/s)")
    ax.set_ylabel("early-fusion recall")
    ax.set_title(f"What compression costs in recall (link {top:g} Mbit/s)", loc="left", fontsize=11)
    save(fig, out, "recall_vs_datarate")


def plot_frames(rows, out, theme):
    from matplotlib.ticker import MaxNLocator
    fig, ax = plt.subplots(figsize=(6.4, 3.6))
    frames = [r["frame"] for r in rows]
    # Ideal is the upper bound: a grey reference drawn first, so a fusion line lying on it stays visible.
    ax.plot(frames, [r["recall_ideal"] for r in rows], color=theme["muted"], linewidth=4, alpha=0.45,
            label="ideal (no network)", zorder=2)
    for i, (key, label) in enumerate((("recall_ego", "ego alone"), ("recall_early", "early fusion"),
                                      ("recall_late", "late fusion"))):
        ax.plot(frames, [r[key] for r in rows], color=theme["series"][i], marker=MARKERS[i], markersize=5,
                linewidth=1.6, label=label, zorder=3 + i)
    ax.set_ylim(-0.03, 1.03)
    ax.xaxis.set_major_locator(MaxNLocator(integer=True))
    ax.set_xlabel("frame")
    ax.set_ylabel("recall")
    ax.set_title("Recall per frame (one network setting)", loc="left", fontsize=11)
    ax.legend(loc="upper left", bbox_to_anchor=(0, -0.18), ncol=4, fontsize=8)
    save(fig, out, "recall_per_frame")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("folder", help="lidarsim output folder (contains sweep.csv and/or v2x.csv)")
    ap.add_argument("--dark", action="store_true", help="dark background")
    args = ap.parse_args()
    theme = DARK if args.dark else LIGHT
    style(theme)
    out = os.path.join(args.folder, "plots")
    os.makedirs(out, exist_ok=True)
    found = False
    sweep = os.path.join(args.folder, "sweep.csv")
    if os.path.exists(sweep):
        plot_sweep(read_csv(sweep), out, theme)
        found = True
    v2x = os.path.join(args.folder, "v2x.csv")
    if os.path.exists(v2x):
        plot_frames(read_csv(v2x), out, theme)
        found = True
    if not found:
        sys.exit(f"no sweep.csv or v2x.csv in {args.folder}")


if __name__ == "__main__":
    main()
