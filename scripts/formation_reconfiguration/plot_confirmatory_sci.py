#!/usr/bin/env python3
"""Regenerate paper data figures from closed-loop 1-hop 4D SCI simulation outputs."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.patches import Patch
from matplotlib.ticker import MaxNLocator
import numpy as np

BLUE = "#24657b"
ORANGE = "#b47b43"
INK = "#344e5b"
GRAY = "#7d8c94"
SHADE = "#eaf0f2"
VALID_BG = "#f4f7f8"
FILL_OLD = "#dde5e8"
FILL_NEW = "#78a7b7"
BEACON = "#efd8be"

COVERAGE_SCENARIOS = (
    "deep_offshore",
    "small_belt",
    "parallel_2x12_6x4_p1",
    "parallel_2x12_6x4_p3",
)
SNAPSHOT_TIMES = (0, 30, 75, 150, 250, 450, 600, 760, 800, 850, 930, 1022.3)


def read_json(path: Path):
    if not path.is_file():
        raise FileNotFoundError(f"Required simulation JSON not found: {path}")
    return json.loads(path.read_bytes())


def save_fig(fig, path: Path):
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, metadata={"CreationDate": None, "ModDate": None})
    plt.close(fig)


def line_panel(height=1.18, left=0.145, bottom=0.285):
    fig, ax = plt.subplots(figsize=(3.45, height))
    fig.subplots_adjust(left=left, right=0.975, bottom=bottom, top=0.93)
    ax.spines[["right", "top"]].set_visible(False)
    ax.grid(axis="y", linewidth=0.4, color=GRAY, alpha=0.22)
    ax.set_axisbelow(True)
    ax.set_xlabel("Time (s)", labelpad=1.2)
    ax.tick_params(length=2.3, width=0.5, pad=1.8)
    return fig, ax


def plot_coverage(sim_dir: Path, out_dir: Path):
    written = []
    for name in COVERAGE_SCENARIOS:
        record = read_json(sim_dir / f"conf_{name}_sci.json")
        assert record["unified_config"]["estimator_mode"] == "sci_det4d_all"
        fig, ax = line_panel(height=1.18, left=0.145, bottom=0.285)
        ax.axvspan(
            record["fork_time_s"],
            record["switch"]["reconfig_complete_s"],
            color=SHADE,
            zorder=0,
            linewidth=0,
        )
        max_time = 0.0
        for arm, label, color, style, marker in (
            ("stay", "Keep", ORANGE, "--", "o"),
            ("switch", "Change", BLUE, "-", "s"),
        ):
            samples = {
                round(row["time_s"], 6): 100.0 * row["certified_coverage"]
                for row in record[arm]["coverage_curve"]
            }
            for key, level in (("t95_certified_s", 95.0), ("t100_certified_s", 100.0)):
                when = record[arm][key]
                if when is not None:
                    samples.setdefault(round(when, 6), level)
            times, coverage = zip(*sorted(samples.items()))
            max_time = max(max_time, times[-1])
            ax.plot(times, coverage, style, color=color, linewidth=1.2, label=label)
            ax.plot(
                times[-1],
                coverage[-1],
                marker=marker,
                ms=3.4,
                color=color,
                markeredgewidth=0.7,
                markerfacecolor="white",
                clip_on=False,
                zorder=5,
            )
        ax.set_ylim(0, 106)
        if name == "deep_offshore":
            ax.set_xlim(0, 1080)
            ax.xaxis.set_major_locator(MaxNLocator(5, integer=True))
        elif name == "parallel_2x12_6x4_p1":
            ax.set_xlim(0, 600)
            ax.set_xticks([0, 150, 300, 450, 600])
        else:
            ax.set_xlim(left=0)
            ax.xaxis.set_major_locator(MaxNLocator(5, integer=True))
        if name == "parallel_2x12_6x4_p3":
            ax.grid(False)
            ax.set_yticks([0, 100.0 / 3.0, 200.0 / 3.0, 100.0])
            ax.set_yticklabels(["0", "33", "67", "100"])
            for y_pct, tag, xpos in (
                (100.0 / 3.0, "End of pass 1", max_time * 0.57),
                (200.0 / 3.0, "End of pass 2", max_time * 0.99),
            ):
                ax.axhline(y_pct, ls="--", lw=0.6, color=GRAY, alpha=0.55, zorder=1)
                ax.text(
                    xpos, y_pct - 2.5, tag, fontsize=6.2, color=INK, ha="right", va="top"
                )
        else:
            ax.set_yticks([0, 50, 100])
        ax.set_ylabel("Coverage (%)", labelpad=1.2)
        ax.legend(
            loc="lower right", ncols=2, columnspacing=1, handlelength=1.5, frameon=False
        )
        target = out_dir / f"v2-coverage-{name}.pdf"
        save_fig(fig, target)
        written.append(target)
    return written


def plot_merge(merge_json: Path, out_dir: Path):
    record = read_json(merge_json)
    by_node = {int(row["node"]): row for row in record["gantt"]}
    order = [6, 5, 4]
    conc_rows = [by_node[n] for n in order]
    conc_end = float(record["makespan_s"])

    seq_rows = []
    cursor = 0.0
    for row in conc_rows:
        dur = float(row["duration_s"])
        seq_rows.append(
            {
                "node": int(row["node"]),
                "start_s": cursor,
                "duration_s": dur,
                "finish_s": cursor + dur,
            }
        )
        cursor += dur
    seq_end = cursor

    fig, ax = plt.subplots(figsize=(3.45, 1.72))
    fig.subplots_adjust(left=0.175, right=0.975, bottom=0.215, top=0.855)

    conc_ys = [5.4, 4.4, 3.4]
    seq_ys = [2.0, 1.0, 0.0]
    divider_y = 2.7

    ax.axhspan(-0.6, divider_y, color=VALID_BG, linewidth=0, zorder=0)
    ax.axhline(divider_y, color=GRAY, lw=0.55, alpha=0.45, zorder=1)

    for y, row in zip(conc_ys, conc_rows):
        ax.barh(
            y,
            float(row["duration_s"]),
            left=float(row["start_s"]),
            height=0.62,
            color=BLUE,
            edgecolor="none",
            zorder=3,
        )
    for y, row in zip(seq_ys, seq_rows):
        ax.barh(
            y,
            float(row["duration_s"]),
            left=float(row["start_s"]),
            height=0.62,
            color=ORANGE,
            edgecolor="none",
            zorder=3,
        )

    ax.axvline(conc_end, ls="--", lw=0.85, color=BLUE, alpha=0.85, zorder=4)
    ax.axvline(seq_end, ls="--", lw=0.85, color=ORANGE, alpha=0.85, zorder=4)
    ax.text(
        conc_end + 8.0,
        5.65,
        f"{conc_end:.1f} s",
        fontsize=7.0,
        color=BLUE,
        ha="left",
        va="top",
    )
    ax.text(
        seq_end - 8.0,
        5.65,
        f"{seq_end:.1f} s",
        fontsize=7.0,
        color=ORANGE,
        ha="right",
        va="top",
    )

    yticks = seq_ys[::-1] + conc_ys[::-1]
    ylabels = [f"sUAV {n}" for n in order[::-1]] + [f"sUAV {n}" for n in order[::-1]]
    ax.set_yticks(yticks)
    ax.set_yticklabels(ylabels, fontsize=7.0)
    ax.set(
        xlim=(0, max(610.0, seq_end + 35.0)),
        ylim=(-0.6, 6.05),
        xticks=[0, 100, 200, 300, 400, 500, 600],
        xlabel="Time (s)",
    )
    ax.spines[["top", "right"]].set_visible(False)
    ax.grid(axis="x", linewidth=0.4, color=GRAY, alpha=0.22)
    ax.set_axisbelow(True)
    ax.tick_params(length=2.2, width=0.5, pad=1.8)
    handles = [
        Patch(facecolor=BLUE, label="Concurrent"),
        Patch(facecolor=ORANGE, label="Sequential"),
    ]
    ax.legend(
        handles=handles,
        loc="lower center",
        bbox_to_anchor=(0.5, 1.01),
        ncol=2,
        frameon=False,
        fontsize=7.2,
        handlelength=1.1,
        columnspacing=1.2,
        borderaxespad=0,
    )
    target = out_dir / "v2-merge-gantt.pdf"
    save_fig(fig, target)
    return target


def plot_snapshots(sim_dir: Path, draw_json: Path, out_dir: Path):
    data = read_json(draw_json)
    record = read_json(sim_dir / "conf_deep_offshore_sci.json")
    grid = data["para"]["gridWorld"]
    valid = np.array(grid["valid"], dtype=bool)
    seen = np.zeros_like(valid)
    previous = seen.copy()
    coast = np.array(data["config"]["bases"]) / 1000.0
    boundary = np.array(data["para"]["world"]["boundary"]) / 1000.0
    gx, gy = np.array(grid["xLim"]) / 1000.0, np.array(grid["yLim"]) / 1000.0
    denominator = int(valid.sum())
    assert denominator == record["valid_cells"]
    snapshots = []
    curve = {
        round(row["time_s"], 4): row["certified_coverage"]
        for row in record["switch"]["coverage_curve"]
    }
    for frame in data["state"]:
        time_s = round(frame["runtime"], 4)
        indices = np.array(frame["update"], dtype=int)
        if len(indices):
            seen[indices[:, 1], indices[:, 0]] = True
        if time_s not in SNAPSHOT_TIMES or any(t == time_s for t, _ in snapshots):
            continue
        fraction = float((seen & valid).sum()) / denominator
        if time_s in curve:
            assert abs(fraction - curve[time_s]) < 1e-8, (time_s, fraction, curve[time_s])
        layer = np.zeros_like(valid, dtype=int)
        layer[valid] = 1
        layer[seen & valid] = 3
        layer[previous & valid] = 2
        previous[:] = seen
        idx_num = len(snapshots) + 1
        if idx_num <= 8:
            fig, ax = plt.subplots(figsize=(1.78, 0.84))
            fig.subplots_adjust(left=0.22, bottom=0.18, right=0.985, top=0.98)
        else:
            fig, ax = plt.subplots(figsize=(1.78, 0.98))
            fig.subplots_adjust(left=0.22, bottom=0.30, right=0.985, top=0.98)
        ax.imshow(
            layer.T,
            origin="lower",
            extent=[*gy, *gx],
            interpolation="nearest",
            cmap=ListedColormap(["white", VALID_BG, FILL_OLD, FILL_NEW]),
            vmin=0,
            vmax=3,
        )
        ax.plot(boundary[:, 1], boundary[:, 0], lw=0.65, color=INK)
        robots = {
            r["id"]: np.array([r["state"]["y"], r["state"]["x"]]) / 1000.0
            for r in frame["robots"]
        }
        for dep in frame["covariance_formation"]:
            node = robots[dep["id"]]
            refs = [robots[i] for i in dep["anchorIds"]] + [
                coast[i][::-1] for i in dep["baseIds"]
            ]
            for target in refs:
                ax.plot([node[0], target[0]], [node[1], target[1]], color=GRAY, lw=0.55, zorder=2)
        points = np.array(list(robots.values()))
        ax.scatter(
            coast[:, 1],
            coast[:, 0],
            marker="s",
            s=10,
            color=BEACON,
            edgecolors=INK,
            linewidths=0.45,
            zorder=3,
        )
        ax.scatter(
            points[:, 0],
            points[:, 1],
            s=9.5,
            color=BLUE,
            edgecolors="white",
            linewidths=0.35,
            zorder=4,
        )
        ax.set(
            xlim=(-0.15, 4.06),
            ylim=(-0.52, 1.55),
            aspect="equal",
            xticks=[0, 1, 2, 3, 4],
            yticks=[0, 1],
        )
        ax.spines[["top", "right"]].set_visible(False)
        ax.tick_params(length=2, width=0.45, pad=1.2)
        if idx_num in (1, 5, 9):
            ax.set_ylabel("Alongshore (km)", fontsize=6.6, labelpad=1.5)
        if idx_num in (9, 10, 11, 12):
            ax.set_xlabel("Offshore (km)", fontsize=6.6, labelpad=1.5)
        snapshots.append((time_s, fraction))
        save_fig(fig, out_dir / f"v2-deep-frame-{idx_num}.pdf")
    assert tuple(t for t, _ in snapshots) == SNAPSHOT_TIMES and snapshots[-1][1] == 1.0
    return snapshots


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--sim-dir",
        type=Path,
        default=Path("outputs/sim"),
        help="Directory containing conf_*_sci.json outputs (default: outputs/sim)",
    )
    parser.add_argument(
        "--merge-json",
        type=Path,
        default=None,
        help="Path to direct_merge_6uav_real_flight.json (default: <sim-dir>/direct_merge_6uav_real_flight.json)",
    )
    parser.add_argument(
        "--draw-json",
        type=Path,
        default=None,
        help="Path to deep_offshore_sci switch data.json (default: <sim-dir>/videos/deep_offshore_sci/switch/data.json)",
    )
    parser.add_argument(
        "--out-dir",
        type=Path,
        default=Path("outputs/figures"),
        help="Output directory for generated PDF figures (default: outputs/figures)",
    )
    parser.add_argument(
        "--only",
        choices=("all", "coverage", "merge", "snapshots"),
        default="all",
        help="Subset of paper figures to render (default: all)",
    )
    args = parser.parse_args()

    merge_json = args.merge_json or (args.sim_dir / "direct_merge_6uav_real_flight.json")
    draw_json = args.draw_json or (
        args.sim_dir / "videos" / "deep_offshore_sci" / "switch" / "data.json"
    )
    args.out_dir.mkdir(parents=True, exist_ok=True)

    plt.rcParams.update(
        {
            "font.family": "sans-serif",
            "font.sans-serif": ["Arial", "DejaVu Sans"],
            "mathtext.fontset": "dejavusans",
            "font.size": 8,
            "axes.labelsize": 8,
            "xtick.labelsize": 7.5,
            "ytick.labelsize": 7.5,
            "legend.fontsize": 7.2,
            "axes.linewidth": 0.65,
            "axes.spines.top": False,
            "axes.spines.right": False,
            "pdf.fonttype": 42,
            "path.simplify": False,
            "savefig.facecolor": "white",
        }
    )

    if args.only in ("all", "coverage"):
        for path in plot_coverage(args.sim_dir, args.out_dir):
            print(f"Wrote {path}")
    if args.only in ("all", "merge"):
        path = plot_merge(merge_json, args.out_dir)
        print(f"Wrote {path}")
    if args.only in ("all", "snapshots"):
        for t_s, frac in plot_snapshots(args.sim_dir, draw_json, args.out_dir):
            print(f"Snapshot {t_s:g} s: {100.0 * frac:.2f}% certified")


if __name__ == "__main__":
    main()
