"""Render the thesis recovery figures from the published derived samples."""

import argparse
import csv
from io import StringIO
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.ticker import FuncFormatter, MultipleLocator

ASSETS = Path(__file__).resolve().parents[2] / "docs/assets"
TRIAL_COLORS = ("#0072b2", "#9d4d01", "#007e68", "#85478c", "#bd3439")
TRIAL_STYLES = ("-", "--", "-.", ":", (0, (6, 2, 1, 2, 1, 2)))
REFERENCE = "#637184"
TIME_LABEL = "Elapsed simulation time (s)"
POSITION_LABEL = "Position error (mm)"
PLOT_STYLE = {
    "font.family": "DejaVu Sans",
    "font.size": 11,
    "axes.labelcolor": "#192634",
    "axes.edgecolor": "#9aa7b4",
    "axes.spines.top": False,
    "axes.spines.right": False,
    "axes.axisbelow": True,
    "text.color": "#192634",
    "xtick.color": "#3c4a58",
    "ytick.color": "#3c4a58",
    "grid.color": "#dde3e9",
    "grid.linewidth": 0.65,
    "legend.frameon": False,
    "path.simplify": False,
    "figure.facecolor": "white",
    "savefig.facecolor": "white",
    "svg.hashsalt": "amr-thesis-recovery",
}


def read_trials(directory):
    """Load error samples and controller events in elapsed simulation seconds."""
    with (directory / "recovery_events.csv").open(newline="") as source:
        events = {
            int(row["trial_id"]): (
                float(row["recovery_completion_sim_s"]),
                float(row["confirmed_stop_sim_s"]),
            )
            for row in csv.DictReader(source)
        }
    trials = {trial: [] for trial in sorted(events)}
    with (directory / "recovery_samples.csv").open(newline="") as source:
        for row in csv.DictReader(source):
            trials[int(row["trial_id"])].append(
                (
                    float(row["elapsed_sim_s"]),
                    float(row["position_error_mm"]),
                    float(row["absolute_heading_error_deg"]),
                )
            )
    return trials, events


def reference_line(ax, value, label, linestyle):
    ax.axhline(value, color=REFERENCE, linestyle=linestyle, linewidth=0.9)
    ax.text(
        1.015, value, label, transform=ax.get_yaxis_transform(),
        va="center", color=REFERENCE, fontsize=9, clip_on=False,
    )


def position_references(ax):
    reference_line(ax, 100, "100 mm", "--")
    reference_line(ax, 50, "50 mm", ":")


def time_axes(ax, end, left=0):
    ax.set_xlim(left, end)
    ax.grid(axis="both")
    ax.xaxis.set_major_locator(MultipleLocator(5))


def log_position_axis(ax, positions):
    # Preserve zero as an actual sample if it occurs in an input series.
    if 0 in positions:
        ax.set_yscale("symlog", linthresh=1)
        ax.set_ylim(bottom=0)
    else:
        ax.set_yscale("log")
    ax.yaxis.set_major_formatter(FuncFormatter(lambda value, _: f"{value:,g}".replace(",", " ")))


def error_history(trials, column):
    fig, ax = plt.subplots(figsize=(7.8, 4))
    for (trial, rows), color, style in zip(trials.items(), TRIAL_COLORS, TRIAL_STYLES):
        ax.plot(
            [row[0] for row in rows], [row[column] for row in rows],
            color=color, linestyle=style, linewidth=1.7, label=f"Trial {trial}",
        )
    time_axes(ax, max(rows[-1][0] for rows in trials.values()) + 0.6)
    ax.set_xlabel(TIME_LABEL)
    ax.legend(
        loc="lower left", bbox_to_anchor=(0, 1.015, 1, 0),
        mode="expand", ncol=len(trials), borderaxespad=0, fontsize=10,
    )
    if column == 1:
        log_position_axis(ax, [row[1] for rows in trials.values() for row in rows])
        ax.set_ylabel(POSITION_LABEL)
        position_references(ax)
    else:
        ax.set_ylim(bottom=0)
        ax.set_ylabel("Absolute heading error (°)")
        reference_line(ax, 5, "5°", "--")
    return fig


def recovery_timing(trials, events):
    fig, ax = plt.subplots(figsize=(7.8, 3.4))
    times = [
        (
            next(t for t, position, _ in rows if position < 100),
            next(t for t, position, heading in rows if position < 50 and heading < 5),
            events[trial][0],
        )
        for trial, rows in trials.items()
    ]
    for offsets, style in zip(
        zip(*times),
        [
            ("First < 100 mm", "#0072b2", "o"),
            ("First < 50 mm and < 5°", "#007e68", "D"),
            ("Recovery completion", "#9d4d01", "s"),
        ],
    ):
        label, color, marker = style
        ax.scatter(offsets, list(trials), color=color, marker=marker, s=52, label=label, zorder=3)
    ax.set_yticks(list(trials), [f"Trial {trial}" for trial in trials])
    ax.set_ylim(len(trials) + 0.55, 0.45)
    time_axes(ax, max(max(group) for group in times) + 1.5)
    ax.set_xlabel(TIME_LABEL)
    ax.legend(
        loc="lower left", bbox_to_anchor=(0, 1.015, 1, 0),
        mode="expand", ncol=3, borderaxespad=0, fontsize=9.5,
    )
    return fig


def trial_one(rows, events):
    fig, (full, detail) = plt.subplots(2, 1, figsize=(7.8, 6))
    times, positions, _ = zip(*rows)
    completion, stopped = events
    first_below = next(t for t, p in zip(times, positions) if p < 100)
    detail_start = round(first_below - 3, 3)
    detail_rows = [row for row in rows if row[0] >= detail_start]
    for ax, samples in ((full, rows), (detail, detail_rows)):
        t, p, _ = zip(*samples)
        ax.plot(t, p, color=TRIAL_COLORS[0], linewidth=1.7, marker="o", markersize=2.7)
        position_references(ax)
        ax.axvline(completion, color="#85478c", linewidth=1.1, linestyle="--",
                   label=f"Recovery completion ({completion:.3f} s)")
        ax.axvline(stopped, color="#263442", linewidth=1.1, linestyle="-.",
                   label=f"Confirmed stop ({stopped:.3f} s)")
        ax.set_ylabel(POSITION_LABEL)
    time_axes(full, times[-1] + 0.5)
    log_position_axis(full, positions)
    full.set_title("Full history", loc="left", fontsize=11)
    full.legend(loc="upper center", bbox_to_anchor=(0.50, 0.98), fontsize=9)
    time_axes(detail, times[-1] + 0.5, left=max(0, detail_rows[0][0] - 0.2))
    detail.set_ylim(0, max(100, *(row[1] for row in detail_rows)) * 1.12)
    detail.set_title("Convergence detail", loc="left", fontsize=11)
    detail.set_xlabel(TIME_LABEL)
    return fig


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data-dir", type=Path, default=ASSETS / "data")
    parser.add_argument("--output-dir", type=Path, default=ASSETS / "plots")
    args = parser.parse_args()
    trials, events = read_trials(args.data_dir)
    args.output_dir.mkdir(parents=True, exist_ok=True)
    with plt.rc_context(PLOT_STYLE):
        figures = (
            ("recovery_convergence", "Position error across five recovery trials",
             error_history(trials, 1)),
            ("recovery_timing", "Recovery milestones by trial", recovery_timing(trials, events)),
            ("recovery_trial_1", "Trial 1 position error and stop timing",
             trial_one(trials[1], events[1])),
            ("recovery_heading", "Absolute heading error across five recovery trials",
             error_history(trials, 2)),
        )
        for name, title, fig in figures:
            fig.tight_layout(pad=1.1)
            svg = StringIO()
            fig.savefig(svg, format="svg", metadata={"Title": title, "Date": None})
            # Matplotlib leaves trailing spaces inside multiline SVG path attributes.
            clean_svg = "\n".join(line.rstrip() for line in svg.getvalue().splitlines())
            (args.output_dir / f"{name}.svg").write_text(clean_svg + "\n", encoding="utf-8")
            plt.close(fig)


if __name__ == "__main__":
    main()
