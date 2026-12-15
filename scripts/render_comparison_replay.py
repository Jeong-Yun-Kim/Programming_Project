"""Render a phase-aligned measured trajectory replay for one CARLA block."""

import argparse
import json
from pathlib import Path

import numpy as np
from controller_comparison_series import MODES
from summarize_controller_comparison import attempts, paired


def trace(folder, phase, gap):
    rows = [
        json.loads(line)
        for line in (folder / (phase + ".jsonl")).read_text().splitlines()
    ]
    valid = [r for r in rows if r["valid"]]
    if not valid:
        return np.empty((0, 3))
    start = valid[0]["time_s"]
    points = []
    previous = None
    for r in rows:
        if not r["valid"]:
            previous = None
            continue
        if points and (
            not previous
            or previous["segment"] != r["segment"]
            or r["time_s"] - previous["time_s"] > gap
        ):
            points.append((r["time_s"] - start, np.nan, np.nan))
        points.append((r["time_s"] - start, r["x"], r["y"]))
        previous = r
    return np.asarray(points)


def main():
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.animation import FFMpegWriter

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("campaign", type=Path)
    parser.add_argument("--block", type=int, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument(
        "--show-incomplete",
        action="store_true",
        help="Retain a failed trial and label the missing phase",
    )
    args = parser.parse_args()
    rows = attempts(args.campaign)
    if args.show_incomplete:
        selected = [
            r for r in rows if r["block"] == args.block and r["mission_started"]
        ]
        block = {r["mode"]: r for r in selected}
        if len(selected) != len(MODES) or set(block) != set(MODES):
            parser.error("One identified attempt per controller is required")
    else:
        blocks, _, _ = paired(rows)
        (block,) = [b for b in blocks if b["stock"]["block"] == args.block]
    if args.output.exists():
        parser.error("Output must be a new MP4")
    fig, axes = plt.subplots(1, 2, figsize=(10, 5), layout="constrained")
    paths = []
    for ax, phase, title, gap in zip(
        axes,
        ("road", "parking"),
        ("Road, from engage", "Parking, from first FOLLOW"),
        (0.31, 0.076),
    ):
        for mode, color in zip(MODES, ("#255597", "#c96615", "#36824c")):
            d = trace(args.campaign / "evaluation" / block[mode]["run"], phase, gap)
            label = mode.capitalize()
            if block[mode]["status"] != "SUCCESS":
                label += " (mission stopped)"
            if not len(d):
                ax.text(
                    0.02,
                    0.02,
                    f"{label}: no {phase} samples",
                    transform=ax.transAxes,
                    fontsize=9,
                )
                continue
            ax.update_datalim(d[np.isfinite(d[:, 1]), 1:])
            ax.plot(d[:, 1], d[:, 2], color=color, alpha=0.12, lw=1)
            (line,) = ax.plot([], [], color=color, lw=1.8, label=label)
            (dot,) = ax.plot([], [], marker="o", ms=5, color=color)
            paths.append((d, line, dot))
        ax.autoscale()
        ax.set(
            xlabel="ROS map x (m)", ylabel="ROS map y (m)", title=title, aspect="equal"
        )
        ax.grid(alpha=0.2)
    axes[0].legend(loc="best", fontsize=8)
    clock = fig.suptitle("")
    duration = max(d[-1, 0] for d, _, _ in paths)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    writer = FFMpegWriter(
        fps=12, codec="libx264", extra_args=["-pix_fmt", "yuv420p", "-threads", "1"]
    )
    with writer.saving(fig, str(args.output), dpi=110):
        for t in np.arange(0, duration + 1, 0.8):
            for d, line, dot in paths:
                n = np.searchsorted(d[:, 0], t, side="right")
                line.set_data(d[:n, 1], d[:n, 2])
                # Hide the marker while a frame is missing or the phase is over.
                if n and 0 <= t - d[n - 1, 0] <= 0.31:
                    dot.set_data([d[n - 1, 1]], [d[n - 1, 2]])
                else:
                    dot.set_data([], [])
            clock.set_text(
                f"CARLA measured poses  |  block {args.block}  |  phase elapsed {t:.1f} s"
            )
            writer.grab_frame()
    plt.close(fig)
    print(args.output)


if __name__ == "__main__":
    main()
