"""Plot independent signal-line and actual NMPC records around a failed RED stop."""

import argparse
import json
from pathlib import Path

from evaluate_controller_comparison import read_csv, read_report


def main():
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trial", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    trial = json.loads((args.trial / "trial.json").read_text())
    mission = Path(trial["mission"])
    full = Path(trial["full"])
    (report,) = (mission / "signal").glob("*/traffic_signal_validation.yaml")
    signal = read_report(report)
    validation = read_report(full / "validation.yaml")
    if (
        validation.get("main_directories") != [str(mission)]
        or signal.get("red_overshoot") is not True
    ):
        parser.error("Expected a linked NMPC trial with an observed RED crossing")
    if args.output.exists():
        parser.error("Choose a new output file")
    samples = [r for r in read_csv(report.with_suffix(".csv")) if r["phase"] == "RED"]
    t_end = float(samples[-1]["t"])
    samples = [r for r in samples if float(r["t"]) >= t_end - 10]
    road = [
        r
        for r in read_csv(full / "control.csv")
        if r["published"] == "True"
        and t_end - 10 <= float(r["sim_time"]) <= t_end + 0.11
    ]
    t = [float(r["sim_time"]) for r in road]
    fig, axes = plt.subplots(
        3, 1, figsize=(8.8, 6.4), sharex=True, layout="constrained"
    )
    axes[0].plot(
        [float(r["t"]) for r in samples],
        [float(r["remaining_m"]) for r in samples],
        color="#264c7c",
        label="Front bumper to stop line",
    )
    axes[0].axhline(0, color="#a33622", ls="--", lw=1, label="Stop line")
    axes[0].set_ylabel("Distance (m)")
    axes[1].plot(
        t, [float(r["v"]) for r in road], label="Measured signed speed", color="#264c7c"
    )
    axes[1].plot(
        t,
        [float(r["reference_v"]) for r in road],
        label="NMPC reference",
        color="#ce6e22",
        ls="--",
    )
    axes[1].set_ylabel("Speed (m/s)")
    axes[2].plot(
        t,
        [float(r["actuation_throttle"]) for r in road],
        label="Reported throttle command",
        color="#ce6e22",
    )
    axes[2].plot(
        t,
        [float(r["actuation_brake"]) for r in road],
        label="Reported brake command",
        color="#277b72",
        alpha=0.85,
    )
    axes[2].set(ylabel="Converter output (0–1)", xlabel="ROS simulation time (s)")
    for ax in axes:
        ax.grid(alpha=0.22)
        ax.legend(loc="upper right", fontsize=8)
    breach = -signal["minimum_red_stop_line_distance_m"] * 1000
    fig.suptitle(
        f"Adaptive recovery trial · RED stop\nGuard recorded {breach:.2f} mm beyond the line"
    )
    args.output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(args.output, dpi=165)
    plt.close(fig)


if __name__ == "__main__":
    main()
