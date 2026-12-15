"""Render six final-presentation SVG and PNG figures from the submitted data tables."""

import argparse
import csv
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT / "docs/studies/final_nmpc"
STUDY = ROOT / "docs/studies/nmpc_ablation/tables"
BLUE, ORANGE, TEAL, DARK = "#376391", "#b95525", "#087d74", "#203243"
plt.rcParams.update(
    {
        "font.family": ["Noto Sans CJK JP", "DejaVu Sans"],
        "svg.fonttype": "none",
        "svg.hashsalt": "town05",
        "axes.spines.top": False,
        "axes.spines.right": False,
        "font.size": 11,
    }
)


def rows(path):
    with path.open() as f:
        return list(csv.DictReader(f))


def save(fig, out, name, title, notes, bottom=0.22):
    fig.suptitle(
        title, x=0.07, y=0.97, ha="left", color=DARK, weight="bold", fontsize=16
    )
    fig.subplots_adjust(
        left=0.10, right=0.96, top=0.83, bottom=bottom, hspace=0.45, wspace=0.42
    )
    fig.text(0.07, 0.025, notes, fontsize=8, color=DARK, va="bottom")
    for ext in ("png", "svg"):
        fig.savefig(
            out / f"{name}.{ext}",
            dpi=260,
            metadata={"Date": None} if ext == "svg" else {},
        )
    svg = out / f"{name}.svg"
    svg.write_text(
        "\n".join(line.rstrip() for line in svg.read_text().splitlines()) + "\n"
    )
    plt.close(fig)


def architecture(out):
    fig, ax = plt.subplots(figsize=(13, 5.5))
    ax.axis("off")

    def box(x, y, width, height, label, color):
        ax.add_patch(
            plt.Rectangle(
                (x, y), width, height, facecolor="#f5f8fa", edgecolor=color, lw=1.5
            )
        )
        ax.text(
            x + width / 2, y + height / 2, label, ha="center", va="center", color=DARK
        )

    def arrow(a, b):
        ax.annotate("", xy=b, xytext=a, arrowprops=dict(arrowstyle="->", color=DARK))

    box(
        0.00,
        0.57,
        0.23,
        0.26,
        "측정 상태 · 직전 입력\n도로: actor 원점\n주차: 후륜축으로 위치 변환",
        BLUE,
    )
    box(
        0.00,
        0.12,
        0.23,
        0.26,
        "활성 참조 21개 노드\n현재 진행 방향 · 부호 속도\n주차 참조도 후륜축으로 변환",
        BLUE,
    )
    box(
        0.33,
        0.12,
        0.28,
        0.26,
        "참조에서 계산한 문맥\nα → 일곱 단계 가중치\nβ → 유효한 목표 노드 한 곳",
        TEAL,
    )
    box(
        0.33,
        0.57,
        0.28,
        0.26,
        "CasADi / IPOPT · 20단계\n단계 비용 + 참조 종단 8/6/4\n+ 조건부 목표 비용",
        TEAL,
    )
    box(
        0.70,
        0.62,
        0.30,
        0.32,
        "도로 · 정지 유지 또는 첫 입력\nControl → router (lease)\n→ vehicle_cmd_gate → raw converter\n(NMPC steer map) → CARLA",
        ORANGE,
    )
    box(
        0.70,
        0.16,
        0.30,
        0.32,
        "주차 · 기어 확인 후 FOLLOW\n첫 입력 → ParkingActuatorMap\n변속·HOLD: 감독기 제동\n→ lease 발행 → CARLA interface",
        ORANGE,
    )
    arrow((0.23, 0.70), (0.33, 0.70))
    arrow((0.23, 0.36), (0.33, 0.59))
    arrow((0.23, 0.25), (0.33, 0.25))
    arrow((0.47, 0.38), (0.47, 0.57))
    arrow((0.61, 0.73), (0.70, 0.79))
    arrow((0.61, 0.60), (0.70, 0.36))
    save(
        fig,
        out,
        "01-architecture",
        "통합 NMPC에서 α와 β가 적용되는 위치",
        "Code schematic · no statistical sample. N=20, Δt=0.10 s; acceleration in m/s², steering in rad.\nExample live run: 01-P1-A-mission-20261215T135803_139343Z.",
    )


def alpha(data, out):
    records = rows(data / "alpha.csv")
    rid = min(r["run"] for r in records)
    r = [s for s in records if s["run"] == rid]
    t = np.array([float(s["time_s"]) for s in r])
    t -= t[0]
    fig, axes = plt.subplots(3, 1, sharex=True, figsize=(11, 7))
    for ax, key, label, col in zip(
        axes,
        ["preview_curvature", "alpha", "q_y"],
        ["Preview |κ| p85 (1/m)", "α and demands (0–1)", "Lateral weight q_y"],
        [BLUE, ORANGE, TEAL],
    ):
        ax.plot(t, [float(s[key]) for s in r], color=col, label=label)
        ax.set_ylabel(label)
        ax.grid(axis="y", alpha=0.2)
    for k, c, ls in [("speed_demand", DARK, ":"), ("curvature_demand", TEAL, "--")]:
        axes[1].plot(
            t, [float(s[k]) for s in r], ls, lw=1.2, c=c, label=k.replace("_", " ")
        )
    axes[1].axhline(0.5, ls=":", lw=1, c=BLUE, label="Fixed midpoint")
    axes[1].legend(ncol=4, fontsize=8)
    axes[2].axhline(4, ls=":", c=DARK, label="Fixed q_y = 4")
    axes[2].legend(fontsize=8)
    axes[-1].set_xlabel("Simulation time from first published command (s)")
    save(
        fig,
        out,
        "02-context",
        "R2 첫 α Only 시행의 참조 곡률과 적용 가중치",
        f"{rid} · {sum(float(s['alpha']) > 0.5 for s in r)}/{len(r)} published samples above the Fixed midpoint (α=0.5).",
        bottom=0.13,
    )


def road(data, out):
    r = [s for s in rows(data / "road.csv") if s["scenario"] == "R2"]
    fig, axes = plt.subplots(2, 3, figsize=(12, 7.6))
    for ax, key, title, unit in zip(
        axes.flat,
        [
            "cte_rmse_m",
            "speed_rmse_mps",
            "yaw_rmse_deg",
            "command_jerk_rms_mps3",
            "wheel_rate_rms_radps",
            "body_jerk_rms_mps3",
        ],
        [
            "내부 CTE · Autoware 참조",
            "속도 오차",
            "방향 오차",
            "명령 jerk",
            "실측 조향률",
            "실측 jerk",
        ],
        [
            "RMSE (m)",
            "RMSE (m/s)",
            "RMSE (deg)",
            "RMS (m/s³)",
            "RMS (rad/s)",
            "RMS (m/s³)",
        ],
    ):
        blocks = []
        for block in ("1", "2"):
            v = [
                float(
                    next(s[key] for s in r if s["mode"] == mode and s["block"] == block)
                )
                for mode in ("F", "A")
            ]
            blocks.append(v)
            ax.plot([0, 1], v, lw=1, c="#9baab4")
            ax.scatter([0, 1], v, c=[BLUE, ORANGE], zorder=3)
        ax.set(
            xticks=[0, 1],
            xticklabels=["Fixed", "α only"],
            xlim=(-0.32, 1.32),
            ylabel=unit,
            ylim=(0, 1.2 * np.max(blocks)),
        )
        fixed, adaptive = np.mean(blocks, axis=0)
        ax.set_title(f"{title}  {100 * (adaptive / fixed - 1):+.1f}%")
        ax.grid(axis="y", alpha=0.2)
    ids = [
        "  |  ".join(s["run"] + " (n=" + s["n"] + ")" for s in r if s["block"] == b)
        for b in ("1", "2")
    ]
    save(
        fig,
        out,
        "03-road",
        "R2 두 블록에서 관측한 횡오차와 제어 입력 변화",
        "\n".join(ids)
        + "\nEach point is one completed run; lines pair F/A within each block. Change: ratio of two-run means. n counts published cycles.",
        bottom=0.17,
    )


def beta(data, out):
    path = rows(data / "predictions.csv")
    all_rows = rows(data / "replay.csv")
    fig, (ax, bx) = plt.subplots(1, 2, figsize=(12, 5.8))
    scored_x = {}
    for arm, color in [("F", BLUE), ("B", ORANGE)]:
        ss = [s for s in path if s["arm"] == arm]
        g = ss[0]

        def goal_frame(xkey, ykey):
            dx = np.array([float(s[xkey]) - float(g["goal_x_m"]) for s in ss])
            dy = np.array([float(s[ykey]) - float(g["goal_y_m"]) for s in ss])
            yaw = float(g["goal_yaw_rad"])
            return (
                100 * (dx * np.cos(yaw) + dy * np.sin(yaw)),
                100 * (-dx * np.sin(yaw) + dy * np.cos(yaw)),
            )

        x, y = goal_frame("x_m", "y_m")
        if arm == "F":
            rx, ry = goal_frame("ref_x_m", "ref_y_m")
            ax.plot(rx, ry, ".--", lw=1, color=TEAL, label="Reference nodes")
            ax.scatter(
                x[0],
                y[0],
                marker="o",
                s=75,
                facecolors="none",
                edgecolors=DARK,
                zorder=5,
                label="Measured start",
            )
            ax.annotate(
                "",
                xy=(x[2], y[2]),
                xytext=(x[1], y[1]),
                arrowprops=dict(arrowstyle="-|>", color=DARK),
                zorder=6,
            )
        ax.plot(x, y, ".-", label=f"{arm} prediction", color=color)
        node = int(g["goal_node"])
        ax.scatter(x[node], y[node], s=85, marker="s", color=color)
        scored_x[arm] = x[node]
    ax.scatter(0, 0, marker="*", s=110, color=DARK, label="Goal")
    ax.set(
        xlabel="Longitudinal to goal (cm)",
        ylabel="Lateral to goal (cm)",
        title="후륜축 예측 위치 · 가로/세로 축척 다름",
    )
    ax.update_datalim([[0.0, 0.0]])
    ax.autoscale_view()
    ax.axvline(0, lw=0.8, ls=":", color=DARK)
    ax.legend(fontsize=8, loc="center right")
    ids = sorted({r["run_id"] for r in all_rows})
    for i, rid in enumerate(ids):
        sel = [r for r in all_rows if r["run_id"] == rid]
        for offset, (a, b), col in [
            (-0.10, ("F", "B"), BLUE),
            (0.10, ("A", "AB"), TEAL),
        ]:
            means = [
                np.mean(
                    [
                        float(r["predicted_goal_node_position_m"])
                        for r in sel
                        if r["arm"] == m
                    ]
                )
                for m in (a, b)
            ]
            bx.scatter(
                i + offset,
                100 * (means[1] - means[0]),
                marker="o" if a == "F" else "s",
                c=col,
                label=b + " − " + a if i == 0 else None,
            )
    bx.set(
        xticks=range(4),
        xticklabels=[f"S{i + 1}" for i in range(4)],
        ylabel="Change in predicted goal error (cm)",
        title="원본 주행별 예측 오차 변화",
    )
    bx.axhline(0, ls=":", c=DARK)
    bx.legend()
    footer = [
        f"S{i + 1} {rid} (n={sum(r['run_id'] == rid and r['arm'] == 'F' for r in all_rows)})"
        for i, rid in enumerate(ids)
    ]
    save(
        fig,
        out,
        "04-goal",
        "같은 주차 상태에서 β가 예측 경로에 미친 영향",
        f"Left: S1, t={float(g['sim_s']):.3f} s, β={float(g['beta']):.2f}, square = goal node {node}/20. Signed longitudinal error: F {scored_x['F']:.1f} / B {scored_x['B']:.1f} cm.\n"
        + "\n".join(["   |   ".join(footer[:2]), "   |   ".join(footer[2:])])
        + "\n42 states × 4 objectives; 168 successful solves.",
    )


def coverage(out):
    runs = rows(STUDY / "runs.csv")
    coverage = rows(STUDY / "coverage.csv")
    fig, ax = plt.subplots(figsize=(12, 6.7))
    for j, arm in enumerate(("F", "A", "B", "AB")):
        for i, sc in enumerate(("R1", "R2", "P1", "P2")):
            c = next(
                (r for r in coverage if r["arm"] == arm and r["scenario"] == sc), None
            )
            if c is None:
                label = {"B": "B = F", "AB": "AB = A"}[arm] + "\nβ = 0"
                color = "#f3f4f4"
            else:
                label = f"actual {c['completed']}/{c['actual_attempts']}"
                if sc[0] == "P":
                    label += f"\nshadow {c['shadow_passes']}/{c['shadow_attempts']}"
                attempts, completed = int(c["actual_attempts"]), int(c["completed"])
                color = "#f3f4f4"
                if attempts:
                    color = "#d7eee8" if completed == attempts else "#f1d9bc"
            ax.add_patch(plt.Rectangle((j - 0.49, i - 0.46), 0.98, 0.92, color=color))
            ax.text(j, i, label, ha="center", va="center")
    ax.set(
        xticks=range(4),
        xticklabels=["F", "A", "B", "AB"],
        yticks=range(4),
        yticklabels=["R1", "R2", "P1", "P2"],
        xlim=(-0.5, 3.5),
        ylim=(3.5, -0.5),
    )
    ids = [r["run_id"] for r in runs if r["stage"] != "prepare"]
    notes = "Complete / attempted · 2 actuals planned per eligible cell. Replay: 42 states, separately. R3 unrun; P3 geometry only.\n"
    notes += "R1/A stopped before control; P1/F command freshness before parking; P2/AB server startup; P2/B shadow state freshness.\n"
    notes += "\n".join(["   ".join(ids[i : i + 3]) for i in range(0, len(ids), 3)])
    save(
        fig,
        out,
        "05-coverage",
        "시나리오별 실제 제어와 shadow 승인 범위",
        notes,
        bottom=0.32,
    )


def latency(data, out):
    timing = rows(data / "timing.csv")
    fig, axes = plt.subplots(1, 4, figsize=(12, 5))
    ids = sorted(set(r["run"] for r in timing))
    labels = ["Solver call", "Cycle work¹", "Callback period", "Proposal → gate²"]
    for ax, key, title in zip(
        axes, ["solve_ms", "work_ms", "period_ms", "proposal_gate_ms"], labels
    ):
        for i, rid in enumerate(ids):
            r = next(r for r in timing if r["run"] == rid and r["signal"] == key)
            low, high = float(r["median_ms"]), float(r["max_ms"])
            ax.vlines(i, low, high, color="#8c9da9")
            ax.scatter(i, low, c=TEAL, marker="o")
            ax.scatter(i, high, c=DARK, marker="^")
            if r["p95_ms"]:
                ax.scatter(i, float(r["p95_ms"]), marker="_", c=ORANGE, s=120)
        ax.set(
            title=title,
            xticks=[0, 1],
            xticklabels=["H1", "H2"],
            xlim=(-0.5, 1.5),
            ylabel="ms",
        )
        ax.grid(axis="y", alpha=0.2)
    save(
        fig,
        out,
        "06-timing",
        "마지막 두 리허설에서 측정한 솔버·제어 주기·명령 수신 시차",
        "Successful H1/H2 only. Separate road aborts 074150 / 075445: callback gaps 340 / 317 ms; applied feedback ages 428 / 402 ms.\n"
        "Circle: median   Dash: p95 where recorded   Triangle: maximum.  ¹ Excludes logging tail.  ² Observer receipt times, matched stamp; no pedal timestamp.\n"
        + "   |   ".join(
            f"H{i + 1} {rid} · 551 road solves / {next(r['n'] for r in timing if r['run'] == rid and r['signal'] == 'proposal_gate_ms')} matched"
            for i, rid in enumerate(ids)
        ),
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("new_output", type=Path)
    parser.add_argument("--data", type=Path, default=BASE / "data")
    args = parser.parse_args()
    args.new_output.mkdir(parents=True, exist_ok=False)
    architecture(args.new_output)
    alpha(args.data, args.new_output)
    road(args.data, args.new_output)
    beta(args.data, args.new_output)
    coverage(args.new_output)
    latency(args.data, args.new_output)
