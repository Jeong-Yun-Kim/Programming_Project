"""Create presentation figures only for registered trials with observations."""

import argparse
import csv
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

PALETTE = {"F": "#516779", "A": "#dc782f", "B": "#4278ac", "AB": "#117f6e"}


def replay_figure(replay, out):
    with (replay / "run_means.csv").open() as stream:
        rows = list(csv.DictReader(stream))
    ids = list(dict.fromkeys(row["run_id"] for row in rows))
    if not ids:
        return
    fig, ax = plt.subplots(figsize=(9, 5))
    for offset, arm in enumerate(PALETTE):
        values = [next(float(row["predicted_goal_node_position_m"]) * 100
                       for row in rows if row["run_id"] == run_id and row["arm"] == arm)
                  for run_id in ids]
        ax.scatter(np.arange(len(ids)) + (offset - 1.5) * .12, values, label=arm,
                   color=PALETTE[arm], s=50)
    ax.set_xticks(range(len(ids)), [i.split("-2026")[0] for i in ids])
    ax.set(ylabel="Predicted goal-node position error (cm)",
           title="Same-snapshot solver replay / positive goal gate")
    ax.legend(ncol=4)
    ax.grid(axis="y", alpha=.25)
    fig.subplots_adjust(bottom=.27)
    fig.text(.08, .03, "CARLA source runs (predictions only)\n" + "\n".join(ids), fontsize=7)
    fig.savefig(out / "goal_replay.png", dpi=180, bbox_inches="tight")
    plt.close(fig)


def figures(source, out, replay=None):
    from matplotlib import font_manager

    cjk = Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
    if cjk.exists():
        font_manager.fontManager.addfont(str(cjk))
        plt.rcParams["font.family"] = [
            font_manager.FontProperties(fname=str(cjk)).get_name(),
            "DejaVu Sans",
        ]
    report = json.loads((source / "report.json").read_text())
    trials = [r for r in report["attempts"] if r["stage"] in ("road", "mission")]
    good = [r for r in trials if r["status"] == "SUCCESS" and r["metrics"]]
    out.mkdir(parents=True, exist_ok=False)
    if replay is not None:
        replay_figure(replay, out)

    def save(fig, name, rows):
        ids = [r["run_id"] for r in rows]
        foot = "CARLA 0.9.16 • Town05   |   " + "   ".join(ids[:2])
        for i in range(2, len(ids), 2):
            foot += "\n" + "   ".join(ids[i : i + 2])
        if not ids:
            return
        fig.subplots_adjust(bottom=min(0.43, 0.15 + len(ids) * 0.009), top=0.88)
        fig.text(0.05, 0.018, foot, fontsize=6, color="#41515c")
        fig.savefig(out / f"{name}.png", dpi=180, bbox_inches="tight")
        plt.close(fig)

    def points(rows, key, title, unit, filename, registered=None):
        groups = registered or sorted(
            {(r["scenario"], r["mode"]) for r in rows},
            key=lambda x: (x[0], ["F", "A", "B", "AB"].index(x[1])),
        )
        if not groups:
            return
        fig, ax = plt.subplots(figsize=(9, 4.8))
        for i, (s, m) in enumerate(groups):
            values = [
                r["metrics"][key]
                for r in rows
                if (r["scenario"], r["mode"]) == (s, m)
                and r["metrics"].get(key) is not None
            ]
            if values:
                ax.scatter(
                    i + np.linspace(-0.08, 0.08, len(values))
                    if len(values) > 1
                    else [i],
                    values,
                    color=PALETTE[m],
                    s=39,
                )
                ax.hlines(np.mean(values), i - 0.18, i + 0.18, color=PALETTE[m])
            elif registered:
                ax.text(i, 0.08, "미측정", ha="center", fontsize=9, color="#69737a",
                        transform=ax.get_xaxis_transform())
        ax.set_xticks(range(len(groups)), [s + " / " + m for s, m in groups])
        ax.set_ylabel(unit)
        ax.set_title(title, loc="left")
        ax.grid(axis="y", alpha=0.25)
        save(fig, filename, rows)

    road = [r for r in good if r["stage"] == "road"]
    park = [r for r in good if r["stage"] == "mission"]
    points(
        road,
        "cte_rmse_m",
        "직선·회전 구간의 시간 가중 횡오차",
        "CTE RMSE (m)",
        "road_cte",
    )
    points(
        park,
        "final_position_m",
        "주차 최종 위치 오차",
        "위치 오차 (m)",
        "parking_position",
        [(s, a) for s in ("P1", "P2") for a in ("F", "A", "B", "AB")],
    )
    points(
        good,
        "solver_p95_ms",
        "실행별 솔버 계산시간",
        "95백분위 (ms)",
        "solver_time",
    )
    points(
        road,
        "body_jerk_rms_mps3",
        "도로 실측 종가속도의 변화율",
        "RMS jerk (m/s³)",
        "road_jerk",
    )
    if road:
        fig, axes = plt.subplots(1, 2, figsize=(10, 4.8))
        for r in road:
            m = r["metrics"]
            axes[0].scatter(
                m["curvature_p95_inv_m"], m["cte_rmse_m"], color=PALETTE[r["mode"]]
            )
            axes[1].scatter(
                m["reference_speed_mean_mps"],
                m["speed_mean_mps"],
                color=PALETTE[r["mode"]],
            )
        axes[0].set(xlabel="참조 |곡률| p95 (1/m)", ylabel="CTE RMSE (m)")
        axes[1].set(xlabel="평균 기준 속도 (m/s)", ylabel="평균 측정 속도 (m/s)")
        fig.suptitle("실제 도로 조건과 속도  ·  F 회색, A 주황")
        save(fig, "road_conditions", road)
        selected = []
        for sc in sorted({r["scenario"] for r in road}):
            candidates = sorted(
                (r for r in road if r["scenario"] == sc and r["mode"] == "A"),
                key=lambda r: r["block"],
            )
            selected.extend(candidates[:1])
        if selected:
            fig, axes = plt.subplots(
                len(selected), 1, figsize=(9, 2.8 * len(selected) + 1), squeeze=False
            )
            fig.subplots_adjust(hspace=0.62)
            for ax, r in zip(axes[:, 0], selected):
                with (source / (r["run_id"] + ".csv")).open() as f:
                    rows = [x for x in csv.DictReader(f) if x["valid"] == "True"]
                t = np.array([float(x["time_s"]) for x in rows])
                ax.plot(
                    t - t[0],
                    [float(x["actual_alpha"]) for x in rows],
                    color=PALETTE["A"],
                    label="적용 α",
                )
                for key, label, color, style in (
                    ("curvature_demand", "예측 곡률 요구", "#008871", "--"),
                    ("speed_change_demand", "속도 변화 요구", "#63458e", ":"),
                ):
                    ax.plot(t-t[0], [float(x[key]) for x in rows], label=label,
                            color=color, linestyle=style, alpha=.85)
                ax.legend(fontsize=8, loc="lower left")
                ax.set(
                    ylabel="적용 α",
                    xlabel="시뮬레이션 시간 (s)",
                    title=r["scenario"],
                    ylim=(-0.03, 1.03),
                )
                second = ax.twinx()
                second.plot(
                    t - t[0],
                    [float(x["k"]) for x in rows],
                    color=PALETTE["B"],
                    alpha=0.7,
                )
                ax.yaxis.label.set_color(PALETTE["A"])
                second.set_ylabel("참조 |곡률| (1/m)", color=PALETTE["B"])
            save(fig, "alpha_curvature", selected)
    exposed = [
        r
        for r in park
        if r["exposure_ok"] and r["mode"] in ("B", "AB") and r["block"] == 1
    ]
    shadow_only = not exposed
    if shadow_only:
        exposed = [r for r in report["attempts"] if r["stage"] == "shadow"
                   and r["status"] == "SUCCESS" and r.get("shadow_candidate", {}).get("positive_beta_samples")]
    if exposed:
        fig, axes = plt.subplots(1, 2, figsize=(10, 5))
        for r in exposed:
            with (source / (r["run_id"] + ".csv")).open() as f:
                rows = [
                    x
                    for x in csv.DictReader(f)
                    if x["valid"] == "True"
                    and x["segment"] == "3"
                    and float(x["goal_distance"]) < 1
                ]
            t = np.array([float(x["time_s"]) for x in rows])
            if not len(t):
                continue
            t -= t[0]
            for ax, key in zip(axes, ("candidate_beta" if shadow_only else "beta", "goal_distance")):
                ax.plot(
                    t,
                    [float(x[key]) for x in rows],
                    label=r["scenario"] + " " + r["mode"],
                )
                ax.set_xlabel("목표 1 m 이내 진입 후 시간 (s)")
        axes[0].set_ylabel("후보 β" if shadow_only else "적용 β")
        axes[1].set_ylabel("목표까지 거리 (m)")
        axes[0].legend()
        fig.suptitle("실제 F 주행 중 후보 β와 측정 거리 (shadow)" if shadow_only else "최종 FOLLOW 접근 구간")
        save(fig, "parking_beta", exposed)
    if trials:
        keys = sorted({r["scenario"] + "/" + r["mode"] for r in trials})
        fig, ax = plt.subplots(figsize=(10, 4.7))
        groups = [
            [r for r in trials if r["scenario"] + "/" + r["mode"] == key]
            for key in keys
        ]
        n = [sum(r["status"] == "SUCCESS" for r in g) for g in groups]
        ax.bar(keys, n, color="#177d69", label="완료")
        bottom = np.asarray(n)
        reasons = {"setup": "준비 중단", "road_before_control": "도로 제어 전 중단",
                   "road": "도로 주행 중단", "before_parking": "주차 인계 전 중단",
                   "parking_path": "주차 경로 생성 실패", "parking_initialization": "주차 초기화 중단",
                   "parking_control": "주차 제어 중단", "unknown": "중단 단계 미확인"}
        for stage in sorted({r["failure_stage"] for r in trials if r["status"] == "FAILED"}):
            counts = [sum(r["failure_stage"] == stage for r in g) for g in groups]
            ax.bar(keys, counts, bottom=bottom, label=reasons[stage])
            bottom = bottom + counts
        ax.set(ylabel="시행 횟수 (회)", title="사전 등록된 시도와 완주")
        ax.legend(fontsize=8, ncol=2)
        save(fig, "completion", trials)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("source", type=Path)
    p.add_argument("output", type=Path)
    p.add_argument("--replay", type=Path)
    a = p.parse_args()
    figures(a.source, a.output, a.replay)
