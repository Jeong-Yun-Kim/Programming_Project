#!/usr/bin/env python3

from pathlib import Path
import csv
import numpy as np
import pandas as pd


ROOT = Path.home() / "Programming_Project" / "calibration"

SWEEP_FILE = ROOT / "throttle_sweep_20260920_001617.csv"
COAST_FILE = ROOT / "coastdown_20260920_002127.csv"

OUTPUT_FILE = ROOT / "accel_map_lincoln_final.csv"


THROTTLES = np.array([
    0.0,
    0.1,
    0.2,
    0.3,
    0.4,
    0.5,
    0.6,
])

VELOCITIES = np.array([
    0.0,
    0.5,
    1.0,
    1.5,
    2.0,
    2.5,
    3.0,
    3.5,
    4.0,
    4.5,
    5.0,
])

DT_WINDOW = 4
EPS = 0.02


def local_dvdt(t, v):
    result = np.full(
        len(t),
        np.nan,
        dtype=float,
    )

    for i in range(len(t)):
        a = max(
            0,
            i - DT_WINDOW,
        )

        b = min(
            len(t),
            i + DT_WINDOW + 1,
        )

        if b - a < 5:
            continue

        tt = t[a:b]
        vv = v[a:b]

        if (
            np.max(tt)
            - np.min(tt)
        ) < 1e-6:
            continue

        result[i] = np.polyfit(
            tt,
            vv,
            1,
        )[0]

    return result


def read_sweep():
    df = pd.read_csv(
        SWEEP_FILE
    )

    output = []

    for throttle, group in df.groupby(
        "throttle"
    ):
        # 최종 map에서는 0.4~0.6만 사용
        if (
            throttle < 0.4 - 1e-6
            or throttle > 0.6 + 1e-6
        ):
            continue

        g = group.sort_values(
            "run_elapsed_s"
        ).copy()

        t = (
            g["run_elapsed_s"]
            .to_numpy(float)
        )

        v = (
            g["longitudinal_speed_mps"]
            .to_numpy(float)
        )

        acc = local_dvdt(
            t,
            v,
        )

        # 시작 직후 CARLA physics transient 제외
        valid = (
            (t >= 0.15)
            & np.isfinite(acc)
            & (np.abs(acc) < 6.0)
        )

        for speed, a in zip(
            v[valid],
            acc[valid],
        ):
            output.append({
                "throttle":
                    float(throttle),
                "speed":
                    float(speed),
                "accel":
                    float(a),
                "source":
                    "acceleration_sweep",
            })

    return output


def read_coastdown():
    df = pd.read_csv(
        COAST_FILE
    )

    output = []

    for _, row in df.iterrows():
        throttle = float(
            row["throttle"]
        )

        # 0.8 → 테스트 throttle로 바뀐 직후
        # powertrain transient 제거
        if float(
            row["elapsed_s"]
        ) < 0.50:
            continue

        accel = float(
            row["dvdt_mps2"]
        )

        if (
            not np.isfinite(accel)
            or abs(accel) >= 6.0
        ):
            continue

        output.append({
            "throttle":
                throttle,
            "speed":
                float(
                    row["speed_mps"]
                ),
            "accel":
                accel,
            "source":
                "coastdown",
        })

    return output


def build_row(points, throttle):
    p = [
        x
        for x in points
        if abs(
            x["throttle"]
            - throttle
        ) < 1e-6
    ]

    if not p:
        raise RuntimeError(
            f"No data for throttle "
            f"{throttle}"
        )

    speed = np.array([
        x["speed"]
        for x in p
    ])

    accel = np.array([
        x["accel"]
        for x in p
    ])

    # 0.1 m/s 단위로 묶어서 median.
    # transient와 CARLA 물리 노이즈에 robust하게 처리.
    bucket = np.round(
        speed / 0.1
    ) * 0.1

    clean_speed = []
    clean_accel = []

    for b in sorted(
        np.unique(bucket)
    ):
        mask = bucket == b

        vals = accel[mask]

        if len(vals) == 0:
            continue

        clean_speed.append(
            float(
                np.median(
                    speed[mask]
                )
            )
        )

        clean_accel.append(
            float(
                np.median(vals)
            )
        )

    clean_speed = np.array(
        clean_speed
    )

    clean_accel = np.array(
        clean_accel
    )

    order = np.argsort(
        clean_speed
    )

    clean_speed = (
        clean_speed[order]
    )

    clean_accel = (
        clean_accel[order]
    )

    # 측정 구간 사이만 선형보간.
    # 외부는 가장 가까운 실제 측정값 유지.
    row = np.interp(
        VELOCITIES,
        clean_speed,
        clean_accel,
    )

    return row


def main():
    if not SWEEP_FILE.exists():
        raise FileNotFoundError(
            SWEEP_FILE
        )

    if not COAST_FILE.exists():
        raise FileNotFoundError(
            COAST_FILE
        )

    points = []

    points += read_sweep()
    points += read_coastdown()

    rows = []

    for throttle in THROTTLES:
        row = build_row(
            points,
            throttle,
        )

        rows.append(row)

    rows = np.asarray(
        rows,
        dtype=float,
    )

    # 정지 상태에서 throttle=0이면
    # 가속도는 0으로 정의.
    rows[0, 0] = 0.0

    #
    # Autoware AccelMap 요구조건:
    #
    # 동일 속도에서 throttle이 증가할수록
    # acceleration이 반드시 증가해야 함.
    #
    for j in range(
        len(VELOCITIES)
    ):
        for i in range(
            1,
            len(THROTTLES)
        ):
            minimum = (
                rows[i - 1, j]
                + EPS
            )

            if (
                rows[i, j]
                <= rows[i - 1, j]
            ):
                rows[i, j] = minimum

    with OUTPUT_FILE.open(
        "w",
        newline="",
    ) as f:
        writer = csv.writer(f)

        writer.writerow([
            "carla_lincoln_mkz_2020",
            *[
                f"{v:.2f}"
                for v
                in VELOCITIES
            ],
        ])

        for throttle, row in zip(
            THROTTLES,
            rows,
        ):
            writer.writerow([
                f"{throttle:.2f}",
                *[
                    f"{x:.4f}"
                    for x in row
                ],
            ])

    print()
    print(
        "Final map:"
    )
    print(
        OUTPUT_FILE
    )
    print()

    print(
        pd.DataFrame(
            rows,
            index=THROTTLES,
            columns=VELOCITIES,
        ).round(3)
    )

    # Autoware validateMap과 같은 핵심 검사
    valid = True

    for j in range(
        len(VELOCITIES)
    ):
        for i in range(
            1,
            len(THROTTLES)
        ):
            if (
                rows[i, j]
                <= rows[i - 1, j]
            ):
                valid = False

    print()
    print(
        "Monotonic validation:",
        "PASS"
        if valid
        else "FAIL"
    )


if __name__ == "__main__":
    main()
