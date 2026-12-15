"""Offline actor-origin metrics, with explicit frame, reference and interval validity."""

from collections import Counter
import math

import numpy as np

from project_support.demo_hud_data import wrap


class Segment:
    """Project onto one active polyline, interpolating physical yaw and signed speed."""

    def __init__(self, points):
        data = np.asarray(points, dtype=float)
        if (
            data.ndim != 2
            or data.shape[1] != 4
            or not len(data)
            or not np.isfinite(data).all()
        ):
            raise ValueError("Invalid reference geometry")
        self.data = data
        self.delta = np.diff(data[:, :2], axis=0)
        self.length2 = np.einsum("ij,ij->i", self.delta, self.delta)
        self.s = np.r_[0.0, np.cumsum(np.sqrt(self.length2))]

    def project(self, x, y, progress=None):
        pos = np.asarray((x, y))
        if self.s[-1] < 1.0e-9:
            point = self.data[0]
            if np.max(np.abs(self.data - point)) > 1.0e-8:
                raise ValueError("ambiguous_stationary_reference")
            sx, sy, yaw, speed = point
            along, curvature = 0.0, None
        else:
            t = np.clip(
                np.divide(
                    np.einsum("ij,ij->i", pos - self.data[:-1, :2], self.delta),
                    self.length2,
                    out=np.zeros_like(self.length2),
                    where=self.length2 > 1.0e-18,
                ),
                0.0,
                1.0,
            )
            projections = self.data[:-1, :2] + t[:, None] * self.delta
            squared = np.sum((pos - projections) ** 2, axis=1)
            squared[self.length2 <= 1.0e-18] = np.inf
            tied = np.flatnonzero(squared <= np.min(squared) + 1.0e-10)
            arcs = self.s[tied] + t[tied] * np.sqrt(self.length2[tied])
            if progress is None and np.ptp(arcs) > 0.5:
                raise ValueError("ambiguous_projection")
            i = (
                tied[0]
                if progress is None
                else tied[np.argmin(np.abs(arcs - progress))]
            )
            sx, sy = projections[i]
            a, b = self.data[i : i + 2]
            dyaw = wrap(b[2] - a[2])
            yaw, speed = a[2] + t[i] * dyaw, a[3] + t[i] * (b[3] - a[3])
            # Use the segment normal for distance. Orient its sign to the
            # physical vehicle heading, including on reverse segments.
            tangent = math.atan2(self.delta[i, 1], self.delta[i, 0])
            yaw = tangent if math.cos(yaw - tangent) >= 0 else tangent + math.pi
            along = self.s[i] + t[i] * math.sqrt(self.length2[i])
            curvature = dyaw / math.sqrt(self.length2[i])
        lateral = -math.sin(yaw) * (x - sx) + math.cos(yaw) * (y - sy)
        return float(lateral), float(speed), float(along), curvature


def distribution(values):
    """Sample percentiles; unavailable measurements retain a zero sample count."""
    a = np.asarray(values, dtype=float)
    if not len(a):
        return dict(n=0, mean=None, p50=None, p95=None, p99=None, max=None)
    if not np.isfinite(a).all():
        raise ValueError("Nonfinite metric input")
    p50, p95, p99 = np.percentile(a, [50, 95, 99])
    return dict(
        n=len(a),
        mean=float(np.mean(a)),
        p50=float(p50),
        p95=float(p95),
        p99=float(p99),
        max=float(np.max(a)),
    )


def valid_intervals(samples, max_gap):
    return [
        (b["time_s"] - a["time_s"], a, b)
        for a, b in zip(samples, samples[1:])
        if a.get("valid")
        and b.get("valid")
        and a["segment"] == b["segment"]
        and 0 < b["time_s"] - a["time_s"] <= max_gap
    ]


def filtered_body_jerk(samples, frames, max_gap):
    """Filter contiguous atomic frames inside verified phase intervals only."""
    from analyze_experiment import FILTER, derivative, filter_acceleration

    step = FILTER["sample_period_s"]
    # Half widths of the two centered filters plus one central-difference step.
    margin = FILTER["median_samples"] // 2 + FILTER["mean_samples"] // 2 + 1
    spans = []
    for dt, left, right in valid_intervals(samples, max_gap):
        if abs(dt - step * (right["frame"] - left["frame"])) > 1e-6:
            continue
        if spans and spans[-1][1] is left:
            spans[-1] = (spans[-1][0], right)
        else:
            spans.append((left, right))

    energy, duration, count = 0.0, 0.0, 0
    for first, last in spans:
        rows = [frames.get(i, {}) for i in range(first["frame"], last["frame"] + 1)]
        times = np.asarray([float(r.get("time_s", np.nan)) for r in rows])
        accel = np.asarray([float(r.get("a", np.nan)) for r in rows])
        good = np.flatnonzero(np.isfinite(times) & np.isfinite(accel))
        breaks = (np.diff(good) != 1) | (np.abs(np.diff(times[good]) - step) > 1e-6)
        for run in np.split(good, np.flatnonzero(breaks) + 1):
            if len(run) < 2 * margin + 2:
                continue
            jerk = derivative(filter_acceleration(accel[run]), step)[margin:-margin]
            dt = np.diff(times[run[margin:-margin]])
            energy += float(np.sum(dt * (jerk[:-1] ** 2 + jerk[1:] ** 2) * 0.5))
            duration += float(np.sum(dt))
            count += len(jerk)
    return dict(
        rms_mps3=math.sqrt(energy / duration) if duration else None,
        samples=count,
        valid_time_s=duration,
    )


def summarize(samples, max_gap):
    """Invalid and out-of-phase samples break adjacency, including at cusp holds."""
    valid = [s for s in samples if s.get("valid")]
    exclusions = Counter(s.get("reason") for s in samples if not s.get("valid"))
    eligible = len(samples) - exclusions["outside_phase"]
    intervals = valid_intervals(samples, max_gap)

    def rms(key):
        rows = [
            (dt, a[key], b[key])
            for dt, a, b in intervals
            if a.get(key) is not None and b.get(key) is not None
        ]
        duration = sum(dt for dt, _, _ in rows)
        return (
            math.sqrt(sum(dt * (x * x + y * y) * 0.5 for dt, x, y in rows) / duration)
            if duration
            else None
        )

    def derivative(key):
        rates = [
            ((b[key] - a[key]) / dt, dt)
            for dt, a, b in intervals
            if a.get(key) is not None and b.get(key) is not None
        ]
        return (
            math.sqrt(
                sum(rate * rate * dt for rate, dt in rates) / sum(dt for _, dt in rates)
            )
            if rates
            else None
        )

    cte = distribution([abs(s["cte"]) for s in valid])
    eligible_time = sum(
        b["time_s"] - a["time_s"]
        for a, b in zip(samples, samples[1:])
        if all(
            r.get("reason") != "outside_phase" and r.get("time_s") is not None
            for r in (a, b)
        )
        and a.get("segment") == b.get("segment")
        and b["time_s"] > a["time_s"]
    )
    valid_time = sum(dt for dt, _, _ in intervals)
    return dict(
        eligible=eligible,
        matched=len(valid),
        match_rate=len(valid) / eligible if eligible else None,
        excluded=dict(exclusions),
        eligible_time_s=eligible_time,
        valid_time_s=valid_time,
        time_coverage=valid_time / eligible_time if eligible_time else None,
        intervals=len(intervals),
        cte_rmse_m=rms("cte"),
        cte_p95_m=cte["p95"],
        cte_max_m=cte["max"],
        speed_rmse_mps=rms("speed_error"),
        body_accel_rms_mps2=rms("a"),
        body_jerk_rms_mps3=derivative("a"),
        body_lateral_accel_rms_mps2=rms("lateral_a"),
        wheel_rate_rms_radps=derivative("wheel"),
        wheel_rate_valid_time_s=sum(
            dt
            for dt, a, b in intervals
            if a.get("wheel") is not None and b.get("wheel") is not None
        ),
    )


def invalid(reason):
    return {"valid": False, "reason": reason}


def frame_index(rows):
    counts = Counter(int(r["frame"]) for r in rows)
    return {int(r["frame"]): r for r in rows if counts[int(r["frame"])] == 1}, counts


def check_time_order(rows, time_field):
    """Mark duplicates and out-of-order/reset samples; do not sort corrupt inputs."""
    frames = [int(r["frame"]) for r in rows]
    times = [float(r[time_field]) for r in rows]
    frame_counts, time_counts = Counter(frames), Counter(times)
    errors = []
    high_frame, high_time = -1, -math.inf
    for frame, ts in zip(frames, times):
        reason = None
        if not math.isfinite(ts):
            reason = "nonfinite_time"
        elif frame_counts[frame] > 1 or time_counts[ts] > 1:
            reason = "duplicate"
        elif frame < high_frame or ts < high_time:
            reason = "out_of_order"
        high_frame, high_time = max(high_frame, frame), max(high_time, ts)
        errors.append(reason)
    return errors
