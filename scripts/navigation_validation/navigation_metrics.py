"""Observer-only per-mission speed and causal path tracking measurements.

No ROS dependency or command output. A plan becomes effective at its receipt
simulation time, only for the goal active at receipt. Historical measurements
are never rescored against a later replan.
"""

from bisect import bisect_right
import math

import numpy as np

from goal_accuracy import interpolate_pose
from metrics import transform, wrap


def path_error(robot, points):
    """Unsigned distance to polyline segments, plus heading minus tangent."""
    p = np.asarray(points, dtype=float)
    if p.ndim != 2 or p.shape[1:] != (2,) or not len(p) or not np.all(np.isfinite(p)):
        return None, None
    if len(p) == 1:
        return float(np.linalg.norm(np.asarray(robot[:2]) - p[0])), None
    vectors = np.diff(p, axis=0)
    length2 = np.sum(vectors * vectors, axis=1)
    keep = length2 > 1e-16
    if not np.any(keep):
        return float(np.linalg.norm(np.asarray(robot[:2]) - p[0])), None
    a, v, length2 = p[:-1][keep], vectors[keep], length2[keep]
    fraction = np.clip(np.sum((robot[:2] - a) * v, axis=1) / length2, 0, 1)
    distances = np.linalg.norm(a + fraction[:, None] * v - robot[:2], axis=1)
    index = int(np.argmin(distances))
    return float(distances[index]), wrap(robot[2] - math.atan2(v[index, 1], v[index, 0]))


def error_summary(rows):
    measured = [r for r in rows if r["status"] == "MEASURED"]
    out = {
        "samples": len(rows),
        "measured_samples": len(measured),
        "unverified_samples": len(rows) - len(measured),
    }
    if measured:
        errors = np.asarray([r["cross_track_m"] for r in measured])
        out.update(
            mean_m=float(errors.mean()),
            rmse_m=float(np.sqrt(np.mean(errors**2))),
            p95_m=float(np.percentile(errors, 95)),
            max_m=float(errors.max()),
        )
        headings = [r["heading_error_rad"] for r in measured if r["heading_error_rad"] is not None]
        if headings:
            out["heading_rmse_rad"] = float(np.sqrt(np.mean(np.square(headings))))
    return out


def mission_speed(truth, start, end, max_gap=0.10):
    """Physical travelled distance / full mission simulation duration, stops included."""
    out = {
        "status": "UNVERIFIED",
        "reason": None,
        "duration_sim_s": end - start,
        "distance_m": None,
        "average_speed_mps": None,
    }
    if not end > start:
        return dict(out, reason="NONPOSITIVE_DURATION")
    a, why_a = interpolate_pose(truth, start, max_gap)
    b, why_b = interpolate_pose(truth, end, max_gap)
    if a is None or b is None:
        return dict(out, reason="START_" + why_a if a is None else "END_" + why_b)
    samples = np.asarray(
        [(start, *a)] + [tuple(row) for row in truth if start < row[0] < end] + [(end, *b)],
        dtype=float,
    )
    dt = np.diff(samples[:, 0])
    if np.any(dt <= 0):
        return dict(out, reason="TIME_RESET_OR_DUPLICATE")
    if np.max(dt) > max_gap + 1e-9:
        return dict(out, reason="TIMESTAMP_GAP")
    distance = np.linalg.norm(np.diff(samples[:, 1:3], axis=0), axis=1)
    yaw_step = np.array([abs(wrap(v)) for v in np.diff(samples[:, 3])])
    if np.any(distance > 0.25) or np.any(yaw_step > 0.5):
        return dict(out, reason="DISCONTINUITY")
    total = float(distance.sum())
    return dict(out, status="MEASURED", distance_m=total, average_speed_mps=total / (end - start))


class NavigationMetrics:
    """One accepted NavigateToPose UUID per mission; every path output has an ID."""

    def __init__(self, max_gap=0.10, local_max_age=0.5):
        self.max_gap = max_gap
        self.local_max_age = local_max_age
        self.goals = {}
        self.plans = []
        self.summaries = {}

    def accepted(self, uuid, time, requested_goal=None):
        if uuid not in self.goals:
            self.goals[uuid] = {"start": time, "end": None, "requested_goal": requested_goal}

    def result(self, uuid, time, status, error_code=0):
        if uuid not in self.goals:
            # Recording may have started after the goal; never invent its start.
            self.goals[uuid] = {"start": None, "requested_goal": None}
        self.goals[uuid].update(end=time, nav2_status=status, error_code=error_code)

    def active_uuid(self, time):
        candidates = [
            uid
            for uid, g in self.goals.items()
            if g.get("start") is not None
            and g["start"] <= time
            and (g.get("end") is None or time < g["end"])
        ]
        return candidates[0] if len(candidates) == 1 else None

    def plan(self, kind, plan_id, receipt, source_stamp, points, source_frame, reason=None):
        uid = self.active_uuid(receipt)
        if uid is not None and source_stamp > 0 and source_stamp < self.goals[uid]["start"] - 1e-9:
            reason = "SOURCE_STAMP_BEFORE_GOAL"
        event = {
            "uuid": uid,
            "kind": kind,
            "plan_id": plan_id,
            "receipt_sim_s": receipt,
            "source_stamp_s": source_stamp,
            "source_frame": source_frame,
            "points_map": points,
            "reason": reason,
        }
        if uid is not None:
            self.plans.append(event)
        return event

    def evaluate(self, uuid, truth, fixed, verified):
        goal = self.goals[uuid]
        start, end = goal.get("start"), goal.get("end")
        summary = {
            "uuid": uuid,
            "start_sim_s": start,
            "end_sim_s": end,
            "nav2_status": goal.get("nav2_status"),
            "error_code": goal.get("error_code"),
            "requested_goal": goal.get("requested_goal"),
            "plans": [],
        }
        if start is None:
            summary["speed"] = {
                "status": "UNVERIFIED",
                "reason": "MISSING_START_OR_RESULT",
                "distance_m": None,
                "average_speed_mps": None,
            }
            return summary, []
        if end is None:
            summary["speed"] = {
                "status": "UNVERIFIED",
                "reason": "MISSING_START_OR_RESULT",
                "distance_m": None,
                "average_speed_mps": None,
            }
            end = truth[-1][0] if truth else start
            summary["tracking_until_sim_s"] = end
        else:
            summary["speed"] = mission_speed(truth, start, end, self.max_gap)
        rows = []
        for kind in ("global", "local"):
            plans = sorted(
                [
                    p
                    for p in self.plans
                    if p["uuid"] == uuid
                    and p["kind"] == kind
                    and start <= p["receipt_sim_s"] <= end
                ],
                key=lambda p: p["receipt_sim_s"],
            )
            times = [p["receipt_sim_s"] for p in plans]
            kind_rows = []
            groups = {}
            for sample in truth:
                t = sample[0]
                if not start <= t <= end:
                    continue
                index = bisect_right(times, t) - 1
                plan = plans[index] if index >= 0 else None
                reason = "NO_PLAN_FOR_GOAL" if plan is None else plan["reason"]
                if fixed is None or not verified:
                    reason = "NO_VERIFIED_WORLD_TO_MAP"
                elif (
                    plan is not None
                    and kind == "local"
                    and t - plan["receipt_sim_s"] > self.local_max_age
                ):
                    reason = "STALE_LOCAL_PLAN"
                robot = transform(sample[1:], fixed) if fixed is not None else None
                if not np.all(np.isfinite(sample)):
                    reason = "NONFINITE_GROUND_TRUTH"
                distance, heading = (None, None)
                if reason is None:
                    distance, heading = path_error(robot, plan["points_map"])
                    if distance is None:
                        reason = "EMPTY_OR_INVALID_PLAN"
                row = {
                    "uuid": uuid,
                    "kind": kind,
                    "stamp_s": t,
                    "plan_id": plan["plan_id"] if plan else None,
                    "plan_receipt_sim_s": plan["receipt_sim_s"] if plan else None,
                    "plan_source_stamp_s": plan["source_stamp_s"] if plan else None,
                    "cross_track_m": distance,
                    "heading_error_rad": heading,
                    "status": "MEASURED" if reason is None else "UNVERIFIED",
                    "reason": reason,
                }
                kind_rows.append(row)
                if plan is not None:
                    groups.setdefault(plan["plan_id"], []).append(row)
            rows.extend(kind_rows)
            summary[kind + "_tracking"] = error_summary(kind_rows)
            # Includes plans with zero samples (e.g. two updates at the same sim time).
            for i, plan in enumerate(plans):
                group = groups.get(plan["plan_id"], [])
                summary["plans"].append(
                    {
                        "kind": kind,
                        "plan_id": plan["plan_id"],
                        "valid_from_sim_s": plan["receipt_sim_s"],
                        "valid_until_sim_s": (
                            plans[i + 1]["receipt_sim_s"] if i + 1 < len(plans) else end
                        ),
                        "source_frame": plan["source_frame"],
                        "reason": plan["reason"],
                        **error_summary(group),
                    }
                )
        return summary, rows

    def finalize(self, truth, fixed, verified, force=False):
        """Wait for GT brackets after result; force marks missing data as unverified."""
        outputs = []
        last = truth[-1][0] if truth else -math.inf
        for uid, goal in self.goals.items():
            if uid in self.summaries:
                continue
            if not force and (goal.get("end") is None or last < goal["end"]):
                continue
            summary, rows = self.evaluate(uid, truth, fixed, verified)
            self.summaries[uid] = summary
            self.plans = [p for p in self.plans if p["uuid"] != uid]
            outputs.append((summary, rows))
        return outputs
