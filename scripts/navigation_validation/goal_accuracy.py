"""Per-goal scoring independent of ROS: no pose fitting or temporal extrapolation."""

import hashlib
import json
import math
from pathlib import Path
import numpy as np
from metrics import wrap, transform


def load_survey(path, root):
    """Require validated registration and exact hashes of its input files."""
    data = json.loads(Path(path).read_text())
    if data.get("status") != "GEOMETRY_VALIDATED":
        raise ValueError("Alignment survey not validated")
    for name, digest in data["input_hashes"].items():
        if hashlib.sha256((Path(root) / name).read_bytes()).hexdigest() != digest:
            raise ValueError("Alignment survey input changed: " + name)
    t = data["world_to_map"]
    if len(t) != 3 or not all(math.isfinite(v) for v in t):
        raise ValueError("Invalid SE(2) transform")
    return data


def interpolate_pose(samples, t, max_gap=0.10):
    """Return a bracketed XY/yaw pose or a reason for refusing interpolation."""
    if not samples:
        return None, "NO_SAMPLES"
    data = np.array(samples, dtype=float)
    if not np.all(np.isfinite(data)):
        return None, "NONFINITE_DATA"
    if np.any(np.diff(data[:, 0]) < 0):
        return None, "TIME_RESET"
    exact = np.flatnonzero(np.abs(data[:, 0] - t) < 1e-9)
    if len(exact):
        return tuple(data[exact[-1], 1:4]), "EXACT"
    i = np.searchsorted(data[:, 0], t)
    if i == 0 or i == len(data):
        return None, "NO_BRACKET"
    a, b = data[i - 1], data[i]
    dt = b[0] - a[0]
    if dt <= 0 or dt > max_gap:
        return None, "TIMESTAMP_GAP"
    if np.linalg.norm(b[1:3] - a[1:3]) > 0.25 or abs(wrap(b[3] - a[3])) > 0.5:
        return None, "DISCONTINUITY"
    f = (t - a[0]) / dt
    return (
        float(a[1] + f * (b[1] - a[1])),
        float(a[2] + f * (b[2] - a[2])),
        wrap(a[3] + f * wrap(b[3] - a[3])),
    ), "INTERPOLATED"


def score_goal(result, truth_samples, transform_fixed, verified, max_gap=0.10):
    out = {
        "uuid": result["uuid"],
        "result_sim_s": result["sim_s"],
        "nav2_status": result["status"],
        "accuracy_status": "UNVERIFIED",
        "reason": None,
    }
    if result["status"] != 4 or result.get("error_code", 0) != 0:
        out.update(accuracy_status="NOT_APPLICABLE", reason="Goal did not succeed")
        return out
    target = result.get("requested_goal")
    if not target or target.get("frame") != "map":
        out["reason"] = "NO_UUID_BOUND_MAP_GOAL"
        return out
    out["goal_map"] = [target["x"], target["y"], target["yaw"]]
    if not verified or transform_fixed is None:
        out["reason"] = "NO_VERIFIED_WORLD_TO_MAP"
        return out
    gt, why = interpolate_pose(truth_samples, result["sim_s"], max_gap)
    out["synchronization"] = why
    if gt is None:
        out["reason"] = why
        return out
    mapped = transform(gt, transform_fixed)
    delta = np.subtract(mapped[:2], out["goal_map"][:2])
    angle = wrap(mapped[2] - target["yaw"])
    out.update(
        accuracy_status="MEASURED",
        gt_world=list(gt),
        gt_map=list(mapped),
        dx_m=float(delta[0]),
        dy_m=float(delta[1]),
        position_error_m=float(np.linalg.norm(delta)),
        yaw_error_rad=angle,
        abs_yaw_error_rad=abs(angle),
        abs_yaw_error_deg=math.degrees(abs(angle)),
        reason="Geometry-survey alignment; registration uncertainty applies",
    )
    return out
