"""Timestamp alignment and relative trajectory error; no ROS dependency."""

import math
import numpy as np


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def interpolate(rows, times, max_gap=0.15):
    """Interpolate timestamped XY/yaw rows and return a valid-gap mask."""
    a = np.asarray(rows, dtype=float)
    if len(a) < 2 or not np.all(np.isfinite(a[:, :4])):
        raise ValueError("need finite pose samples")
    order = np.argsort(a[:, 0], kind="stable")
    a = a[order]
    if np.any(np.diff(a[:, 0]) <= 0):
        raise ValueError("timestamps must be unique and increasing")
    a[:, 3] = np.unwrap(a[:, 3])
    ix = np.searchsorted(a[:, 0], times, side="right")
    valid = (ix > 0) & (ix < len(a))
    lo = np.maximum(ix - 1, 0)
    hi = np.minimum(ix, len(a) - 1)
    valid &= a[hi, 0] - a[lo, 0] <= max_gap
    out = np.column_stack([np.interp(times, a[:, 0], a[:, j]) for j in (1, 2, 3)])
    return out, valid


def relative(pose, initial):
    """Express XY/yaw poses in a fixed initial frame without trajectory fitting."""
    dx = pose[:, 0] - initial[0]
    dy = pose[:, 1] - initial[1]
    c = math.cos(initial[2])
    s = math.sin(initial[2])
    return np.column_stack((c * dx + s * dy, -s * dx + c * dy, wrap(pose[:, 2] - initial[2])))


def evaluate(gt, wheel, ekf):
    """Compare wheel and EKF errors on one shared, valid GT time grid."""
    g = np.asarray(gt, dtype=float)
    w = np.asarray(wheel, dtype=float)
    e = np.asarray(ekf, dtype=float)
    if min(len(g), len(w), len(e)) < 2:
        raise ValueError("insufficient samples")
    start = max(g[0, 0], w[0, 0], e[0, 0])
    end = min(g[-1, 0], w[-1, 0], e[-1, 0])
    times = g[(g[:, 0] >= start) & (g[:, 0] < end), 0]
    if len(times) < 2:
        raise ValueError("no overlapping timestamps")
    gp, vg = interpolate(g, times)
    wp, vw = interpolate(w, times)
    ep, ve = interpolate(e, times)
    keep = vg & vw & ve
    times = times[keep]
    gp = gp[keep]
    wp = wp[keep]
    ep = ep[keep]
    if len(times) < 10:
        raise ValueError("fewer than 10 synchronized samples")
    # One initial SE(2) frame transform for world and one shared odom transform
    # for both estimates; this retains relative EKF-vs-wheel start offset.
    g0 = gp[0].copy()
    odom0 = wp[0].copy()
    gp = relative(gp, g0)
    wp = relative(wp, odom0)
    ep = relative(ep, odom0)
    ew = np.linalg.norm(wp[:, :2] - gp[:, :2], axis=1)
    ee = np.linalg.norm(ep[:, :2] - gp[:, :2], axis=1)
    yw = wrap(wp[:, 2] - gp[:, 2])
    ye = wrap(ep[:, 2] - gp[:, 2])
    distance = np.r_[0, np.cumsum(np.linalg.norm(np.diff(gp[:, :2], axis=0), axis=1))]
    matrix = np.column_stack((times, times - times[0], distance, gp, wp, ep, ew, ee, yw, ye))
    metrics = {
        "valid_samples": len(times),
        "wheel_position_rmse_m": float(np.sqrt(np.mean(ew**2))),
        "ekf_position_rmse_m": float(np.sqrt(np.mean(ee**2))),
        "wheel_yaw_rmse_rad": float(np.sqrt(np.mean(yw**2))),
        "ekf_yaw_rmse_rad": float(np.sqrt(np.mean(ye**2))),
        "wheel_position_max_m": float(ew.max()),
        "ekf_position_max_m": float(ee.max()),
        "wheel_yaw_max_rad": float(abs(yw).max()),
        "ekf_yaw_max_rad": float(abs(ye).max()),
    }
    return (
        matrix,
        metrics,
        {
            "gt_start_world": g0.tolist(),
            "shared_odom_start_from_wheel": odom0.tolist(),
            "max_interpolation_gap_s": 0.15,
        },
    )
