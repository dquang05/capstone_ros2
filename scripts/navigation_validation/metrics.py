"""Pure metrics: fixed SE(2) transforms and sampling-independent path comparison."""

import math
import numpy as np


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def transform(p, t):
    x, y, a = p
    tx, ty, th = t
    return (
        tx + math.cos(th) * x - math.sin(th) * y,
        ty + math.sin(th) * x + math.cos(th) * y,
        wrap(a + th),
    )


def alignment(world, mapped):
    th = wrap(mapped[2] - world[2])
    c, s = math.cos(th), math.sin(th)
    return (mapped[0] - c * world[0] + s * world[1], mapped[1] - s * world[0] - c * world[1], th)


def resample(p, step=0.05):
    p = np.asarray(p, dtype=float)
    if len(p) < 2:
        return p
    d = np.r_[0, np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))]
    keep = np.r_[True, np.diff(d) > 1e-9]
    d, p = d[keep], p[keep]
    if len(d) < 2:
        return p
    t = np.r_[np.arange(0, d[-1], step), d[-1]]
    return np.c_[np.interp(t, d, p[:, 0]), np.interp(t, d, p[:, 1])]


def path_change(old, new, step=0.05):
    old, new = resample(old, step), resample(new, step)
    if len(old) < 2 or len(new) < 2:
        return None
    if np.linalg.norm(old[-1] - new[-1]) > 0.3:
        return None  # different goal, not a detour
    # Remove old prefix already traversed by robot; compare the common remaining path.
    old = old[np.argmin(np.linalg.norm(old - new[0], axis=1)) :]
    if len(old) < 2:
        return None

    # Compute exact sampled nearest distances in bounded chunks rather than an N*M allocation.
    def nearest(a, b):
        best = []
        for start in range(0, len(a), 128):
            best.extend(
                np.linalg.norm(a[start : start + 128, None, :] - b[None, :, :], axis=2).min(axis=1)
            )
        return np.asarray(best)

    return float(max(np.percentile(nearest(old, new), 95), np.percentile(nearest(new, old), 95)))
