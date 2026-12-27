"""Robot-only evidence and bounded recovery policy. This module has no GT input."""

from dataclasses import dataclass
import math

import numpy as np
from scipy.ndimage import distance_transform_edt


def wrap(a):
    """Normalize a heading in radians."""
    return math.atan2(math.sin(a), math.cos(a))


def particle_metrics(particles, estimate):
    """Measure particle concentration around the estimated pose."""
    a = np.asarray(particles, dtype=float)
    if (
        len(a) < 2
        or a.shape[1] != 4
        or not np.all(np.isfinite(a))
        or np.any(a[:, 3] < 0)
        or a[:, 3].sum() <= 0
    ):
        return None
    w = a[:, 3] / a[:, 3].sum()
    dx = a[:, :2] - estimate[:2]
    dyaw = np.array([wrap(v - estimate[2]) for v in a[:, 2]])
    return {
        'count': len(a),
        'ess': float(1 / np.sum(w * w)),
        'hypothesis_mass': float(
            w[(np.linalg.norm(dx, axis=1) <= 0.5) & (abs(dyaw) <= math.radians(15))].sum()
        ),
    }


class ScanMap:
    """Endpoint agreement diagnostic, not AMCL's likelihood or information entropy."""

    def __init__(self, grid, width, height, resolution, origin):
        self.width = width
        self.height = height
        self.res = resolution
        self.origin = origin
        self.grid = np.array(grid).reshape(height, width)
        self.distance = distance_transform_edt(self.grid < 65) * resolution
        if not np.any(self.grid >= 65):
            raise ValueError('Map has no occupied cells')

    def evaluate(self, ranges, angles, min_range, max_range, map_laser):
        r = np.asarray(ranges)
        a = np.asarray(angles)
        good = np.isfinite(r) & (r >= min_range) & (r < max_range)
        r, a = r[good][::3], a[good][::3]
        if len(r) < 20:
            return None
        x = map_laser[0] + r * np.cos(a + map_laser[2])
        y = map_laser[1] + r * np.sin(a + map_laser[2])
        tx, ty, th = self.origin
        dx = x - tx
        dy = y - ty
        u = np.floor((np.cos(th) * dx + np.sin(th) * dy) / self.res).astype(int)
        v = np.floor((-np.sin(th) * dx + np.cos(th) * dy) / self.res).astype(int)
        inside = (u >= 0) & (v >= 0) & (u < self.width) & (v < self.height)
        dist = np.full(len(r), np.inf)
        known = np.zeros(len(r), dtype=bool)
        known[inside] = self.grid[v[inside], u[inside]] >= 0
        usable = inside & known
        dist[usable] = self.distance[v[usable], u[usable]]
        # Unknown/outside rays count as nonmatches, not silently discarded.
        return {
            'rays': len(r),
            'known_fraction': float(usable.mean()),
            'match_fraction': float((dist <= 0.20).mean()),
            'median_distance_m': float(np.median(dist)),
        }


@dataclass(frozen=True)
class Evidence:
    """A scan-timestamped observation; map-to-odom pose uses metres and radians."""

    stamp: float
    coherent: bool
    map_x: float
    map_y: float
    map_yaw: float
    covariance_ok: bool
    mass: float
    match: float


class Policy:
    """Bounded, event-triggered reseeding with candidate preservation; robot evidence only."""

    def __init__(self, hold=5.0, attempt_turn=2 * math.pi, max_turn=4 * math.pi,
                 timeout=120.0, min_turn=math.pi):
        self.min_turn = min_turn
        self.hold = hold
        self.attempt_turn = attempt_turn
        self.max_turn = max_turn
        self.timeout = timeout
        self.start = None
        self.last_now = None
        self.attempt = 1
        self.start_turn = 0.0
        self.history = []
        self.last_stamp = None
        self.attempt_started = None
        self.bad_since = None
        self.progress_stamp = None
        self.best_quality = 0.0
        self.holding_since = None
        self.last_hold_end = -float('inf')
        self.reason = 'initial'
        self.candidate_span = 2.0
        self.candidate_timeout = 8.0
        self.reseed_cooldown = 20.0
        self.stall_span = 8.0

    def reset_evidence(self):
        self.history = []
        self.holding_since = None

    def stable(self):
        """Check map-to-odom drift across the retained robot-evidence window."""
        if not self.history:
            return False
        base = self.history[0]
        return max(
            math.hypot(v.map_x - base.map_x, v.map_y - base.map_y) for v in self.history
        ) <= 0.10 and max(
            abs(wrap(v.map_yaw - base.map_yaw)) for v in self.history
        ) <= math.radians(
            5
        )

    def reseed(self, now, total_turn, reason):
        self.reason = reason
        if self.attempt >= 2:
            return 'ASSISTANCE'
        self.attempt += 1
        self.start_turn = total_turn
        self.attempt_started = now
        self.reset_evidence()
        self.last_stamp = None
        self.bad_since = None
        self.progress_stamp = now
        self.best_quality = 0.0
        return 'RESEED'

    def decide(self, now, total_turn, evidence, safe):
        """Choose a bounded recovery state without consulting ground truth."""
        if self.start is None:
            self.start = now
            self.attempt_started = now
            self.progress_stamp = now
        if now < self.start or self.last_now is not None and now < self.last_now:
            self.reason = 'clock reset'
            return 'ABORT_CLOCK'
        self.last_now = now
        if now - self.start >= self.timeout or total_turn >= self.max_turn:
            self.reason = 'hard time/rotation limit'
            return 'ASSISTANCE'
        fresh = (
            evidence is not None
            and -0.1 <= now - evidence.stamp <= 1.5
            and evidence.coherent
            and all(
                math.isfinite(v)
                for v in (
                    evidence.map_x,
                    evidence.map_y,
                    evidence.map_yaw,
                    evidence.mass,
                    evidence.match,
                )
            )
        )
        if not safe:
            self.reset_evidence()
            self.bad_since = None
            self.progress_stamp = now
            self.reason = 'unsafe/stale sensor observation; do not spend reseed on sensor loss'
            return 'WAIT_SCAN'
        if not fresh:
            self.reset_evidence()
            self.bad_since = None
            self.progress_stamp = now
            self.reason = 'rotate for missing localization evidence'
            return 'ROTATE'
        good = evidence.covariance_ok and evidence.mass >= 0.90 and evidence.match >= 0.70
        if evidence.stamp != self.last_stamp:
            self.last_stamp = evidence.stamp
            quality = min(evidence.mass, evidence.match) + (
                0.10 if evidence.covariance_ok else 0.0
            )
            if quality >= self.best_quality + 0.08:
                self.best_quality = quality
                self.progress_stamp = now
                self.bad_since = None
            if good:
                self.bad_since = None
                self.history.append(evidence)
                self.history = [
                    v for v in self.history if evidence.stamp - v.stamp <= self.hold + 1.0
                ]
                if not self.stable():
                    self.history = [evidence]
            else:
                self.history = []
                if self.bad_since is None:
                    self.bad_since = now
        span = self.history[-1].stamp - self.history[0].stamp if self.history else 0.0
        observed_turn = total_turn - self.start_turn
        if (
            len(self.history) >= 5
            and span >= self.hold
            and observed_turn >= self.min_turn
            and self.stable()
        ):
            self.reason = 'combined evidence sustained'
            return 'INTERNAL_CONVERGED'
        if self.holding_since is not None:
            if not good and self.bad_since is not None and now - self.bad_since >= 1.5:
                self.holding_since = None
                self.last_hold_end = now
                self.reason = 'candidate degraded; resume observations'
                return 'ROTATE'
            if now - self.holding_since >= self.candidate_timeout:
                self.holding_since = None
                self.last_hold_end = now
                self.reason = 'candidate observation timeout'
                return 'ROTATE'
            self.reason = 'preserve promising hypothesis with stationary scan updates'
            return 'HOLD_CANDIDATE'
        if (
            good
            and span >= self.candidate_span
            and observed_turn >= self.min_turn
            and now - self.last_hold_end >= 5.0
        ):
            self.holding_since = now
            self.reason = 'promising stable candidate, pause before it is lost'
            return 'HOLD_CANDIDATE'
        elapsed = now - self.attempt_started
        degraded = (
            self.bad_since is not None
            and now - self.bad_since >= self.stall_span
            and now - self.progress_stamp >= self.stall_span
        )
        if elapsed >= self.reseed_cooldown and observed_turn >= math.pi / 2 and degraded:
            return self.reseed(
                now, total_turn, 'persistent poor fit/confidence without material progress'
            )
        # A full turn alone never destroys a currently promising mode.
        if (
            observed_turn >= self.attempt_turn
            and not good
            and self.bad_since is not None
            and now - self.bad_since >= 3.0
            and elapsed >= self.reseed_cooldown
        ):
            return self.reseed(
                now, total_turn, 'full-view budget with sustained degraded evidence'
            )
        self.reason = 'continue gathering directional observations'
        return 'ROTATE'
