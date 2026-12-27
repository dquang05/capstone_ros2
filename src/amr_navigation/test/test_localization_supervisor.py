"""Synthetic regression checks for the optional localization guard."""

import math
from types import SimpleNamespace

from amr_navigation.kidnapped_policy import Evidence, Policy
from amr_navigation.localization_supervisor import confident_pose, LossDetector, spin_clear


def test_loss_requires_sustained_disagreement():
    """Reject transient mismatches and gaps even for low covariance."""
    detector = LossDetector()
    origin = (0, 0, 0)
    for t in (0, 0.25, 0.5, 1.5, 1.75, 2, 2.25):
        assert not detector.lost(t, origin, 0.2, False)
    assert detector.lost(2.5, origin, 0.2, False)
    assert not detector.lost(2.75, origin, 0.8, True)


def test_spread_limits():
    """Check radial spread and strict angular limits."""
    c = [0.0] * 36
    c[0] = c[7] = 0.1**2
    c[35] = math.radians(9)**2
    assert confident_pose(c)
    c[7] = 0.19**2
    assert not confident_pose(c)
    c[7] = 0
    c[35] = math.radians(10)**2
    assert not confident_pose(c)


def test_clearance():
    """A close return must inhibit rotation."""
    s = SimpleNamespace(ranges=[1.0]*90, range_min=0.15, range_max=12.0,
                        angle_min=0.0, angle_increment=0.01)
    assert spin_clear(s, (0.252, 0, 0))
    s.ranges[0] = 0.2
    assert not spin_clear(s, (0.252, 0, 0))


def test_early_release_only_for_navigation():
    """Allow a stable candidate before half a turn without changing benchmark defaults."""
    auto = Policy(hold=1.0, min_turn=0.0)
    benchmark = Policy()
    for t in (0, 0.25, 0.5, 0.75, 1):
        e = Evidence(t, True, 0, 0, 0, True, 0.95, 0.8)
        action = auto.decide(t, 0.2, e, True)
        assert benchmark.decide(t, 0.2, e, True) == 'ROTATE'
    assert action == 'INTERNAL_CONVERGED'
