"""Regression checks for bounded recovery decisions using synthetic robot evidence."""

import unittest
import math
import numpy as np
from kidnapped_policy import Policy, Evidence, ScanMap, particle_metrics


class PolicyTests(unittest.TestCase):
    def ev(self, t, match=0.9, mass=0.99, x=0):
        return Evidence(t, True, x, 0, 0, True, mass, match)

    def test_convergence_requires_combined_evidence_and_motion(self):
        p = Policy()
        out = None
        for t in np.arange(0, 6, 0.5):
            out = p.decide(float(t), math.pi + 0.1, self.ev(float(t)), True)
        self.assertEqual(out, "INTERNAL_CONVERGED")
        p = Policy()
        for t in np.arange(0, 6, 0.5):
            out = p.decide(float(t), 0, self.ev(float(t)), True)
        self.assertEqual(out, "ROTATE")

    def test_wrong_scan_cannot_converge(self):
        p = Policy()
        for t in range(10):
            self.assertEqual(p.decide(t, math.pi, self.ev(t, match=0.2), True), "ROTATE")

    def test_particle_multimodal_not_converged(self):
        p = Policy()
        for t in range(10):
            self.assertEqual(p.decide(t, math.pi, self.ev(t, mass=0.5), True), "ROTATE")

    def test_bad_scan_stops_and_resets_hold(self):
        p = Policy()
        p.decide(0, math.pi, self.ev(0), True)
        self.assertEqual(p.decide(1, math.pi, None, False), "WAIT_SCAN")
        self.assertFalse(p.history)

    def test_one_reseed_and_bounded_assistance(self):
        p = Policy()
        decisions = []
        for t in range(21):
            decisions.append(p.decide(t, t * 0.12, self.ev(t, match=0.2), True))
        self.assertEqual(decisions[-1], "RESEED")
        self.assertEqual(p.attempt, 2)
        self.assertEqual(p.decide(60, 4 * math.pi, self.ev(60, match=0.2), True), "ASSISTANCE")

    def test_timeout_and_clock_reset(self):
        p = Policy()
        p.decide(10, 0, None, True)
        self.assertEqual(p.decide(130, 0, None, False), "ASSISTANCE")
        self.assertEqual(p.decide(9, 0, None, False), "ABORT_CLOCK")

    def test_stale_evidence_not_repeated_votes(self):
        p = Policy()
        for t in range(6):
            self.assertNotEqual(p.decide(t, math.pi, self.ev(0), True), "INTERNAL_CONVERGED")

    def test_particle_weights_and_ess(self):
        m = particle_metrics([(0, 0, 0, 0.5), (10, 0, 0, 0.5)], (0, 0, 0))
        self.assertAlmostEqual(m["hypothesis_mass"], 0.5)
        self.assertAlmostEqual(m["ess"], 2)
        self.assertIsNone(particle_metrics([(0, 0, 0, 0), (0, 0, 0, 0)], (0, 0, 0)))

    def test_endpoint_score_counts_unknown_and_outside(self):
        a = np.zeros((100, 100), dtype=int)
        a[:, 50] = 100
        m = ScanMap(a.ravel(), 100, 100, 0.05, (0, 0, 0))
        out = m.evaluate([2.5] * 60, [0] * 60, 0.1, 12, (0, 2.5, 0))
        self.assertEqual(out["match_fraction"], 1)
        out = m.evaluate([10.0] * 60, [0] * 60, 0.1, 12, (0, 2.5, 0))
        self.assertEqual(out["match_fraction"], 0)

    def test_covariance_alone_not_converged(self):
        p = Policy()
        for t in range(10):
            self.assertNotEqual(
                p.decide(t, math.pi, Evidence(t, True, 0, 0, 0, True, 0.2, 0.2), True),
                "INTERNAL_CONVERGED",
            )

    def test_full_turn_does_not_destroy_good_candidate(self):
        p = Policy()
        p.decide(0, 0, self.ev(0), True)
        for t in [30.0, 30.5, 31.0, 31.5, 32.0]:
            out = p.decide(t, 2 * math.pi, self.ev(t), True)
        self.assertEqual(out, "HOLD_CANDIDATE")
        self.assertEqual(p.attempt, 1)

    def test_missing_scan_never_triggers_reseed(self):
        p = Policy()
        p.decide(0, 0, None, False)
        self.assertEqual(p.decide(40, 2 * math.pi, None, False), "WAIT_SCAN")
        self.assertEqual(p.attempt, 1)

    def test_candidate_degrades_then_resumes(self):
        p = Policy()
        for t in [0.0, 0.5, 1.0, 1.5, 2.0]:
            out = p.decide(t, math.pi + 0.1, self.ev(t), True)
        self.assertEqual(out, "HOLD_CANDIDATE")
        for t in [2.5, 3.0, 3.5, 4.0]:
            out = p.decide(t, math.pi + 0.1, self.ev(t, match=0.2), True)
        self.assertEqual(out, "ROTATE")
        self.assertEqual(p.attempt, 1)

    def test_improving_fit_defers_reseed(self):
        p = Policy()
        for t in range(21):
            out = p.decide(t, t * 0.12, self.ev(t, match=0.2 if t < 18 else 0.45), True)
        self.assertEqual(out, "ROTATE")
        self.assertEqual(p.attempt, 1)

    def test_pose_switch_resets_candidate_history(self):
        p = Policy()
        for t in [0.0, 0.5, 1.0, 1.5, 2.0]:
            p.decide(t, math.pi + 0.1, self.ev(t), True)
        self.assertEqual(p.decide(2.5, math.pi + 0.1, self.ev(2.5, x=2.0), True), "HOLD_CANDIDATE")
        self.assertEqual(len(p.history), 1)
        self.assertNotEqual(
            p.decide(3.0, math.pi + 0.1, self.ev(3.0, x=2.0), True), "INTERNAL_CONVERGED"
        )

    def test_stationary_stale_cloud_can_resume_safe_rotation(self):
        p = Policy()
        p.decide(0, 0, self.ev(0), True)
        self.assertEqual(p.decide(5, math.pi, self.ev(0), True), "ROTATE")
        self.assertEqual(p.attempt, 1)

    def test_clock_rollback_above_start_is_detected(self):
        p = Policy()
        p.decide(10, 0, self.ev(10), True)
        p.decide(20, 1, self.ev(20), True)
        self.assertEqual(p.decide(19, 1, self.ev(19), True), "ABORT_CLOCK")


if __name__ == "__main__":
    unittest.main()
