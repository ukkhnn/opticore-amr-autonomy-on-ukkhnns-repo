import math
import unittest

from replay_localization import insert, interpolate, summarize


class StampAlignmentTests(unittest.TestCase):
    def test_prior_requires_delivered_bracket_or_recent_odometry(self):
        history = []
        insert(history, 1.03, (3., 0., 0.))
        self.assertIsNone(interpolate(history, 1.))
        insert(history, .99, (1., 0., 0.))
        self.assertAlmostEqual(interpolate(history, 1.)[0], 1.5)
        self.assertIsNone(interpolate(history, 1.05))
        self.assertEqual(interpolate(history, 1.05, max_lag=.05), (3., 0., 0.))
        self.assertIsNone(interpolate(history, 1.10, max_lag=.05))

    def test_orientation_interpolation_crosses_pi_via_shortest_arc(self):
        history = [(1., (0., 0., 3.1)), (2., (0., 0., -3.1))]
        self.assertAlmostEqual(interpolate(history, 1.5)[2], math.pi)

    def test_abstention_also_contributes_to_full_route_statistics(self):
        stats = summarize([dict(accepted=True, before=.5, after=.01, runtime_ms=1.),
                           dict(accepted=False, before=.8, after=.8, runtime_ms=1.)])
        self.assertEqual(stats["registered_or_amcl_position_error_m"]["max"], .8)
        self.assertEqual(stats["accepted_fix_position_error_m"]["max"], .01)
        self.assertEqual(stats["abstained"], 1)


if __name__ == "__main__":
    unittest.main()
