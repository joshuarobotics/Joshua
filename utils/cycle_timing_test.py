import math
import unittest

from utils.cycle_timing import cycle_report


class CycleTimingTest(unittest.TestCase):
    def test_early_and_late_starts_and_deadline_boundary(self):
        result = cycle_report(10, [(8, 2), (11, 10), (30, 12)])
        self.assertEqual(result["samples"], 3)
        self.assertEqual(result["duration_us"], {"mean": 8, "p99": 12, "max": 12})
        self.assertEqual(
            result["absolute_start_jitter_us"], {"mean": 23 / 3, "p99": 20, "max": 20}
        )
        self.assertEqual(result["missed_deadlines"], 2)
        self.assertEqual(result["skipped_periods"], 2)

    def test_nearest_rank_excludes_one_outlier_in_a_hundred(self):
        samples = [(1000 + i, i) for i in range(100, 0, -1)]
        result = cycle_report(1000, samples)
        for key in ("duration_us", "absolute_start_jitter_us"):
            self.assertEqual(result[key]["p99"], 99)
            self.assertEqual(result[key]["max"], 100)

    def test_first_duration_counts_without_an_interval(self):
        first = cycle_report(10, [(None, 12)])
        self.assertEqual(first["missed_deadlines"], 1)
        self.assertEqual(first["duration_us"]["max"], 12)
        self.assertIsNone(first["absolute_start_jitter_us"])
        result = cycle_report(10, [(None, 12), (13, 2)])
        self.assertEqual(result["samples"], 2)
        self.assertEqual(result["absolute_start_jitter_us"]["mean"], 3)
        self.assertEqual(result["skipped_periods"], 0)
        with self.assertRaises(ValueError):
            cycle_report(10, [(10, 1), (None, 2)])

    def test_invalid_measurements_cannot_look_like_success(self):
        for samples in ([], [(0, 1)], [(1, -1)], [(math.inf, 1)], [(1, math.nan)]):
            with self.assertRaises(ValueError):
                cycle_report(10, samples)
        with self.assertRaises(ValueError):
            cycle_report(0, [(1, 1)])


if __name__ == "__main__":
    unittest.main()
