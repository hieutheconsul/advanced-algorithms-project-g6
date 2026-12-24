import unittest

import pandas as pd

from analysis.rubric_wp1 import add_recorded_fields, comparison_tests, holm_adjust, quartiles, summarise


class RubricWP1Tests(unittest.TestCase):
    def test_quartiles_missing_is_not_zero(self):
        self.assertEqual(quartiles([None, float("nan")]),
                         dict.fromkeys(("median", "q1", "q3", "iqr"), "N/A"))
        q = quartiles([1, 2, 3, 4])
        self.assertEqual((q["median"], q["q1"], q["q3"], q["iqr"]),
                         (2.5, 1.75, 3.25, 1.5))


    def test_group_uses_equal_map_weight_not_run_weight(self):
        rows = []
        for name, lengths in (("B01", [1] * 5), ("B02", [9])):
            for length in lengths:
                rows.append(dict(group="rect_simple", method="prmstar", map=name, found=True,
                                 length=length, gap_pct=0, offline_ms=1, online_ms=1, total_ms=2,
                                 collision_checks=None, expanded=None, n_regions=None))
        out = summarise(pd.DataFrame(rows))
        group = out[out.level == "group"].iloc[0]
        self.assertEqual(group.length_median, 5)
        self.assertEqual((group.runs, group.maps), (6, 2))
        self.assertEqual(group.collision_checks_median, "N/A")


    def test_holm_and_all_tied_quality(self):
        self.assertEqual(holm_adjust([0.01, 0.04, 0.02]), [0.03, 0.04, 0.04])
        rows = []
        for map_name in ("B01", "B02", "B03"):
            for method in ("vg_hieu", "fpp_thu", "gcs", "prmstar"):
                rows.append(dict(map=map_name, method=method, gap_pct_tolerant=0.0,
                                 total_ms=1.0, found=True))
        out = comparison_tests(pd.DataFrame(rows))
        quality = out[out.family == "quality_gap_vs_vg"]
        self.assertTrue((quality.n_ties == 3).all())
        self.assertTrue((quality.p_holm == 1).all())
        self.assertFalse(quality.reject_0_05.any())

    def test_missing_gap_stays_missing_after_tolerance(self):
        frame = pd.DataFrame([{"gap_pct": float("nan")}, {"gap_pct": 1e-9}])
        runs = [{"metrics": {}, "peak_rss_bytes": 2**20}] * 2
        out = add_recorded_fields(frame, runs)
        self.assertTrue(pd.isna(out.gap_pct_tolerant.iloc[0]))
        self.assertEqual(out.gap_pct_tolerant.iloc[1], 0.0)


if __name__ == "__main__":
    unittest.main()
