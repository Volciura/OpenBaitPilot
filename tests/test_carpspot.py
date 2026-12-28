"""Run from the repository root with python3 -B tests/test_carpspot.py."""
import json
from pathlib import Path
import random
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools" / "carpspot"))
import model


class CarpSpotTest(unittest.TestCase):
    def setUp(self):
        self.s = json.loads((ROOT / "tools/carpspot/example.json").read_text(encoding="utf-8"))
        self.a, self.b, self.c, self.d, self.e = self.s["points"]

    def a_result(self):
        return model.score(self.a, model.context(self.s))

    def test_spring(self):
        result = model.rank(self.s)
        self.assertEqual(result["order"], ["A", "B", "D", "C"])
        self.assertFalse(result["overlap"])
        self.assertAlmostEqual(result["target"], .205)
        self.assertAlmostEqual(self.a_result()["score"], 83.595762805)
        self.assertAlmostEqual(self.a_result()["support"], 91.921972825)

    def test_summer(self):
        self.s["day"] = 205
        self.s["water"]["c"] = 21
        self.s["weather"]["wind"]["air_c"] = 25
        self.assertIn("A", model.rank(self.s)["overlap"])
        self.s["water"]["c"] = 28
        self.s["weather"]["wind"]["air_c"] = 32
        self.assertEqual(model.rank(self.s)["order"][0], "B")
        self.assertLess(self.a_result()["terms"]["climate"], 5)

    def test_incomplete_channels_are_neutral(self):
        for key in ["bottom", "vegetation", "thermal", "bank"]:
            del self.a[key]
        for key in ["weather", "water"]:
            del self.s[key]
        p = self.a_result()
        for k in ["bottom", "vegetation", "climate"]:
            self.assertEqual(p["terms"][k], 5 if k == "climate" else 0)
            self.assertEqual(p["evidence"][k], 0)
        self.assertAlmostEqual(p["support"], .96 * (30 + .7 * 20))
        self.assertIn("A", model.rank(self.s)["overlap"])

    def test_equal_bottom_contrasts(self):
        before = self.a_result()["terms"]["bottom"]
        self.a["bottom"].update(center=.2, p10=.16, p90=.76)
        self.assertAlmostEqual(before, self.a_result()["terms"]["bottom"])
        self.a["bottom"].update(center=.95, p10=.92, p90=.98)
        self.assertEqual(self.a_result()["terms"]["bottom"], 0)
        self.a["bottom"]["quality"] = 0
        self.assertEqual(self.a_result()["terms"]["bottom"], 0)

    def test_demote_slope_and_dense_weeds(self):
        p = self.a_result()
        self.a["span_m"] = .9
        self.assertLess(self.a_result()["terms"]["relief"], p["terms"]["relief"])
        self.a["vegetation"]["core"] = .85
        self.assertIn("check_rig", self.a_result()["flags"])
        self.assertNotIn("A", model.rank(self.s)["order"])

    def test_wind_from_and_wind_towards(self):
        del self.a["thermal"]
        wind = self.s["weather"]["wind"]
        self.assertGreater(self.a_result()["terms"]["climate"], 5)
        wind["from_deg"] = 90
        self.assertEqual(self.a_result()["terms"]["climate"], 5)
        self.assertEqual(self.a_result()["evidence"]["climate"], 0)
        wind.update(from_deg=270, air_c=9)
        self.assertLess(self.a_result()["terms"]["climate"], 5)
        wind.update(persistence=0)
        self.assertEqual(self.a_result()["terms"]["climate"], 5)
        self.assertEqual(self.a_result()["evidence"]["climate"], 0)

    def test_weights_can_reverse_close_result(self):
        self.s["day"] = 245
        result = model.rank(self.s)
        self.assertEqual(result["order"][0], "B")
        self.assertIn("A", result["weight_sensitive"])
        self.assertIn("A", result["overlap"])

    def test_missing_bottom_never_adds_points(self):
        for spot in [self.a, self.c]:
            before = model.score(spot, model.context(self.s))
            del spot["bottom"], spot["vegetation"]
            after = model.score(spot, model.context(self.s))
            self.assertLessEqual(after["score"], before["score"])
            self.assertLess(after["support"], before["support"])

    def test_depth_extremes_not_clipped_to_percentiles(self):
        self.a["depth_m"] = self.s["depth_p10_m"]
        before = self.a_result()["terms"]["depth"]
        self.a["depth_m"] = .5
        self.assertLess(self.a_result()["terms"]["depth"], before)

    def test_temperature_does_not_double_count_wind(self):
        self.a["thermal"]["quality"] = 1
        expected = self.a_result()["terms"]["climate"]
        del self.s["weather"]
        self.assertEqual(expected, self.a_result()["terms"]["climate"])
        self.a["thermal"]["delta_c"] = .2
        self.assertEqual(self.a_result()["terms"]["climate"], 5)

    def test_stale_is_missing(self):
        for source in ("water", "weather"):
            self.s[source]["age_h"] = 6
        cached = self.a_result()
        del self.s["water"], self.s["weather"]
        self.assertEqual(cached, self.a_result())
        self.assertEqual(cached["evidence"]["climate"], 0)

    def test_sunlight_changes_cool_shallows_only_in_daytime(self):
        def target():
            return model.context(self.s)["target"]
        original = target()
        self.s["solar_deg"] = -5
        self.assertGreater(target(), original)
        dark = target()
        self.s["weather"]["cloud"] = 1
        self.assertEqual(target(), dark)

    def test_flat_bathymetry(self):
        self.s["depth_p90_m"] = self.s["depth_p10_m"]
        self.assertEqual(self.a_result()["evidence"]["depth"], 0)
        self.assertEqual(self.a_result()["terms"]["depth"], 0)

    def test_exclude_then_deduplicate(self):
        self.b.update(x_m=42.5, y_m=15)
        self.assertNotIn("B", model.rank(self.s)["order"])
        self.a["access"] = "blocked"
        self.assertEqual(model.rank(self.s)["order"][0], "B")
        self.b["coverage"] = .59
        self.c["access"] = "unknown"
        self.d["error_m"] = 2.1
        self.assertEqual(model.rank(self.s)["order"], [])

    def test_invalid_inputs(self):
        for key, value in (("coverage", 1.1), ("error_m", -1), ("depth_m", float("nan")),
                           ("ring_p10_m", 15), ("depth_q", True), ("id", "B")):
            with self.subTest(key=key):
                old = self.a[key]
                self.a[key] = value
                with self.assertRaises(ValueError):
                    model.rank(self.s)
                self.a[key] = old

    def test_bounds_and_decomposition(self):
        rng = random.Random(120)
        for _ in range(500):
            self.s.update(day=rng.randint(1, 366), solar_deg=rng.uniform(-90, 90))
            self.s["water"].update(c=rng.uniform(1, 36), age_h=rng.uniform(0, 7))
            self.a.update(coverage=rng.random(), depth_m=rng.uniform(1, 5))
            self.a["thermal"].update(delta_c=rng.uniform(-4, 4), quality=rng.random())
            self.a["bottom"]["quality"] = rng.random()
            p = self.a_result()
            self.assertTrue(-1e-10 <= p["low"] <= p["score"] <= p["high"] <= 100+1e-10)
            self.assertAlmostEqual(sum(p["terms"].values()), p["score"])
            self.assertAlmostEqual(p["high"] - p["low"], 100 - p["support"])


if __name__ == "__main__":
    unittest.main()
