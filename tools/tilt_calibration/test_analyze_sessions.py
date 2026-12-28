"""Tests for analyze_sessions.py. Standard library only:

    python -m unittest discover -s tools/tilt_calibration -p "test_*.py"
"""

import io
import json
import os
import random
import tempfile
import unittest
from contextlib import redirect_stdout, redirect_stderr

import analyze_sessions as a


def rec(boot, index, roll, pitch, uptime=None, roll_sd=0.3, pitch_sd=0.25):
    r = {"boot_id": boot, "index": index, "roll_deg_mean": roll, "pitch_deg_mean": pitch,
         "roll_deg_std": roll_sd, "pitch_deg_std": pitch_sd, "samples": 1200, "duration_s": 60.0}
    if uptime is not None:
        r["uptime_s"] = uptime
    return r


def synth(boot_offsets, per_boot=4, noise=0.03, seed=1):
    rng = random.Random(seed)
    out = []
    for b, (roll_o, pitch_o) in enumerate(boot_offsets):
        for i in range(per_boot):
            out.append(rec("boot%02d" % b, i + 1, roll_o + rng.gauss(0, noise), pitch_o + rng.gauss(0, noise),
                           uptime=120.0 + 70.0 * i))
    return out


class OneWayTest(unittest.TestCase):
    def test_known_decomposition(self):
        s = a.one_way([[1.0, 1.2], [2.0, 2.2]])
        self.assertEqual(s["k"], 2)
        self.assertEqual(s["n"], 4)
        self.assertAlmostEqual(s["grand_mean"], 1.6)
        # within: each group var 0.02 -> pooled sd sqrt(0.02)
        self.assertAlmostEqual(s["within_sd"], 0.02 ** 0.5)
        # msb = 2*(0.5^2)*2/1 = 1.0 ; msw = 0.02 ; n0 = 2 -> sigma_b^2 = 0.49
        self.assertAlmostEqual(s["between_sd"], 0.7)
        self.assertAlmostEqual(s["f"], 50.0)

    def test_between_sd_never_negative(self):
        s = a.one_way([[0.0, 1.0], [0.5, 0.5]])
        self.assertEqual(s["between_sd"], 0.0)

    def test_single_boot_has_no_between(self):
        s = a.one_way([[1.0, 1.1, 0.9]])
        self.assertIsNone(s["between_sd"])
        self.assertIsNotNone(s["within_sd"])


class ClassifyTest(unittest.TestCase):
    def test_per_boot(self):
        recs = synth([(0.9, 0.0), (-0.4, 0.05), (1.8, -0.02), (0.2, 0.0), (1.1, 0.03)])
        res = a.analyse(recs)
        self.assertEqual(res["axes"]["roll"]["verdict"], "per_boot")
        self.assertEqual(res["axes"]["pitch"]["verdict"], "stable")

    def test_stable(self):
        recs = synth([(0.89, 0.0)] * 5)
        res = a.analyse(recs)
        self.assertEqual(res["axes"]["roll"]["verdict"], "stable")
        self.assertAlmostEqual(res["axes"]["roll"]["suggested_offset_deg"], 0.89, delta=0.03)
        self.assertIn("level", res["axes"]["roll"]["suggested_from"])

    def test_within_boot(self):
        recs = synth([(0.9, 0.0)] * 4, noise=0.5, seed=3)
        res = a.analyse(recs)
        self.assertEqual(res["axes"]["roll"]["verdict"], "within_boot")

    def test_insufficient(self):
        recs = [rec("only", 1, 0.9, 0.0)]
        res = a.analyse(recs)
        self.assertEqual(res["axes"]["roll"]["verdict"], "insufficient")


class RotationAndReferenceTest(unittest.TestCase):
    def _labelled(self):
        # Robot offset +0.9 roll; the floor tilts +0.5 roll at orientation 0, so -0.5 at 180.
        recs = [rec("b1", 1, 1.4, 0.1), rec("b1", 2, 1.42, 0.1), rec("b1", 3, 0.4, -0.1), rec("b1", 4, 0.38, -0.1)]
        labels = {("b1", 1): {"orientation_deg": 0.0, "ref_roll_deg": 0.5, "ref_pitch_deg": None, "note": ""},
                  ("b1", 2): {"orientation_deg": 360.0, "ref_roll_deg": None, "ref_pitch_deg": None, "note": ""},
                  ("b1", 3): {"orientation_deg": 180.0, "ref_roll_deg": -0.5, "ref_pitch_deg": None, "note": ""},
                  ("b1", 4): {"orientation_deg": -180.0, "ref_roll_deg": None, "ref_pitch_deg": None, "note": ""}}
        self.assertEqual(a.apply_labels(recs, labels), [])
        return recs

    def test_rotation_decomposition(self):
        recs = self._labelled()
        pairs = a.rotation_pairs(a.group_by_boot(recs), "roll")
        self.assertEqual(len(pairs), 1)
        self.assertAlmostEqual(pairs[0]["offset"], 0.9, places=6)
        self.assertAlmostEqual(pairs[0]["floor"], 0.51, places=6)
        self.assertEqual(pairs[0]["n0"], 2)
        self.assertEqual(pairs[0]["n180"], 2)

    def test_reference_wins_over_rotation(self):
        recs = self._labelled()
        res = a.analyse(recs)
        roll = res["axes"]["roll"]
        self.assertAlmostEqual(roll["suggested_offset_deg"], 0.9, places=6)
        self.assertIn("reference", roll["suggested_from"])
        # pitch has no reference: the 0/180 pairs give the offset (0.1 and -0.1 average to 0)
        self.assertAlmostEqual(res["axes"]["pitch"]["suggested_offset_deg"], 0.0, places=6)
        self.assertIn("0/180", res["axes"]["pitch"]["suggested_from"])

    def test_label_prefix_matching(self):
        recs = [rec("0f3c9a1e-aaaa", 1, 1.0, 0.0), rec("7b2d-bbbb", 1, 1.0, 0.0)]
        labels = {("0f3c", 1): {"orientation_deg": 0.0, "ref_roll_deg": None, "ref_pitch_deg": None, "note": "x"},
                  ("zz", 1): {"orientation_deg": 0.0, "ref_roll_deg": None, "ref_pitch_deg": None, "note": ""},
                  ("7b2d-bbbb", 9): {"orientation_deg": 0.0, "ref_roll_deg": None, "ref_pitch_deg": None, "note": ""}}
        unmatched = a.apply_labels(recs, labels)
        self.assertEqual(recs[0]["label"]["note"], "x")
        self.assertEqual(len(unmatched), 2)


class DriftTest(unittest.TestCase):
    def test_uptime_slope(self):
        # +0.5 degree per hour within each boot, different boot offsets must not leak into the slope.
        recs = []
        for b, base in enumerate((0.0, 3.0)):
            for i in range(4):
                t = 600.0 * i
                recs.append(rec("b%d" % b, i + 1, base + 0.5 * t / 3600.0, 0.0, uptime=t))
        s = a.uptime_slope(a.group_by_boot(recs), "roll")
        self.assertAlmostEqual(s["deg_per_hour"], 0.5, places=6)
        self.assertEqual(s["sessions"], 8)


class FileIoTest(unittest.TestCase):
    def test_end_to_end(self):
        recs = synth([(0.9, 0.0), (-0.4, 0.05), (1.8, -0.02)])
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "tilt_sessions.jsonl")
            with open(path, "w", encoding="utf-8") as f:
                for r in recs:
                    f.write(json.dumps(r) + "\n")
                f.write("not json\n\n")
                f.write(json.dumps({"boot_id": "x"}) + "\n")
            labels = os.path.join(d, "labels.csv")
            with open(labels, "w", encoding="utf-8", newline="") as f:
                f.write("boot_id,session,orientation_deg,ref_roll_deg,ref_pitch_deg,note\n")
                f.write("# comment rows are skipped,,,,,\n")
                f.write("boot00,1,0,,,first\n")
            out, err = io.StringIO(), io.StringIO()
            with redirect_stdout(out), redirect_stderr(err):
                code = a.main([path, "--labels", labels])
            self.assertEqual(code, 0)
            self.assertIn("verdict: per_boot", out.getvalue())
            self.assertIn("not JSON", err.getvalue())
            self.assertIn("missing index", err.getvalue())
            out = io.StringIO()
            with redirect_stdout(out), redirect_stderr(io.StringIO()):
                a.main([path, "--json"])
            parsed = json.loads(out.getvalue())
            self.assertEqual(parsed["boots"], 3)

    def test_empty_file(self):
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "empty.jsonl")
            open(path, "w").close()
            with redirect_stderr(io.StringIO()):
                self.assertEqual(a.main([path]), 1)


if __name__ == "__main__":
    unittest.main()
