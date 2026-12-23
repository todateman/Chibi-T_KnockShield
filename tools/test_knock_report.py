#!/usr/bin/env python3
"""knock_report.py の試験: python3 tools/test_knock_report.py"""
import os
import re
import tempfile
import unittest

import knock_report as kr

HEAD = "# Chibi-T_KnockShield 0.1.0\n" + ",".join(kr.COLUMNS) + "\n"


def read(path):
    here = os.path.dirname(os.path.abspath(__file__))
    with open(os.path.join(here, path), encoding="utf-8") as f:
        return f.read()


def write(lines):
    f = tempfile.NamedTemporaryFile("w", suffix=".csv", delete=False, encoding="utf-8")
    f.write(HEAD + "\n".join(lines) + "\n")
    f.close()
    return f.name


def row(rpm=2500, spark="25.0", ki=1.0, flags="0"):
    return f"1,2,{rpm},{spark},5000,3000,3000,2667,2667,{ki},{flags}"


class Test(unittest.TestCase):
    def test_excludes_invalid(self):
        p = write([row(), row(flags="4"), row(flags="10"), row(spark="", flags="1"),
                   row(flags="200"), row(flags="40"), "1,2,3", row(rpm="x")])
        rows, ex, br = kr.load([p])
        self.assertEqual((len(rows), ex, br), (3, 3, 2))
        self.assertEqual(sum(r["sat"] for r in rows), 1)
        os.unlink(p)

    def test_bins(self):
        self.assertEqual(kr.band_of(2999, 500), 2500)
        self.assertEqual([kr.spark_bin(s, 2) for s in (24.9, 25.0, 26.9, -0.5)], [24, 26, 26, 0])

    def test_threshold_and_rate(self):
        base = [{"rpm": 2600, "spark": 15, "ki": k, "sat": False} for k in [0.9, 1.0, 1.1] * 20]
        t = kr.thresholds(base, 500, 3, 30)
        self.assertAlmostEqual(t[2500], 1.0 + 3 * 0.0823, places=3)
        rows = [{"rpm": 2600, "spark": 25, "ki": k, "sat": False} for k in [1.0] * 9 + [2.0]]
        s = kr.summarize(rows, 500, 2, t.get)
        self.assertAlmostEqual(s[0]["knock_pct"], 10)
        self.assertIsNone(kr.summarize([dict(rows[0], rpm=4000)], 500, 2, t.get)[0]["knock_pct"])

    def test_flags_match_firmware(self):
        src = read("../src/cycle_tracker.h")
        v = {m[0]: int(m[1], 16) for m in re.findall(r"(FLG_\w+)\s*=\s*(0x[0-9a-fA-F]+)", src)}
        expr = re.search(r"FLG_INVALID =\s*([^;]+);", src)[1]
        self.assertEqual(sum(v[n] for n in re.findall(r"FLG_\w+", expr)), kr.FLG_INVALID)
        self.assertEqual((v["FLG_NOSPARK"], v["FLG_SAT"]), (kr.FLG_NOSPARK, kr.FLG_SAT))

    def test_columns_match_firmware(self):
        src = read("../src/main.cpp")
        self.assertIn('putLine("' + ",".join(kr.COLUMNS) + '")', src)

    def test_main(self):
        base = write([row(ki=k) for k in (0.9, 1.0, 1.1) * 15])
        sweep = write([row(spark="27.0", ki=1.0)] * 30 + [row(spark="27.0", ki=3.0)] * 10)
        out = sweep + ".out"
        self.assertEqual(kr.main([sweep, "--base", base, "--out", out]), 0)
        self.assertIn(",25.0,", read(out))
        for p in (base, sweep, out):
            os.unlink(p)


if __name__ == "__main__":
    unittest.main()
