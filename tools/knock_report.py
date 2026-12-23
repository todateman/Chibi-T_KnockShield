#!/usr/bin/env python3
"""ノック計測 CSV を、回転域 × 実点火角ごとに集計する（標準ライブラリだけで動く）。

  python3 tools/knock_report.py run1.csv run2.csv
  python3 tools/knock_report.py sweep.csv --base retard.csv --sigma 3.5
  python3 tools/knock_report.py sweep.csv --thr 1.8 --out summary.csv

しきい値は次のどちらかで決める。どちらも無ければ発生率は出さない。
  --base  ノックなしの運転（遅角側）の CSV。回転域ごとに 平均 + sigma × 標準偏差
  --thr   全回転域で共通の値
"""
import argparse
import csv
import math
import statistics
import sys

COLUMNS = ["seq", "ms", "rpm", "spark_btdc_deg", "dwell_us", "knock_adc", "ref_adc",
           "win_us", "ref_us", "ki", "flags"]
FLG_NOSPARK = 0x0001
FLG_SAT = 0x0040
# src/cycle_tracker.h の FLG_INVALID と同じ
FLG_INVALID = 0x0004 | 0x0010 | 0x0020 | 0x0080 | 0x0100 | 0x0400


def load(paths):
    """有効な燃焼だけを返す。戻り値: (行のリスト, 除外した数, 読めない行の数)"""
    rows, excluded, broken = [], 0, 0
    for path in paths:
        with open(path, encoding="utf-8", errors="replace", newline="") as f:
            for rec in csv.reader(f):
                if not rec or rec[0].startswith("#") or rec[0] == "seq":
                    continue
                if len(rec) != len(COLUMNS):
                    broken += 1
                    continue
                d = dict(zip(COLUMNS, rec))
                try:
                    flags = int(d["flags"], 16)
                    rpm, ki = int(d["rpm"]), float(d["ki"])
                    spark = float(d["spark_btdc_deg"]) if d["spark_btdc_deg"] else None
                except ValueError:
                    broken += 1
                    continue
                if flags & (FLG_INVALID | FLG_NOSPARK) or rpm <= 0 or spark is None:
                    excluded += 1
                    continue
                rows.append({"rpm": rpm, "spark": spark, "ki": ki, "sat": bool(flags & FLG_SAT)})
    return rows, excluded, broken


def band_of(rpm, width):
    return rpm // width * width


def spark_bin(spark, step):
    return math.floor(spark / step + 0.5) * step


def thresholds(base_rows, width, sigma, min_n):
    groups = {}
    for r in base_rows:
        groups.setdefault(band_of(r["rpm"], width), []).append(r["ki"])
    return {b: statistics.mean(v) + sigma * statistics.stdev(v)
            for b, v in groups.items() if len(v) >= max(2, min_n)}


def summarize(rows, width, step, thr):
    """thr: 回転域 → しきい値の関数（None = しきい値なし）"""
    groups = {}
    for r in rows:
        groups.setdefault((band_of(r["rpm"], width), spark_bin(r["spark"], step)), []).append(r)
    out = []
    for (band, spark), g in sorted(groups.items()):
        ki = sorted(r["ki"] for r in g)
        t = thr(band)
        out.append({
            "rpm_from": band, "rpm_to": band + width, "spark_btdc_deg": round(spark, 1),
            "n": len(ki), "ki_mean": statistics.mean(ki),
            "ki_sd": statistics.stdev(ki) if len(ki) > 1 else 0.0,
            "ki_p95": ki[min(len(ki) - 1, math.ceil(0.95 * len(ki)) - 1)], "ki_max": ki[-1],
            "thr": t, "knock_pct": None if t is None else 100 * sum(k > t for k in ki) / len(ki),
            "sat_pct": 100 * sum(r["sat"] for r in g) / len(ki)})
    return out


def main(argv=None):
    p = argparse.ArgumentParser(description="ノック強度を回転域 × 実点火角で集計する")
    p.add_argument("csv", nargs="+")
    p.add_argument("--base", nargs="+", help="ノックなしの運転の CSV")
    p.add_argument("--sigma", type=float, default=3.5)
    p.add_argument("--thr", type=float)
    p.add_argument("--band", type=int, default=500, help="回転域の幅 [rpm]")
    p.add_argument("--step", type=float, default=2.0, help="点火角の幅 [deg]")
    p.add_argument("--min-n", type=int, default=30, help="これより少ない区分に * を付ける")
    p.add_argument("--out", help="集計結果の CSV")
    a = p.parse_args(argv)
    if a.base and a.thr is not None:
        p.error("--base と --thr は同時に使えない")
    if a.band <= 0 or a.step <= 0:
        p.error("--band と --step は正の値にする")

    rows, excluded, broken = load(a.csv)
    thr = lambda band: a.thr
    if a.base:
        table = thresholds(load(a.base)[0], a.band, a.sigma, a.min_n)
        thr = table.get
    result = summarize(rows, a.band, a.step, thr)

    print(f"有効 {len(rows)} 燃焼 / 除外 {excluded} / 読めない行 {broken}")
    if not result:
        return 1
    print(f"{'rpm':>11} {'点火角':>6} {'n':>6} {'平均':>7} {'SD':>6} {'p95':>7} {'最大':>7} "
          f"{'しきい値':>8} {'発生率%':>7} {'飽和%':>6}")
    f = lambda v, w, d: f"{v:>{w}.{d}f}" if v is not None else f"{'-':>{w}}"
    for r in result:
        print(f"{r['rpm_from']:>5}-{r['rpm_to']:<5} {r['spark_btdc_deg']:>6.1f} "
              f"{r['n']:>5}{'*' if r['n'] < a.min_n else ' '} {r['ki_mean']:>7.3f} {r['ki_sd']:>6.3f} "
              f"{r['ki_p95']:>7.3f} {r['ki_max']:>7.3f} {f(r['thr'], 8, 3)} {f(r['knock_pct'], 7, 1)} "
              f"{r['sat_pct']:>6.1f}")
    if a.out:
        with open(a.out, "w", encoding="utf-8", newline="") as fp:
            w = csv.DictWriter(fp, fieldnames=list(result[0]))
            w.writeheader()
            w.writerows({k: (round(v, 4) if isinstance(v, float) else v) for k, v in r.items()}
                        for r in result)
    return 0


if __name__ == "__main__":
    sys.exit(main())
