#!/usr/bin/env python3
"""Supplementary paired-effect and failure-mode analysis for E2/E3 (reads results only).

Outputs experiments/results/e2_paired_effects.csv and prints a summary used in Chapter 5.
"""
from __future__ import annotations

import csv
import os

import numpy as np

_ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
RES = os.path.join(_ROOT, "experiments", "results")
METHODS = ["M1", "M2", "M3", "M3-R0", "M3-SH"]
CLASSES = ["planar", "transition_90", "cluttered"]
PAIRS = [("M3", "M1"), ("M3", "M2"), ("M3", "M3-R0"), ("M3", "M3-SH")]
KEYS = ["peak_f_base_N", "peak_m_base_Nm", "min_w"]


def boot_ci(x: np.ndarray, n_boot: int = 10000, seed: int = 42):
    rng = np.random.default_rng(seed)
    idx = rng.integers(0, len(x), size=(n_boot, len(x)))
    med = np.median(x[idx], axis=1)
    return float(np.median(x)), float(np.percentile(med, 2.5)), float(np.percentile(med, 97.5))


def main() -> None:
    with open(os.path.join(RES, "e2_summary.csv"), encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    by = {m: {r["scenario_id"]: r for r in rows if r["method"] == m} for m in METHODS}
    scens = sorted(by["M3"])
    cls = {s: by["M3"][s]["scenario_class"] for s in scens}

    out = []
    for a, b in PAIRS:
        for key in KEYS:
            for scope in ["all"] + CLASSES:
                ss = [
                    s for s in scens
                    if (scope == "all" or cls[s] == scope)
                    and int(by[a][s]["success"]) == 1 and int(by[b][s]["success"]) == 1
                ]
                if not ss:
                    continue
                x = np.array([float(by[a][s][key]) for s in ss])
                y = np.array([float(by[b][s][key]) for s in ss])
                d = x - y
                med, lo, hi = boot_ci(d)
                rel = float(np.median(d / y) * 100.0)
                nz = int(np.sum(d != 0.0))
                out.append([a, b, key, scope, len(ss), nz, round(med, 4), round(lo, 4), round(hi, 4), round(rel, 2)])
    path = os.path.join(RES, "e2_paired_effects.csv")
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["a", "b", "metric", "scope", "n_pairs", "n_nonzero", "median_diff", "ci_lo", "ci_hi", "median_rel_pct"])
        w.writerows(out)
    for r in out:
        print(r)

    # Failure modes (success = feasible QP and docking within 1 mm / 0.5 deg and no collision)
    print("\nFAILURE MODES")
    for m in METHODS:
        coll = dock = other = 0
        det = []
        for s in scens:
            r = by[m][s]
            if int(r["success"]) == 1:
                continue
            c = float(r["min_d_min_mm"]) <= 0.0
            dk = float(r["max_pos_err_mm"]) > 1.0 or float(r["max_rot_err_deg"]) > 0.5
            if c and dk:
                coll += 1
            elif c:
                coll += 1
            elif dk:
                dock += 1
            else:
                other += 1
            det.append((s, "coll" if c else "", "dock" if dk else "", r["max_pos_err_mm"], r["max_rot_err_deg"], r["min_d_min_mm"]))
        print(m, "collision", coll, "docking", dock, "other(infeasible)", other)
        for t in det:
            print("   ", t)

    # E3 summary
    with open(os.path.join(RES, "e3_gazebo_validation.csv"), encoding="utf-8") as f:
        e3 = list(csv.DictReader(f))
    nf = np.array([float(r["nrms_force_pct"]) for r in e3])
    nm = np.array([float(r["nrms_moment_pct"]) for r in e3])
    print("\nE3 force: median %.2f mean %.2f min %.2f max %.2f; <=10: %d" % (np.median(nf), nf.mean(), nf.min(), nf.max(), int((nf <= 10).sum())))
    print("E3 moment: median %.2f mean %.2f min %.2f max %.2f; <=10: %d" % (np.median(nm), nm.mean(), nm.min(), nm.max(), int((nm <= 10).sum())))
    print("E3 both pass:", sum(int(r["pass"]) for r in e3))


if __name__ == "__main__":
    main()
