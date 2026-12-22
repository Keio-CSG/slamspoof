#!/usr/bin/env python3
"""Mean and spread of the APE per SMVS bin next to Table I of the paper, and the verdict."""
import os
import sys
from pathlib import Path

import pandas as pd

BINS = ["-10000..-6000", "-6000..-3000", "-3000..-1000", "> -1000"]
PAPER = {  # Table I, APE [m]: HFR (noise) and injection
    ("kiss", "removal"): [0.191, 0.212, 0.264, 8.800],
    ("kiss", "static"): [0.623, 0.946, 7.732, 16.74],
    ("aloam", "removal"): [0.152, 0.154, 0.319, 2.608],
    ("aloam", "static"): [0.124, 0.089, 0.357, 4.094],
}


def main():
    files = [f for pat in os.environ.get("RUNS", "runs_kiss.csv,runs_aloam*.csv").split(",")
             for f in sorted(Path(os.environ["OUT"]).glob(pat))]
    if not files:
        print("[demo] RESULT: FAIL (no runs)")
        return 1
    runs = pd.concat([pd.read_csv(f) for f in files])
    ok = True
    for (algo, mode), paper in PAPER.items():
        cell = runs[(runs.algo == algo) & (runs["mode"] == mode)]
        if cell.empty:
            continue
        for b, name in enumerate(BINS):
            sel = cell[cell.bin == b]
            if len(sel):
                print(f"{algo:5s} {mode:7s} S {name:14s} APE {sel.ape_m.mean():7.3f} +- {sel.ape_m.std(ddof=0):.3f} m "
                      f"(n={len(sel)}, max {sel.ape_m.max():.3f}), paper {paper[b]:.3f} m")
        high, low = cell[cell.bin == 3].ape_m.mean(), cell[cell.bin < 3].ape_m.mean()
        trend = high > 1 and high > 2 * low  # False when the bin is empty (nan)
        close = paper[3] / 2 <= high <= paper[3] * 2
        ok = ok and trend and close
        print(f"{algo:5s} {mode:7s} S > -1000 {high:.3f} m, below {low:.3f} m: trend {'ok' if trend else 'NOT ok'}, "
              f"within a factor 2 of the paper: {'yes' if close else 'no'}")
    print(f"[demo] RESULT: {'PASS' if ok else 'FAIL'}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
