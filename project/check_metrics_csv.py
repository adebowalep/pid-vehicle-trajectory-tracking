#!/usr/bin/env python3
"""Fail if two controller_comparison.csv files differ (numbers compared with a small tolerance).
  python3 check_metrics_csv.py committed.csv recomputed.csv"""
import sys

import numpy as np
import pandas as pd

a, b = (pd.read_csv(p) for p in sys.argv[1:3])
if list(a.columns) != list(b.columns) or list(a["run"]) != list(b["run"]):
    sys.exit("CSV columns or runs differ")
bad = []
for col in a.columns:
    if a[col].dtype.kind in "fi" and b[col].dtype.kind in "fi":
        if not np.allclose(a[col], b[col], rtol=2e-3, atol=2e-4, equal_nan=True):
            bad.append(col)
    elif not a[col].fillna("").astype(str).equals(b[col].fillna("").astype(str)):
        bad.append(col)
if bad:
    sys.exit("metrics differ in columns: %s" % ", ".join(bad))
print("metrics CSV is reproducible (%d runs, %d columns)" % (len(a), len(a.columns)))
