#!/usr/bin/env python3
"""Read one run of run_fusion_study.sh and say what the VINS-Mono and A-LOAM streams did: mode timeline, VINS step sizes, A-LOAM path, and the lines of
the VINS-Mono and feature-tracker logs that explain a VO_FAIL.
usage: python3 smoke_diag.py <run folder, e.g. ~/runs_hilti_exp04> <tag, e.g. F26_run1>   (the smoke test writes to the same folder)"""
import glob
import os
import re
import sys

import numpy as np
import pandas as pd

d = os.path.expanduser(sys.argv[1]) if len(sys.argv) > 1 else "."
tag = sys.argv[2] if len(sys.argv) > 2 else "F26_run1"
log = os.path.join(d, "switching_log_v2_%s.csv" % tag)
if not os.path.exists(log):
    print("not found:", log)
    print("logs under %s:" % d, sorted(glob.glob(os.path.join(d, "**", "switching_log_v2_*.csv"), recursive=True)))
    sys.exit(1)
L = pd.read_csv(log)
L["t"] = L["time"] - L["time"].iloc[0]
v = L[["v_px", "v_py", "v_pz"]].astype(float).values
L["vstep"] = np.r_[np.nan, np.linalg.norm(np.diff(v, axis=0), axis=1)]
print("rows %d, spans %.1f s" % (len(L), L["t"].iloc[-1]))
print("mode changes:")
print(L[L["mode"] != L["mode"].shift()][["t", "mode", "vstep"]].head(25).to_string())
print("VINS rows %d, first at t = %.1f s" % (L["v_px"].notna().sum(), L.loc[L["v_px"].notna(), "t"].min()))
ok = L["vstep"].notna()
print("VINS step between rows: median %.3f m, max %.2f m, above 1 m on %d of %d rows" % (np.nanmedian(L["vstep"]), np.nanmax(L["vstep"]), (L["vstep"] > 1).sum(), ok.sum()))
a = L[["aft_x", "aft_y", "aft_z"]].astype(float).values
print("A-LOAM path %.1f m, end point %s" % (np.nansum(np.linalg.norm(np.diff(a, axis=0), axis=1)), np.round(a[-1], 1)))
print("VINS path %.1f m, end point %s" % (np.nansum(L["vstep"]), np.round(v[-1], 1)))
print(L.loc[L["t"].between(0, 70), ["t", "mode", "v_px", "v_py", "v_pz", "vstep"]].iloc[::12].to_string())
for name in ("vins", "ft"):
    f = os.path.join(d, "%s_%s.out" % (name, tag))
    if not os.path.exists(f):
        print("(no %s)" % f)
        continue
    txt = open(f, errors="replace").read().splitlines()
    pat = re.compile(r"failure|restart|big |not enough|init|reboot|too|nan", re.I)
    hits = [l for l in txt if pat.search(l)]
    print("--- %s: %d lines, %d matching; counts: failure detection %d" % (os.path.basename(f), len(txt), len(hits),
          sum("failure detection" in l.lower() for l in txt)))
    for l in hits[:8]:
        print("   ", l[:200])
    print("   last lines:")
    for l in txt[-4:]:
        print("   ", l[:200])
