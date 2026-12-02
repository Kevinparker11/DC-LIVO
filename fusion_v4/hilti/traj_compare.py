#!/usr/bin/env python3
"""Why is an ATE what it is? One run log against the dense Hilti ground truth, several views of the same error:
  * rigid ATE as the official script (what score_run_hilti.py prints) and the same with a free scale (Sim3): a scale far from 1 means a scale error
  * path length of the estimate and of the ground truth over the same stretch
  * a clock scan: the estimate shifted in time by -2 ... +2 s; a clear minimum away from 0 means a clock offset between bag and ground truth
  * a mirror test: the estimate reflected in x, y or z before the rigid fit; a much lower error would mean a handedness mistake in a frame
  * error per 10 s window after the rigid fit: a slow rise is drift, a jump is a failure at that time
usage: python3 traj_compare.py --gt GT_imu.txt --log switching_log_v2_TAG.csv --extrinsics hilti_extrinsics.yaml [--prefix fused_|aft_|v_]"""
import argparse
import os
import sys

import numpy as np
import pandas as pd

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import log_to_tum as LT  # noqa: E402
import score_hilti as S  # noqa: E402
import score_run_hilti as SR  # noqa: E402


def umeyama_sim3(src, dst):
    mu_s, mu_d = src.mean(0), dst.mean(0)
    X, Y = src - mu_s, dst - mu_d
    U, D, Vt = np.linalg.svd(Y.T @ X / len(src))
    W = np.eye(3)
    if np.linalg.det(U) * np.linalg.det(Vt) < 0:
        W[2, 2] = -1
    R = U @ W @ Vt
    s = np.trace(np.diag(D) @ W) / (X ** 2).sum(1).mean()
    return s, R, mu_d - s * R @ mu_s


def pairs(est, gt, shift=0.0, max_diff=0.2):
    e = est.copy(); e[:, 0] = e[:, 0] + shift
    ri, ei = S.match_nearest(gt[:, 0], e[:, 0], max_diff)
    return gt[ri], e[ei]


def rigid_err(P, Q):
    R, t = S.umeyama_rigid(P, Q)
    return np.linalg.norm(Q - (P @ R.T + t), axis=1)


def analyse(est, gt):
    est = est[np.argsort(est[:, 0])]
    out = {}
    g, e = pairs(est, gt, 0.0, 2.0)
    P, Q = e[:, 1:4], g[:, 1:4]
    err = rigid_err(P, Q)
    out["rigid_rmse"] = float(np.sqrt(np.mean(err ** 2))); out["n"] = len(P)
    s, R, t = umeyama_sim3(P, Q)
    out["scale"] = float(s); out["sim3_rmse"] = float(np.sqrt(np.mean(np.linalg.norm(Q - (s * P @ R.T + t), axis=1) ** 2)))
    out["path_est"] = float(np.sum(np.linalg.norm(np.diff(P, axis=0), axis=1))); out["path_gt"] = float(np.sum(np.linalg.norm(np.diff(Q, axis=0), axis=1)))
    scan = []
    for sh in np.arange(-2.0, 2.01, 0.25):
        g2, e2 = pairs(est, gt, sh, 0.2)
        if len(g2) >= 20:
            scan.append((float(sh), float(np.sqrt(np.mean(rigid_err(e2[:, 1:4], g2[:, 1:4]) ** 2))), len(g2)))
    out["clock_scan"] = scan
    mir = {}
    for k, name in enumerate("xyz"):
        F = np.eye(3); F[k, k] = -1
        mir[name] = float(np.sqrt(np.mean(rigid_err(P @ F, Q) ** 2)))
    out["mirror_rmse"] = mir
    tt = g[:, 0] - g[0, 0]
    win = []
    for k in range(int(tt[-1] // 10) + 1):
        m = (tt >= 10 * k) & (tt < 10 * k + 10)
        if m.sum() > 3:
            win.append((10 * k, float(np.sqrt(np.mean(err[m] ** 2))), float(np.linalg.norm(Q[m][-1] - Q[m][0])), float(np.linalg.norm(P[m][-1] - P[m][0]))))
    out["windows"] = win
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--gt", required=True); ap.add_argument("--log", required=True); ap.add_argument("--extrinsics", required=True)
    ap.add_argument("--prefix", default="fused_", choices=["fused_", "aft_", "v_"])
    a = ap.parse_args()
    T = np.eye(4) if a.prefix == "v_" else SR.load_T_lidar_imu(a.extrinsics)
    est = LT.convert(pd.read_csv(a.log), a.prefix, T)
    r = analyse(est, S.read_tum(a.gt))
    print("%s: %d matched; rigid RMSE %.2f m; with free scale %.2f m (scale %.3f)" % (a.prefix, r["n"], r["rigid_rmse"], r["sim3_rmse"], r["scale"]))
    print("  path over the same stretch: estimate %.1f m, ground truth %.1f m (ratio %.2f)" % (r["path_est"], r["path_gt"], r["path_est"] / max(r["path_gt"], 1e-9)))
    print("  clock scan (shift of the estimate in s: rigid RMSE): " + "  ".join("%+.2f:%.2f" % (s, e) for s, e, _ in r["clock_scan"]))
    print("  mirror test, RMSE after reflecting x / y / z: " + " / ".join("%.2f" % r["mirror_rmse"][k] for k in "xyz"))
    print("  per 10 s window (start s, RMSE m, GT displacement m, estimate displacement m):")
    for w in r["windows"]:
        print("    %3d s  %5.2f  %5.2f  %5.2f" % w)


if __name__ == "__main__":
    main()
