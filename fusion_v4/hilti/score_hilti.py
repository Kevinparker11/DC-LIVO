#!/usr/bin/env python3
"""Score a trajectory on the Hilti SLAM Challenge 2022 the way the official evaluator does (evaluation-2022/evaluation.py of
Hilti-Research/hilti-slam-challenge-2022), without evo. On synthetic data it gives the same RMSE and maximum as the official script (crosscheck_official.py).

Steps, as in the official script:
  1. The estimate is the pose of the IMU frame in the world, TUM format (t x y z qx qy qz qw).
  2. A reference file whose name ends in "imu.txt" is a dense trajectory of the IMU frame (identity offset). Any other reference file holds
     surveyed points of the pole tip, so the estimate is moved to the tip: T_imu_tip = translation (0.059, -0.00855, 0.1964), no rotation.
  3. Each reference stamp is matched to the nearest estimate stamp within 2 s (evo's associate_trajectories, max_diff = 2).
  4. One rigid alignment (Umeyama, no scale) of the matched estimate positions to the reference positions.
  5. ATE: RMSE, mean, median, max of the position error over the matched pairs.

"dense" means more than 100 reference poses, as in the official script. Sparse references (6 to 22 surveyed points) give a weak
number: report them separately and never next to full-span ATE of dense sequences.

usage: python3 score_hilti.py --est est_tum.txt --gt groundtruth.txt [--max-diff 2.0] [--json]
"""
import argparse
import json
import sys

import numpy as np

T_TIP = np.array([0.059, -0.00855, 0.1964])


def read_tum(path):
    rows = []
    with open(path) as f:
        for ln in f:
            ln = ln.strip()
            if not ln or ln.startswith("#"):
                continue
            v = ln.split()
            rows.append([float(x) for x in v[:8]])
    a = np.array(rows, float)
    if a.ndim != 2 or a.shape[1] < 8:
        raise SystemExit("%s: expected 8 columns t x y z qx qy qz qw" % path)
    return a


def quat_to_R(q):
    """q = (x, y, z, w) rows -> (n,3,3)."""
    q = q / np.linalg.norm(q, axis=1, keepdims=True)
    x, y, z, w = q.T
    R = np.empty((len(q), 3, 3))
    R[:, 0, 0] = 1 - 2 * (y * y + z * z); R[:, 0, 1] = 2 * (x * y - z * w); R[:, 0, 2] = 2 * (x * z + y * w)
    R[:, 1, 0] = 2 * (x * y + z * w); R[:, 1, 1] = 1 - 2 * (x * x + z * z); R[:, 1, 2] = 2 * (y * z - x * w)
    R[:, 2, 0] = 2 * (x * z - y * w); R[:, 2, 1] = 2 * (y * z + x * w); R[:, 2, 2] = 1 - 2 * (x * x + y * y)
    return R


def umeyama_rigid(src, dst):
    """Rotation R and translation t with dst ~ R src + t (no scale)."""
    mu_s, mu_d = src.mean(0), dst.mean(0)
    S = (dst - mu_d).T @ (src - mu_s) / len(src)
    U, _, Vt = np.linalg.svd(S)
    D = np.eye(3)
    if np.linalg.det(U) * np.linalg.det(Vt) < 0:
        D[2, 2] = -1
    R = U @ D @ Vt
    return R, mu_d - R @ mu_s


def match_nearest(ref_t, est_t, max_diff):
    """For each reference stamp the index of the nearest estimate stamp, kept if within max_diff (est_t sorted)."""
    i = np.clip(np.searchsorted(est_t, ref_t), 1, len(est_t) - 1)
    left, right = est_t[i - 1], est_t[i]
    j = np.where(np.abs(ref_t - left) <= np.abs(right - ref_t), i - 1, i)
    ok = np.abs(est_t[j] - ref_t) <= max_diff
    return np.nonzero(ok)[0], j[ok]


def score(est, ref, ref_name, max_diff=2.0):
    est = est[np.argsort(est[:, 0])]
    dense_file = ref_name.lower().endswith("imu.txt")
    pos = est[:, 1:4].copy()
    if not dense_file:
        pos = pos + np.einsum("nij,j->ni", quat_to_R(est[:, 4:8]), T_TIP)
    ri, ei = match_nearest(ref[:, 0], est[:, 0], max_diff)
    if len(ri) < 3:
        raise SystemExit("only %d reference points matched an estimate within %.1f s (check the clocks)" % (len(ri), max_diff))
    P, Q = pos[ei], ref[ri, 1:4]
    R, t = umeyama_rigid(P, Q)
    err = np.linalg.norm(Q - (P @ R.T + t), axis=1)
    return dict(rmse=float(np.sqrt(np.mean(err ** 2))), mean=float(err.mean()), median=float(np.median(err)), max=float(err.max()),
                matched=int(len(ri)), ref_points=int(len(ref)), dense=bool(len(ref) > 100), tip_offset=not dense_file,
                est_span_s=float(est[-1, 0] - est[0, 0]))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--est", required=True)
    ap.add_argument("--gt", required=True)
    ap.add_argument("--max-diff", type=float, default=2.0)
    ap.add_argument("--json", action="store_true")
    a = ap.parse_args()
    r = score(read_tum(a.est), read_tum(a.gt), a.gt, a.max_diff)
    if a.json:
        print(json.dumps(r))
    else:
        kind = "dense (IMU frame)" if r["dense"] else "SPARSE (pole-tip points, weak)"
        print("%s: %d of %d reference points matched; RMSE %.3f m  max %.3f m  mean %.3f  median %.3f; estimate spans %.0f s"
              % (kind, r["matched"], r["ref_points"], r["rmse"], r["max"], r["mean"], r["median"], r["est_span_s"]))


if __name__ == "__main__":
    sys.exit(main())
