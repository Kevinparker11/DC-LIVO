#!/usr/bin/env python3
"""Score one fusion_node_v2 log on a Hilti 2022 sequence: the fused LiDAR pose is moved to the IMU frame with the LiDAR-IMU extrinsic and
scored like the official evaluator (score_hilti.py). Prints the 'full span of this run' line that run_fusion_study.sh parses (SCORER=hilti).

usage: python3 score_run_hilti.py --gt exp04_..._imu.txt --log switching_log_v2_TAG.csv --extrinsics hilti_extrinsics.yaml
           [--prefix fused_|aft_|v_] [--est-out est_imu.txt]
--extrinsics is the file written by make_hilti_config.py ('laser_to_imu' = T_imu_lidar). For --prefix v_ (VINS-Mono) the pose already is the IMU
and no extrinsic is applied."""
import argparse
import os
import sys

import numpy as np
import pandas as pd
import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import log_to_tum as LT  # noqa: E402
import score_hilti as S  # noqa: E402


def load_T_lidar_imu(path):
    T_il = np.array(yaml.safe_load(open(path).read().replace("%YAML 1.2", ""))["laser_to_imu"]["data"], float).reshape(4, 4)
    R = T_il[:3, :3]
    return np.block([[R.T, (-R.T @ T_il[:3, 3])[:, None]], [np.zeros((1, 3)), np.ones((1, 1))]])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--gt", required=True)
    ap.add_argument("--log", required=True)
    ap.add_argument("--extrinsics", required=True)
    ap.add_argument("--prefix", default="fused_", choices=["fused_", "aft_", "v_"])
    ap.add_argument("--est-out")
    ap.add_argument("--max-diff", type=float, default=2.0)
    a = ap.parse_args()
    T = np.eye(4) if a.prefix == "v_" else load_T_lidar_imu(a.extrinsics)
    est = LT.convert(pd.read_csv(a.log), a.prefix, T)
    if len(est) < 3:
        raise SystemExit("no usable %s poses in %s" % (a.prefix, a.log))
    if a.est_out:
        np.savetxt(a.est_out, est, fmt="%.9f")
    gt = S.read_tum(a.gt)
    r = S.score(est, gt, a.gt, a.max_diff)
    inside = gt[(gt[:, 0] >= est[0, 0]) & (gt[:, 0] <= est[-1, 0])]            # the part of the ground truth the estimate covers
    path = float(np.sum(np.linalg.norm(np.diff(inside[:, 1:4], axis=0), axis=1))) if len(inside) > 1 else 0.0
    print("%s: %d of %d reference poses matched within %.1f s, estimate spans %.0f s, tip offset applied: %s"
          % ("dense IMU-frame reference" if r["dense"] else "SPARSE reference (weak)", r["matched"], r["ref_points"], a.max_diff,
             r["est_span_s"], r["tip_offset"]))
    print("full span of this run: n= %d  GT path %6.1f m  RMSE = %.3f m   Max = %.3f m  (mean %.3f, median %.3f)"
          % (r["matched"], path, r["rmse"], r["max"], r["mean"], r["median"]))


if __name__ == "__main__":
    main()
