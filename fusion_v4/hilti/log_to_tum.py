#!/usr/bin/env python3
"""Turn one pose of a fusion_node_v2 log into a TUM file of the IMU frame, ready for score_hilti.py.

The Hilti ground truth is defined in the IMU frame. The fused pose and the A-LOAM pose (aft_) of our logs are poses of the LiDAR in the
A-LOAM start frame, so the pose of the IMU is T_world_imu = T_world_lidar @ T_lidar_imu. The VINS-Mono pose (v_) is already the IMU.
usage: python3 log_to_tum.py --log switching_log_v2_TAG.csv --prefix fused_|aft_|v_ [--T-lidar-imu 16 numbers, row-major] --out est.txt
Without --T-lidar-imu the identity is used (only correct for v_); the lever arm of a few cm barely changes an ATE of metres, but say so."""
import argparse

import numpy as np


def quat_to_R(q):
    x, y, z, w = q / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def R_to_quat(R):
    t = np.trace(R)
    if t > 0:
        s = 2 * np.sqrt(t + 1); w = s / 4; x = (R[2, 1] - R[1, 2]) / s; y = (R[0, 2] - R[2, 0]) / s; z = (R[1, 0] - R[0, 1]) / s
    else:
        i = int(np.argmax(np.diag(R))); j, k = (i + 1) % 3, (i + 2) % 3
        s = 2 * np.sqrt(1 + R[i, i] - R[j, j] - R[k, k]); q = np.zeros(4)
        q[i] = s / 4; q[j] = (R[j, i] + R[i, j]) / s; q[k] = (R[k, i] + R[i, k]) / s; w = (R[k, j] - R[j, k]) / s
        x, y, z = q[0], q[1], q[2]
    q = np.array([x, y, z, w]); return q / np.linalg.norm(q)


def convert(df, prefix, T_lidar_imu):
    import pandas as pd      # imported here so the pure-numpy helpers work in containers without pandas
    p = {"fused_": ("fused_x", "fused_y", "fused_z", "fused_qx", "fused_qy", "fused_qz", "fused_qw"),
         "aft_": ("aft_x", "aft_y", "aft_z", "aft_qx", "aft_qy", "aft_qz", "aft_qw"),
         "v_": ("v_px", "v_py", "v_pz", "v_qx", "v_qy", "v_qz", "v_qw")}[prefix]
    d = df[pd.to_numeric(df["time"], errors="coerce").notna()]
    t = d["time"].astype(float).values
    X = d[list(p)].astype(float).values
    out = []
    for ti, r in zip(t, X):
        if not np.isfinite(r).all() or np.abs(r[:3]).max() > 1e5:
            continue
        T = np.eye(4); T[:3, :3] = quat_to_R(r[3:7]); T[:3, 3] = r[:3]
        T = T @ T_lidar_imu
        out.append([ti, *T[:3, 3], *R_to_quat(T[:3, :3])])
    return np.array(out)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--log", required=True)
    ap.add_argument("--prefix", required=True, choices=["fused_", "aft_", "v_"])
    ap.add_argument("--T-lidar-imu", type=float, nargs=16, default=None)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    T = np.eye(4) if a.T_lidar_imu is None else np.array(a.T_lidar_imu).reshape(4, 4)
    import pandas as pd
    arr = convert(pd.read_csv(a.log), a.prefix, T)
    np.savetxt(a.out, arr, fmt="%.9f")
    print("wrote %d poses to %s" % (len(arr), a.out))
