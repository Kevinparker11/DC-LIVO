#!/usr/bin/env python3
"""How does the sensor move in each 10 s of a Hilti ground-truth file? Per window: path length, net displacement, mean and peak speed, total rotation
angle, mean and peak angular speed (rotation between poses 0.5 s apart). Read together with the per-window table of traj_compare.py it shows whether
the stretches where the estimate goes wrong are fast turns, standing still, or plain walking.
usage: python3 gt_motion.py GT_imu.txt [window seconds=10] [baseline seconds=0.5]"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import score_hilti as S  # noqa: E402


def angle_between(q1, q2):
    """Rotation angle in rad between unit quaternions (x y z w), rows of q1 and q2."""
    d = np.abs(np.sum(q1 * q2, axis=1)).clip(0, 1)
    return 2 * np.arccos(d)


def windows(gt, win=10.0, base=0.5):
    t = gt[:, 0] - gt[0, 0]; p = gt[:, 1:4]; q = gt[:, 4:8] / np.linalg.norm(gt[:, 4:8], axis=1, keepdims=True)
    step = np.r_[0, np.linalg.norm(np.diff(p, axis=0), axis=1)]
    rot = np.r_[0, angle_between(q[:-1], q[1:])]
    j = np.searchsorted(t, t + base)                      # pose about `base` seconds later
    ok = j < len(t)
    ii = np.arange(len(t))[ok]; jj = j[ok]
    w_speed = np.zeros(len(t)); w_rate = np.zeros(len(t))
    w_speed[ii] = np.linalg.norm(p[jj] - p[ii], axis=1) / (t[jj] - t[ii]).clip(1e-6)
    w_rate[ii] = angle_between(q[ii], q[jj]) / (t[jj] - t[ii]).clip(1e-6)
    rows = []
    for a in np.arange(0, t[-1], win):
        m = (t >= a) & (t < a + win)
        if m.sum() < 2:
            continue
        k = np.where(m)[0]
        rows.append((a, step[k[1:]].sum(), np.linalg.norm(p[k[-1]] - p[k[0]]), w_speed[k].mean(), w_speed[k].max(),
                     np.degrees(rot[k[1:]].sum()), np.degrees(w_rate[k].mean()), np.degrees(w_rate[k].max())))
    return rows


if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    gt = S.read_tum(sys.argv[1])
    print("window  path  net   speed mean/peak (m/s)   turned (deg)   turn rate mean/peak (deg/s)")
    for a, path, net, vm, vx, tot, rm, rx in windows(gt, float(sys.argv[2]) if len(sys.argv) > 2 else 10.0, float(sys.argv[3]) if len(sys.argv) > 3 else 0.5):
        print("%4d s %5.1f %5.1f   %5.2f / %5.2f        %7.0f        %6.1f / %6.1f" % (a, path, net, vm, vx, tot, rm, rx))
