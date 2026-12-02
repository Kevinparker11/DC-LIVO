#!/usr/bin/env python3
"""Do the LiDAR messages of a bag arrive evenly? rosbag play publishes each message at its RECEIVE time in the bag, not at its header stamp. If the
driver or the recording delivered scans in bursts, two scans are published almost together, and A-LOAM's mapping (which keeps only one frame of a
queue) drops one of them, whatever the replay rate. Per 10 s window of the bag: number of scans, scans that arrived less than 30 ms after the
previous one, gaps above 170 ms, the largest gap between header stamps, and the mean and spread of (receive time - header stamp).
usage (inside the ROS container):  python3 bag_timing.py <bag> <pointcloud topic>"""
import sys

import numpy as np


def timing_table(recv, stamp, win=10.0, short=0.03, long_=0.17):
    recv = np.asarray(recv, float); stamp = np.asarray(stamp, float)
    t = recv - recv[0]
    rg = np.r_[np.nan, np.diff(recv)]; sg = np.r_[np.nan, np.diff(stamp)]
    lat = recv - stamp
    rows = []
    for a in np.arange(0, t[-1] + 1e-9, win):
        m = (t >= a) & (t < a + win)
        if m.sum() < 2:
            continue
        g = rg[m]; g = g[~np.isnan(g)]; s = sg[m]; s = s[~np.isnan(s)]
        rows.append((a, int(m.sum()), int((g < short).sum()), int((g > long_).sum()), float(s.max()) if len(s) else 0.0,
                     float(lat[m].mean()), float(lat[m].std())))
    return rows


if __name__ == "__main__":
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    import rosbag
    recv, stamp = [], []
    with rosbag.Bag(sys.argv[1]) as bag:
        for _, m, ts in bag.read_messages(topics=[sys.argv[2]]):
            recv.append(ts.to_sec()); stamp.append(m.header.stamp.to_sec())
    print("%d messages" % len(recv))
    print("window  scans  arrived <30 ms after previous  gaps >170 ms  largest stamp gap (s)  receive-stamp mean / spread (s)")
    for a, n, sh, lg, mx, lm, ls in timing_table(recv, stamp):
        print("%4d s %6d %18d %20d %16.3f %18.3f / %.3f" % (a, n, sh, lg, mx, lm, ls))
