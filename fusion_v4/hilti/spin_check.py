#!/usr/bin/env python3
"""Which way does the LiDAR spin? A-LOAM's scan registration assumes the Velodyne convention: the azimuth atan2(y, x) of the points DEcreases
with time (clockwise seen from above). It uses that to tell where a scan starts and ends and to spread the motion distortion over it. A sensor that
spins the other way is not rejected, it is simply deskewed wrongly, so this is worth reading off the data before a run.
usage (inside the ROS container):  python3 spin_check.py <bag> <pointcloud topic> [n_scans=10] [time field=timestamp]
Per scan it fits azimuth against the per-point time field and prints the slope in rad/s (about 2*pi/0.1 = +-63 for a 10 Hz sensor)."""
import sys

import numpy as np


def spin_slope(x, y, t):
    """Slope of the unwrapped azimuth against time, in rad/s, and the total swing in rad."""
    o = np.argsort(t)
    az = np.unwrap(np.arctan2(y[o], x[o]))
    tt = t[o] - t[o][0]
    slope = float(np.polyfit(tt, az, 1)[0])
    return slope, float(az[-1] - az[0])


def verdict(slopes):
    s = np.asarray(slopes, float)
    if len(s) == 0:
        return "no scans"
    if np.all(s < 0):
        return "azimuth decreases with time (clockwise from above): same as a Velodyne, A-LOAM's assumption holds"
    if np.all(s > 0):
        return "azimuth INCREASES with time (counter-clockwise from above): opposite of A-LOAM's assumption; the scan start/end logic is mirrored"
    return "mixed signs: the time field is not usable for this check"


def slopes_from_bag(path, topic, n, tfield):
    import rosbag
    import sensor_msgs.point_cloud2 as pc2
    out = []
    with rosbag.Bag(path) as bag:
        for i, (_, m, _) in enumerate(bag.read_messages(topics=[topic])):
            if i >= n:
                break
            pts = np.array(list(pc2.read_points(m, field_names=("x", "y", tfield), skip_nans=True)), float)
            if len(pts) < 100:
                continue
            out.append(spin_slope(pts[:, 0], pts[:, 1], pts[:, 2]) + (float(pts[:, 2].max() - pts[:, 2].min()),))
    return out


if __name__ == "__main__":
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    r = slopes_from_bag(sys.argv[1], sys.argv[2], int(sys.argv[3]) if len(sys.argv) > 3 else 10,
                        sys.argv[4] if len(sys.argv) > 4 else "timestamp")
    for k, (s, sw, span) in enumerate(r):
        print("scan %2d: slope %+7.1f rad/s, azimuth swing %+6.2f rad, time field spans %.3f s" % (k, s, sw, span))
    print(verdict([s for s, _, _ in r]))
