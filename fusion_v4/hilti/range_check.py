#!/usr/bin/env python3
"""Does the LiDAR see the person or the pole? Points very close to a handheld sensor (the operator, the stick, the housing) move with the sensor, so a
scan matcher that uses them is pulled toward "no motion". This only LOOKS at the data: it lists how many points lie at which range, and for the close
ones in which direction (azimuth sectors of 30 deg, x forward of the LiDAR frame) and how steady that is from scan to scan. It changes nothing.
usage (inside the ROS container):  python3 range_check.py <bag> <pointcloud topic> [n_scans=40] [stride=10]"""
import sys

import numpy as np

EDGES = [0, 0.3, 0.5, 1.0, 1.5, 2.0, 3.0, 5.0, 10.0, 1e9]


def summarise(scans, close=2.0):
    """scans: list of (n,3) arrays. Returns per-range-bin share and, for points closer than `close`, the azimuth-sector share per scan."""
    rng_share = np.zeros(len(EDGES) - 1); tot = 0
    sect = []
    for p in scans:
        r = np.linalg.norm(p, axis=1)
        h, _ = np.histogram(r, bins=EDGES); rng_share += h; tot += len(r)
        m = r < close
        az = np.degrees(np.arctan2(p[m, 1], p[m, 0])) % 360
        hs, _ = np.histogram(az, bins=np.arange(0, 361, 30))
        sect.append(hs / max(len(r), 1))
    return rng_share / max(tot, 1), np.array(sect)


def main():
    import rosbag
    import sensor_msgs.point_cloud2 as pc2
    bag, topic = sys.argv[1], sys.argv[2]
    n = int(sys.argv[3]) if len(sys.argv) > 3 else 40
    stride = int(sys.argv[4]) if len(sys.argv) > 4 else 10
    scans = []
    with rosbag.Bag(bag) as b:
        for i, (_, m, _) in enumerate(b.read_messages(topics=[topic])):
            if i % stride:
                continue
            p = np.array(list(pc2.read_points(m, field_names=("x", "y", "z"), skip_nans=True)), float)
            scans.append(p)
            if len(scans) >= n:
                break
    share, sect = summarise(scans)
    print("%d scans (every %dth message), %d points per scan on average" % (len(scans), stride, np.mean([len(s) for s in scans])))
    print("share of points by range (m): " + "  ".join("%g-%g: %.1f%%" % (EDGES[k], EDGES[k + 1], 100 * share[k]) for k in range(len(share))))
    print("points closer than 2 m, share of ALL points per 30-degree azimuth sector (mean over scans, and in how many scans the sector holds more than 0.5%):")
    for k in range(12):
        print("   %3d-%3d deg: mean %.2f%%   in %d of %d scans above 0.5%%" % (30 * k, 30 * k + 30, 100 * sect[:, k].mean(), (sect[:, k] > 0.005).sum(), len(sect)))


if __name__ == "__main__":
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    main()
