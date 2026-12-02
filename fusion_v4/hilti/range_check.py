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


def static_mask(a, b, voxel=0.03):
    """Points of scan a that have a point of scan b in the same 3 cm cell or a neighbouring one: what stays where it is in the SENSOR frame between two scans."""
    def key(p):
        q = np.floor(p / voxel).astype(np.int64) + 1000
        return (q[:, 0] * 4096 + q[:, 1]) * 4096 + q[:, 2]
    kb = np.unique(key(b)); ka = np.floor(a / voxel).astype(np.int64) + 1000
    hit = np.zeros(len(a), bool)
    for dx in (-1, 0, 1):
        for dy in (-1, 0, 1):
            for dz in (-1, 0, 1):
                q = ka + np.array([dx, dy, dz])
                hit |= np.isin((q[:, 0] * 4096 + q[:, 1]) * 4096 + q[:, 2], kb)
    return hit


THRESH = [0.3, 0.5, 1.0, 1.5, 2.0, 3.0]


def static_table(pairs, far=5.0, moved_max=0.05):
    """pairs: list of (scan a, scan b) taken some time apart. Only pairs in which the sensor MOVED are used: if more than moved_max of the points beyond
    `far` metres (scene only) stay in place, the sensor was standing still and the pair says nothing, because then the whole scene stays put.
    For each range threshold T: share of all points beyond T, and the share of those that stay in place in the sensor frame. Sensor-fixed structure
    (housing, mount, operator, pole) stays; the scene moves when the sensor moves. Returns (rows, number of pairs used, number of pairs offered)."""
    acc = {T: [0, 0, 0] for T in THRESH}
    used = 0
    for a, b in pairs:
        r = np.linalg.norm(a, axis=1); m = static_mask(a, b)
        f = r >= far
        if f.sum() < 100 or m[f].mean() > moved_max:
            continue
        used += 1
        for T in THRESH:
            acc[T][0] += len(a); acc[T][1] += int((r >= T).sum()); acc[T][2] += int((m & (r >= T)).sum())
    return [(T, acc[T][1] / max(acc[T][0], 1), acc[T][2] / max(acc[T][1], 1)) for T in THRESH], used, len(pairs)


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
    # scans are `stride` messages apart (10 = 1 s); pairs 3 and 5 kept scans apart are used
    for lag in (3, 5):
        if len(scans) <= lag:
            continue
        rows, used, offered = static_table([(scans[k], scans[k + lag]) for k in range(0, len(scans) - lag, 2)])
        print("%d s apart, %d of %d scan pairs usable (sensor moved). Range beyond T: share of all points / share of those that stay put in the sensor frame:" % (lag * stride // 10, used, offered))
        print("   " + "   ".join("T=%.1f m: %.0f%% / %.1f%%" % (T, 100 * sh, 100 * stp) for T, sh, stp in rows))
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
