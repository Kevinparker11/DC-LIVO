#!/usr/bin/env python3
"""Find the vertical-angle layout of a spinning LiDAR from its own points, to set A-LOAM's vertical_angle_min / vertical_angle_step
(see aloam_32line_layout.patch). Do not trust a data sheet: look at the data.
usage (inside the ROS container):  python3 angle_check.py <bag> <pointcloud topic> [n_scans=30]
It prints the distinct line angles it found, the spacing, how many lines, and the two numbers to put in the launch file."""
import sys

import numpy as np


def suggest(angles_deg, bin_deg=0.05, min_share=0.2):
    """angles_deg: vertical angles of many points. Returns (lines, min, step, regular)."""
    a = np.asarray(angles_deg, float)
    a = a[np.isfinite(a)]
    h, e = np.histogram(a, bins=np.arange(a.min() - bin_deg, a.max() + 2 * bin_deg, bin_deg))
    c = (e[:-1] + e[1:]) / 2
    keep = h > min_share * np.median(h[h > 0])
    peaks = []                      # merge neighbouring bins into one line
    for ci, k in zip(c, keep):
        if not k:
            continue
        if peaks and ci - peaks[-1][-1] <= 1.5 * bin_deg:
            peaks[-1].append(ci)
        else:
            peaks.append([ci])
    lines = np.array([np.mean(p) for p in peaks])
    if len(lines) < 2:
        return lines, float(lines[0]) if len(lines) else float("nan"), float("nan"), False
    d = np.diff(lines)
    step = float(np.median(d))
    regular = bool(np.all(np.abs(d - step) < 0.25 * step))
    return lines, float(lines[0]), step, regular


def angles_from_bag(path, topic, n):
    import rosbag
    import sensor_msgs.point_cloud2 as pc2
    out = []
    with rosbag.Bag(path) as bag:
        for i, (_, m, _) in enumerate(bag.read_messages(topics=[topic])):
            if i >= n:
                break
            pts = np.array(list(pc2.read_points(m, field_names=("x", "y", "z"), skip_nans=True)))
            r = np.hypot(pts[:, 0], pts[:, 1])
            out.append(np.degrees(np.arctan2(pts[:, 2], r)))
    return np.concatenate(out)


if __name__ == "__main__":
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    ang = angles_from_bag(sys.argv[1], sys.argv[2], int(sys.argv[3]) if len(sys.argv) > 3 else 30)
    lines, amin, step, regular = suggest(ang)
    print("found %d lines; angles (deg): %s" % (len(lines), np.round(lines, 2).tolist()))
    print("spacing %.3f deg, %s" % (step, "regular" if regular else "NOT regular: do not use the two-number layout"))
    print('launch file:  <param name="scan_line" value="%d"/>  <param name="vertical_angle_min" value="%.3f"/>  '
          '<param name="vertical_angle_step" value="%.3f"/>' % (len(lines), amin, step))
    if len(lines) != 32:
        print("WARNING: A-LOAM's 32-line mode needs exactly 32 lines (found %d)." % len(lines))
