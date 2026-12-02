#!/usr/bin/env python3
"""Does the LiDAR-IMU extrinsic agree with gravity in the bag? A still accelerometer reads +g along the direction that points UP. Over the first
seconds of a bag the mean reading therefore gives 'up' in the IMU frame; the LiDAR z axis written in the IMU frame (third column of the rotation in
lidar_calibration.yaml) should point the same way for an upright spinning sensor. The 'gravity' entry of the calibration file belongs to the
calibration recording and is not used here.
usage (inside the ROS container, python3 with rosbag):  python3 gravity_check.py <bag> <lidar_calibration.yaml> [imu topic] [seconds=3]
The motion over the first seconds is not checked: if the pole is moving at the start the mean is rough, the angle below tells how rough."""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))


def up_in_imu(acc):
    m = np.asarray(acc, float).mean(axis=0)
    return m / np.linalg.norm(m), float(np.linalg.norm(m))


def lidar_up_agreement(up, R_imu_lidar):
    """Angle in degrees between the IMU 'up' direction and the LiDAR z axis written in the IMU frame."""
    z = np.asarray(R_imu_lidar)[:, 2]
    return float(np.degrees(np.arccos(np.clip(up @ z, -1, 1))))


def read_acc(path, topic, secs):
    import rosbag
    out, t0 = [], None
    with rosbag.Bag(path) as bag:
        for _, m, ts in bag.read_messages(topics=[topic]):
            t0 = ts.to_sec() if t0 is None else t0
            if ts.to_sec() - t0 > secs:
                break
            out.append([m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z])
    return np.array(out)


if __name__ == "__main__":
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    import make_hilti_config as MC
    acc = read_acc(sys.argv[1], sys.argv[3] if len(sys.argv) > 3 else "/alphasense/imu", float(sys.argv[4]) if len(sys.argv) > 4 else 3.0)
    up, g = up_in_imu(acc)
    T = MC.read_lidar_extrinsic(sys.argv[2])
    ang = lidar_up_agreement(up, T[:3, :3])
    print("%d IMU samples; mean |a| = %.2f m/s^2; up in the IMU frame = %s" % (len(acc), g, np.round(up, 3)))
    print("LiDAR z axis in the IMU frame = %s; angle to up = %.1f deg" % (np.round(T[:3, 2], 3), ang))
    if ang < 20:
        print("LiDAR z points up: the extrinsic and gravity agree")
    elif ang > 160:
        print("LiDAR z points DOWN in the world: the extrinsic is probably read the wrong way round (or the sensor hangs upside down); do not run")
    else:
        print("LiDAR z is tilted %.0f deg from up: possible for a tilted mount, but show this output before any run" % ang)
