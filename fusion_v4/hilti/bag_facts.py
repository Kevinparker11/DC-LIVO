#!/usr/bin/env python3
"""Print what the Hilti bag really contains, so no frame name, field or size is guessed. Read-only.
usage (inside a ROS container):  python3 bag_facts.py <bag>
For the LiDAR, IMU and every camera: topic, frame_id, first stamp against the bag time, and the cloud fields or the image size and encoding."""
import sys

import rosbag

TOPICS = ["/hesai/pandar", "/alphasense/imu"] + ["/alphasense/cam%d/image_raw" % i for i in range(5)]
seen = {}
with rosbag.Bag(sys.argv[1]) as bag:
    for topic, m, t in bag.read_messages(topics=TOPICS):
        if topic in seen:
            if len(seen) == len(TOPICS):
                break
            continue
        seen[topic] = 1
        h = m.header
        line = "%-30s frame_id=%-18s header %.3f  bag %.3f  diff %+.3f s" % (topic, h.frame_id, h.stamp.to_sec(), t.to_sec(), h.stamp.to_sec() - t.to_sec())
        if hasattr(m, "fields"):
            line += "\n    cloud %dx%d point_step %d fields: %s" % (m.height, m.width, m.point_step, ", ".join("%s(%d)" % (f.name, f.datatype) for f in m.fields))
        elif hasattr(m, "encoding"):
            line += "\n    image %dx%d %s" % (m.width, m.height, m.encoding)
        else:
            line += "\n    imu orientation_cov[0]=%s  first acc z %.3f" % (m.orientation_covariance[0], m.linear_acceleration.z)
        print(line)
