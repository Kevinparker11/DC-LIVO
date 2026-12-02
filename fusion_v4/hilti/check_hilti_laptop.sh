#!/bin/bash
# Read-only check on the laptop before any Hilti run: free space, drive, bag topics, ground truth, tools. Changes nothing.
#   BAG=/path/to/exp04_....bag  GTF=/path/to/groundtruth.txt  ./check_hilti_laptop.sh
BAG=${BAG:-}; GTF=${GTF:-}; ok(){ echo "  OK   $*"; }; bad(){ echo "  MISS $*"; }
echo "== disk"; df -h / | tail -1
D=$(ls -d /media/$USER/*/laptop_bags 2>/dev/null | head -1); [ -n "$D" ] && mountpoint -q "$(dirname "$D")" && { ok "drive $D"; df -h "$D" | tail -1; } || bad "drive not mounted"
echo "== containers"; for c in switchslam_gpu_v2 vinsmono_test; do docker ps -a --format '{{.Names}}' | grep -qx $c && ok $c || bad $c; done
echo "== bag"
if [ -f "$BAG" ]; then
  docker exec switchslam_gpu_v2 bash -lc "source /opt/ros/noetic/setup.bash; rosbag info '$BAG'" 2>/dev/null | grep -E "duration|size|topics|PointCloud2|Imu|Image|CameraInfo" | head -30 \
    || echo "  (bag must be visible inside the container: mount the drive or docker cp a short slice)"
else bad "BAG not set or not found (needed: the .bag of one sequence)"; fi
echo "== ground truth"
if [ -f "$GTF" ]; then echo "  $(grep -vc '^#' "$GTF") reference poses in $(basename "$GTF")"; head -2 "$GTF"; else bad "GTF not set"; fi
echo "== python tools"; python3 "$(dirname "$0")/test_hilti_tools.py" | tail -6
echo "== still to supply by hand: IMU noise values (allan_imu.py on imu_noise_calibration.bag); calibration files are read by setup_hilti.sh"
