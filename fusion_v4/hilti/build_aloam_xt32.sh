#!/bin/bash
# Build a patched copy of A-LOAM's scan registration for the Hesai XT32 in a SEPARATE workspace of the A-LOAM container. The installed A-LOAM
# (the one every other result was made with) is not touched: the patched binary is only used by the Hilti launch files, through a launch-prefix.
#   ./build_aloam_xt32.sh check     find the source in the container and test that the patch applies (changes nothing)
#   ./build_aloam_xt32.sh build     copy, patch, catkin_make in /root/aloam_xt32_ws, and write the launch-prefix helper
# NOT RUN YET: written without ROS or the container at hand. Read the output of `check` before `build`.
set -u
HERE=$(cd "$(dirname "$0")" && pwd)
C=${GPU_C:-switchslam_gpu_v2}
WS=/root/aloam_xt32_ws
MODE=${1:-check}
docker start $C >/dev/null 2>&1
SRC=$(docker exec $C bash -c "find /root -name scanRegistration.cpp -o -name ascanRegistration.cpp 2>/dev/null | grep -v '$WS' | head -5")
[ -n "$SRC" ] || { echo "no scanRegistration.cpp / ascanRegistration.cpp under /root in $C"; exit 1; }
echo "candidate sources in $C:"; echo "$SRC" | sed 's/^/  /'
# the installed A-LOAM is the one under /root/catkin_ws (the launch files source it); other copies, such as a "pristine" workspace, are only reported
F=${SRCFILE:-$(echo "$SRC" | grep '^/root/catkin_ws/' | head -1)}; [ -n "$F" ] || F=$(echo "$SRC" | head -1)
if [ "$(echo "$SRC" | wc -l)" -gt 1 ]; then
  echo "difference between the copies (empty = identical):"
  docker exec $C bash -c "diff $(echo "$SRC" | head -2 | tr '\n' ' ') | head -20"
fi
PKG=$(docker exec $C bash -c "d=\$(dirname '$F'); while [ \"\$d\" != / ] && [ ! -f \$d/package.xml ]; do d=\$(dirname \$d); done; echo \$d")
echo "package folder: $PKG   source used: $F"
docker exec $C grep -q "VERTICAL_ANGLE_STEP" "$F" && { echo "this source already has the layout patch"; exit 0; }
docker exec $C grep -n "int((angle + 92.0/3.0)" "$F" | head -3 | sed 's/^/  stock 32-line line: /'
docker cp "$HERE/aloam_32line_layout.patch" $C:/root/aloam_32line_layout.patch
docker exec $C bash -c "cp '$F' /tmp/scan_try.cpp && patch --dry-run /tmp/scan_try.cpp /root/aloam_32line_layout.patch" \
  && echo "patch applies to $F" || { echo "patch does NOT apply to $F: the container's source differs from A-LOAM master; do not build, show this output"; exit 1; }
[ "$MODE" = build ] || { echo "check done; run ./build_aloam_xt32.sh build to build the overlay"; exit 0; }
cat > /tmp/use_xt32.sh <<'EOS'
#!/bin/bash
# launch-prefix helper: run the same-named executable of the patched workspace instead of the installed one
cmd=$1; shift
exec /root/aloam_xt32_ws/devel/lib/$(basename "$(dirname "$cmd")")/$(basename "$cmd") "$@"
EOS
docker exec $C bash -c "set -e; source /opt/ros/noetic/setup.bash; source /root/catkin_ws/devel/setup.bash
  rm -rf $WS; mkdir -p $WS/src; cp -r '$PKG' $WS/src/
  G=\$(find $WS/src -name '$(basename "$F")' | head -1); patch \$G /root/aloam_32line_layout.patch
  cd $WS; catkin_make -j4 -DCMAKE_BUILD_TYPE=Release --make-args ascanRegistration > /tmp/aloam_xt32_build.log 2>&1 || { tail -30 /tmp/aloam_xt32_build.log; exit 1; }
  tail -3 /tmp/aloam_xt32_build.log" || { echo "build failed, see the lines above"; exit 1; }
docker cp /tmp/use_xt32.sh $C:$WS/use_xt32.sh && docker exec $C chmod +x $WS/use_xt32.sh
docker exec $C bash -c "ls -l $WS/devel/lib/*/ | head -12"
# only the scan registration carries the patch, so only that target is built; the launch-prefix helper is used for that node alone
N=$(docker exec $C bash -c "strings $WS/devel/lib/aloam_velodyne/ascanRegistration | grep -c 'vertical_angle'")
[ "${N:-0}" -ge 2 ] && echo "OK: the patched ascanRegistration knows vertical_angle_min / vertical_angle_step" || { echo "the built binary does not contain the new parameters"; exit 1; }
