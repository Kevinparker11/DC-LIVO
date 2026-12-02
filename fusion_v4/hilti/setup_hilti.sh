#!/bin/bash
# Prepare ONE Hilti SLAM Challenge 2022 sequence for run_fusion_study.sh (rules: docs/protocols/Hilti_Held_Out_Protocol.md). Nothing about the
# method is tuned: camera model, extrinsics and the XT32 line layout come from the supplied calibration files and from angle_check.py.
#   IMU_NOISE="acc_n gyr_n acc_w gyr_w" NOISE_SOURCE="how they were obtained" ./setup_hilti.sh exp04 [dense ground-truth file]
# The bag must be alone in its own folder:  <HILTI_DIR>/exp04/exp04_construction_upper_level.bag  (run_fusion_study.sh plays every .bag of the folder)
# Environment: HILTI_DIR (default: the drive folder below), GPU_C / VINS_C container names.
set -u
HERE=$(cd "$(dirname "$0")" && pwd)
EXP=${1:-}; GTF=${2:-}
[ -n "$EXP" ] || { sed -n 2,6p "$0"; exit 1; }
HILTI_DIR=${HILTI_DIR:-"/media/$USER/One Touch2/laptop_bags/hilti-slam-challenge"}
GPU_C=${GPU_C:-switchslam_gpu_v2}; VINS_C=${VINS_C:-vinsmono_test}
OUT=~/runs_hilti_$EXP; mkdir -p "$OUT"
# ---- bag: exactly one in its own folder
BAGDIR="$HILTI_DIR/$EXP"
NB=$(ls "$BAGDIR"/*.bag 2>/dev/null | wc -l)
if [ "$NB" -ne 1 ]; then
  FLAT=$(ls "$HILTI_DIR"/${EXP}_*.bag 2>/dev/null | head -1)
  echo "need exactly one .bag in $BAGDIR (found $NB)."
  [ -n "$FLAT" ] && echo "the bag is next to the others; one-time move, same drive so instant:  mkdir -p \"$BAGDIR\" && mv \"$FLAT\" \"$BAGDIR\"/"
  exit 1
fi
# ---- ground truth: the dense IMU-frame file
if [ -z "$GTF" ]; then
  NUM=${EXP#exp}; GTF=$(find ~/hilti_gh "$HILTI_DIR/ground_truth" -iname "exp*${NUM}_*imu.txt" 2>/dev/null | sort | head -1)   # files are named exp_04_..._imu.txt
fi
[ -f "$GTF" ] || { echo "no dense ground truth (an exp*${NUM}_*imu.txt file under ~/hilti_gh or $HILTI_DIR/ground_truth) found; pass it as the second argument"; exit 1; }
case "$GTF" in *imu.txt) ;; *) echo "WARNING: $GTF is not an '*imu.txt' file; score_hilti.py would treat it as sparse pole-tip points";; esac
NGT=$(grep -vc '^#' "$GTF"); SPAN=$(awk '!/^#/ && NF>=8 {if(!s)s=$1; e=$1} END{printf "%d", e-s}' "$GTF")
echo "ground truth: $GTF ($NGT poses, $SPAN s)"
# ---- IMU noise has no default
[ -n "${IMU_NOISE:-}" ] && [ -n "${NOISE_SOURCE:-}" ] || { echo "set IMU_NOISE=\"acc_n gyr_n acc_w gyr_w\" and NOISE_SOURCE=\"...\" (allan_imu.py on imu_noise_calibration.bag prints the line)"; exit 1; }
# ---- configs from the calibration files
python3 "$HERE/make_hilti_config.py" --calib "$HILTI_DIR/calibration/calibration_files" --imu-noise $IMU_NOISE --noise-source "$NOISE_SOURCE" \
  --name "$EXP" --out-dir "$OUT" || exit 1
for c in $GPU_C $VINS_C; do docker start $c >/dev/null 2>&1; done
docker exec $VINS_C mkdir -p /root/vins_output_$EXP/pose_graph /root/thr
docker exec $GPU_C mkdir -p /root/thr
VCFG=/root/catkin_ws/src/VINS-Mono/config/hilti_${EXP}_config.yaml
docker cp "$OUT/hilti_config.yaml" $VINS_C:$VCFG || exit 1
docker cp "$OUT/hilti_extrinsics.yaml" $GPU_C:/root/thr/hilti_extrinsics.yaml || exit 1
# ---- A-LOAM launch: XT32 layout (numbers from angle_check.py on Exp04), cloud topic, development values of the other parameters
PFX=""
if docker exec $GPU_C test -x /root/aloam_xt32_ws/use_xt32.sh; then PFX='launch-prefix="/root/aloam_xt32_ws/use_xt32.sh"'
else echo "WARNING: /root/aloam_xt32_ws/use_xt32.sh is missing: run ./build_aloam_xt32.sh check, then build. The launch below would use the stock 32-line mapping, which is wrong for the XT32."; fi
cat > "$OUT/hilti_aloam.launch" <<XML
<launch>
    <param name="scan_line" type="int" value="32" />
    <param name="vertical_angle_min" type="double" value="-16.127"/>
    <param name="vertical_angle_step" type="double" value="1.000"/>
    <param name="mapping_skip_frame" type="int" value="1" />
    <param name="minimum_range" type="double" value="0.3"/>
    <param name="mapping_line_resolution" type="double" value="0.2"/>
    <param name="mapping_plane_resolution" type="double" value="0.4"/>
    <node pkg="aloam_velodyne" type="ascanRegistration" name="hilti_ascanRegistration" output="screen" $PFX>
        <remap from="/velodyne_points" to="/hesai/pandar"/>
    </node>
    <node pkg="aloam_velodyne" type="alaserOdometry" name="hilti_alaserOdometry" output="screen"/>
    <node pkg="aloam_velodyne" type="alaserMapping" name="hilti_alaserMapping" output="screen">
        <remap from="/laser_odom_to_init" to="/switch_fused_pose"/>
    </node>
</launch>
XML
docker cp "$OUT/hilti_aloam.launch" $GPU_C:/root/hilti_aloam.launch
MINROWS=$((SPAN * 10 / 2))      # log rows are mapped scans, 10 per second (mapping_skip_frame 1 maps every scan) when the replay keeps up: half of them over the ground-truth span; below this the run goes to failed_runs.csv, it is not lost
cat > "$OUT/seq.env" <<EOT
# written by setup_hilti.sh $(date +%F_%T)  sequence $EXP
BAG_DIR="$BAGDIR"
GT="$GTF"
VINS_CFG=$VCFG
VEL_LAUNCH=
ALOAM_LAUNCH=/root/hilti_aloam.launch
OUT_DIR=$OUT
MIN_ROWS=$MINROWS
SCORER=hilti
IMU_TOPIC_USED=/alphasense/imu
NODE_EXTRA=""
SUMMARY_EXTRA=""
export EXTRINSIC_YAML=$OUT/hilti_extrinsics.yaml
EOT
echo "== done: $OUT/seq.env"; cat "$OUT/seq.env"
echo "A-LOAM launch (first lines):"; sed -n 1,9p "$OUT/hilti_aloam.launch"
echo
echo "next, smoke test (70 s of bag, half speed so no scan is dropped):"
echo "  cd $(dirname "$HERE") && SEQ_ENV=$OUT/seq.env SMOKE=1 SMOKE_SECS=70 PLAY_RATE=0.5 FRONT=aloam ./run_fusion_study.sh F26"
