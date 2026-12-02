#!/usr/bin/env bash
# fusion_v4 COPY (GenZ-LIO front end; the master fusion_v3 is unchanged). FRONT=genz (default) or FRONT=aloam.
#   FRONT=genz ./run_fusion_study.sh G0     GenZ-LIO alone;  G8 / G16 need GENZ_C_T (calibrated on Multi Floor)
# Multi Floor runs of fusion_node_v2 (VIO-primary, degeneracy-gated LiDAR correction), one full bag replay each.
#   ./run_fusion_study.sh --dry                 print what would run
#   SMOKE=1 ./run_fusion_study.sh F1            70 s smoke test, no scoring (SMOKE_SECS=160 for a longer one)
#   PLAY_DUR=180 ...     window run: play and score only the first 180 s of the bag (short screening of a variant; results in <OUT_DIR>/window180, not in the three-run tables)
#   PLAY_RATE=0.33 ...   replay the bag slower (node time is the bag clock, so a slow machine then drops no scans)
#   ./run_fusion_study.sh F0                    one configuration
#   REPEAT=3 ./run_fusion_study.sh              all configurations, 3 repeats each (~18 x 8 min)
#   Bags default to "/media/$USER/One Touch1/laptop_bags/<sequence folder>" (BAGS_ROOT=... to change the drive path);
#   BAG_DIR_OVERRIDE="<folder>" ...   read the bags from some other folder
#   RECORD_KF=1 ./run_fusion_study.sh F1        one extra run (tag F1_kf_run1) that also saves keyframe scans
#                                               for the offline back end (keyframes_F1_kf_run1.npz)
# Long batches:  setsid nohup systemd-inhibit --what=sleep:idle ./run_fusion_study.sh > ~/runs_v2/batch.log 2>&1 < /dev/null & disown
# Same stack, containers and bags as run_all_thresholds.sh; only the node changes.
set -u

# ----------------------------------------------------------------------------------------------
GPU_C=switchslam_gpu_v2
VINS_C=vinsmono_test
# All bags live on the external drive. Standing rule (user, 21 Oct 2026): every test bag is under BAGS_ROOT.
BAGS_ROOT=${BAGS_ROOT:-"/media/$USER/One Touch1/laptop_bags"}
BAG_DIR=
for d in multifloor MultiFloor Multi_Floor multi_floor RosBag; do      # Multi Floor folder: first one that holds .bag files
  if ls "$BAGS_ROOT/$d"/*.bag >/dev/null 2>&1; then BAG_DIR="$BAGS_ROOT/$d"; break; fi
done
[ -n "$BAG_DIR" ] || BAG_DIR="$BAGS_ROOT/multifloor"
BAGS=$(cd "$BAG_DIR" 2>/dev/null && ls -1 *.bag 2>/dev/null | sort | sed 's|^|/bags/|' | tr '\n' ' ')
# Portable paths: everything the script needs is looked up next to it (this folder is self-contained), and every path
# can be overridden from the environment (FUSION_DIR, ATE, RESTART, MULTIFLOOR_GT).
FUSION_DIR=${FUSION_DIR:-$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)}
GT=${MULTIFLOOR_GT:-$HOME/Downloads/SubT_MRS_Hawkins_Multi_Floor_LegRobot/ground_truth_path.csv}
ATE=${ATE:-$FUSION_DIR/multifloor_ate_eval.py}
[ -f "$ATE" ] || ATE=$HOME/switchslam_project/multifloor_ate_eval.py          # older layout on the original laptop
RESTART=${RESTART:-$FUSION_DIR/clean_restart.sh}
[ -f "$RESTART" ] || RESTART=$HOME/switchslam_project/clean_restart.sh
ROS1="source /opt/ros/noetic/setup.bash && source /root/catkin_ws/devel/setup.bash"
ROSK="source /opt/ros/kinetic/setup.bash && source /root/catkin_ws/devel/setup.bash"
VINS_CFG=/root/catkin_ws/src/VINS-Mono/config/multifloor_config.yaml
VINS_DIR=/root/catkin_ws/src/VINS-Mono/
LASER_C_T=${LASER_C_T:-1e-3}      # from calibrate_c.py on an F0 log (scan-to-scan Hessian)
MAP_C_T=${MAP_C_T:-1e-4}          # from calibrate_c.py on an F0 log made with HESS_TOPIC=/mapping_hessian
UNGATED_C_T=${UNGATED_C_T:-1e-2}        # config F7
UNGATED_C_T_HI=${UNGATED_C_T_HI:-3e-2}  # config F8
UNGATED_C_T_TOP=${UNGATED_C_T_TOP:-1e-1} # config F9
LASER_C_R=${LASER_C_R:-0}         # LiDAR rotation weight, from calibrate_c.py --c-r-grid (config F6)
VEL_LAUNCH=/root/multifloor_velodyne_convert.launch
ALOAM_LAUNCH=/root/multifloor_aloam.launch
OUT_DIR=${OUT_DIR_OVERRIDE:-$HOME/runs_v2}; MIN_ROWS=3000; SCORER=multifloor; NODE_EXTRA=""; SUMMARY_EXTRA=""
# Another sequence: SEQ_ENV=~/runs_corridor/seq.env (written by setup_sequence.sh) overrides the lines above
if [ -n "${SEQ_ENV:-}" ]; then
  [ -f "$SEQ_ENV" ] || { echo "SEQ_ENV $SEQ_ENV not found"; exit 1; }
  source "$SEQ_ENV"
  BAGS=$(cd "$BAG_DIR" 2>/dev/null && ls -1 *.bag 2>/dev/null | sort | sed 's|^|/bags/|' | tr '\n' ' ')
fi
# fusion_v4: LiDAR front end. FRONT=genz (default here) runs GenZ-LIO + lio_bridge.py instead of A-LOAM;
# FRONT=aloam reproduces the master stack. GenZ results go to <OUT_DIR>_genz so they never mix with the master's.
FRONT=${FRONT:-genz}
GENZ_WS=/root/genz_ws
# FRONT=iglio runs iG-LIO (Chen et al., RA-L 2024; patched to export its LiDAR information, ig_lio/) + lio_bridge.py. Results go to <OUT_DIR>_iglio.
# The LiDAR information scale of iG-LIO differs from GenZ-LIO and A-LOAM; it is chosen on Multi Floor ONLY (an I0 recording, offline replay) and
# frozen. There is no default: the I20 configuration refuses to run until IGLIO_C_T and IGLIO_C_R are set.
IGLIO_WS=/root/iglio_ws
IGLIO_C_T=${IGLIO_C_T:-}
IGLIO_C_R=${IGLIO_C_R:-}
LIO=0; { [ "$FRONT" = genz ] || [ "$FRONT" = iglio ]; } && LIO=1      # a LiDAR-inertial front end behind lio_bridge.py
# LiDAR information scales for GenZ-LIO. Chosen on Multi Floor ONLY (3 G0 runs, 21 Oct 2026, offline replay, which is exact for
# GenZ-LIO) and FROZEN: the same values are used on every other sequence. Rule: smallest mean full-span ATE, plateau middle.
GENZ_C_T=${GENZ_C_T:-3e-6}        # translation weight, G9 / G17 (Schur S_tt)
GENZ_C_R=${GENZ_C_R:-5e-6}        # rotation weight,    G9 / G17 (Schur S_RR)
GENZ_C_T_F8=${GENZ_C_T_F8:-1e-4}  # translation weight for the F8-rule ablation G8 / G16 (rotation from VINS-Mono), plateau middle 1e-5..1e-3
[ "$FRONT" = genz ] && OUT_DIR="${OUT_DIR}_genz"
[ "$FRONT" = iglio ] && OUT_DIR="${OUT_DIR}_iglio"
if [ -n "${BAG_DIR_OVERRIDE:-}" ]; then
  BAG_DIR=$BAG_DIR_OVERRIDE
  BAGS=$(cd "$BAG_DIR" 2>/dev/null && ls -1 *.bag 2>/dev/null | sort | sed 's|^|/bags/|' | tr '\n' ' ')
fi

start_stack() {
  docker exec -d -e ROS_IP=$GPU $GPU_C bash -c "$ROS1 && roscore > /root/thr/roscore.out 2>&1"; sleep 6
  docker exec $GPU_C bash -c "$ROS1 && rosparam set /use_sim_time true"
  local VEL_USE=$VEL_LAUNCH GLT=""
  if [ "$LIO" = 1 ]; then
    # (a) GenZ-LIO deskews with per-point time, which velodyne_pointcloud only computes when it knows the sensor model.
    #     The master converter launch sets no model (warning "No Velodyne Sensor Model ... NO TIMING OFFSETS"), so a COPY
    #     with model=VLP16 is used here; the master's launch file is not touched.
    # (b) the LiDAR topic GenZ-LIO subscribes to is the one this sequence's converter/A-LOAM launch uses.
    if [ -n "$VEL_LAUNCH" ]; then
      docker exec $GPU_C cat "$VEL_LAUNCH" | sed 's|<param name="calibration"|<param name="model" value="VLP16"/> <param name="calibration"|' \
        | docker exec -i $GPU_C bash -c 'cat > /root/thr/vel_genz.launch'
      VEL_USE=/root/thr/vel_genz.launch
      GLT=$(docker exec $GPU_C cat "$VEL_LAUNCH" | grep -o 'from="/\?velodyne_points" to="[^"]*"' | head -1 | sed 's/.*to="//; s/"$//')
    fi
    [ -z "$GLT" ] && GLT=$(docker exec $GPU_C cat "$ALOAM_LAUNCH" 2>/dev/null | grep -o 'from="/velodyne_points" to="[^"]*"' | head -1 | sed 's/.*to="//; s/"$//')
    [ -z "$GLT" ] && GLT=/velodyne_points
    # IMU topic: the one VINS-Mono is configured with for this sequence (built from the bag by setup_sequence.sh / the Multi Floor config)
    GIT=$(docker exec $VINS_C grep -E '^imu_topic' "$VINS_CFG" 2>/dev/null | head -1 | sed 's/^[^:]*: *//; s/#.*//; s/["'"'"' \r]//g')
    [ -z "$GIT" ] && GIT=${IMU_TOPIC_USED:-/imu/data}
    echo "    $FRONT LiDAR topic: $GLT   IMU topic: $GIT"
  else
    # F25 standstill hold: the node needs the IMU topic of this sequence (the one VINS-Mono is configured with)
    GIT=$(docker exec $VINS_C grep -E '^imu_topic' "$VINS_CFG" 2>/dev/null | head -1 | sed 's/^[^:]*: *//; s/#.*//; s/["'"'"' \r]//g')
    [ -n "$GIT" ] && echo "    IMU topic (for the F25 standstill hold): $GIT"
  fi
  [ -n "$VEL_USE" ] && docker exec -d -e ROS_IP=$GPU $GPU_C bash -c "$ROS1 && roslaunch $VEL_USE > /root/thr/velodyne.out 2>&1"
  if [ "$FRONT" = genz ]; then
    docker exec -e GENZ_LIDAR_TOPIC=$GLT -e GENZ_IMU_TOPIC=$GIT ${GENZ_BASE_YAML:+-e GENZ_BASE_YAML=$GENZ_BASE_YAML} ${EXTRINSIC_YAML:+-e EXTRINSIC_YAML=/root/thr/$(basename "${EXTRINSIC_YAML:-x}")} $GPU_C bash -c \
      "$ROS1 && python3 /root/thr/make_genz_config.py $GENZ_WS/src/genz-lio /root/thr/genz_frozen.yaml" > $OUT/genz_config_$tag.out 2>&1
    docker exec -d -e ROS_IP=$GPU -e PYTHONUNBUFFERED=1 $GPU_C bash -c "$ROS1 && source $GENZ_WS/devel/setup.bash && roslaunch genz_lio odometry.launch config:=/root/thr/genz_frozen.yaml rviz:=false > /root/thr/genz.out 2>&1"
    docker exec -d -e ROS_IP=$GPU ${EXTRINSIC_YAML:+-e EXTRINSIC_YAML=/root/thr/$(basename "${EXTRINSIC_YAML:-x}")} $GPU_C \
      bash -c "$ROS1 && cd /root/thr && python3 -u lio_bridge.py > /root/thr/bridge.out 2>&1"
  elif [ "$FRONT" = iglio ]; then
    docker exec -e IGLIO_LIDAR_TOPIC=$GLT -e IGLIO_IMU_TOPIC=$GIT ${IGLIO_SET:+-e IGLIO_SET=$IGLIO_SET} ${EXTRINSIC_YAML:+-e EXTRINSIC_YAML=/root/thr/$(basename "${EXTRINSIC_YAML:-x}")} $GPU_C bash -c \
      "$ROS1 && python3 /root/thr/make_iglio_config.py $IGLIO_WS/src/ig_lio /root/thr/iglio_frozen.yaml" > $OUT/iglio_config_$tag.out 2>&1
    docker exec -d -e ROS_IP=$GPU $GPU_C bash -c "$ROS1 && source $IGLIO_WS/devel/setup.bash && rosparam load /root/thr/iglio_frozen.yaml && rosrun ig_lio ig_lio_node > /root/thr/iglio.out 2>&1"
    docker exec -d -e ROS_IP=$GPU -e BRIDGE_ODOM=/lio_odom -e BRIDGE_CLOUD=/current_scan ${EXTRINSIC_YAML:+-e EXTRINSIC_YAML=/root/thr/$(basename "${EXTRINSIC_YAML:-x}")} $GPU_C \
      bash -c "$ROS1 && cd /root/thr && python3 -u lio_bridge.py > /root/thr/bridge.out 2>&1"
  else
    docker exec -d -e ROS_IP=$GPU $GPU_C bash -c "$ROS1 && roslaunch $ALOAM_LAUNCH > /root/thr/aloam.out 2>&1"
  fi
  docker exec $VINS_C mkdir -p /root/thr
  # optional per-sequence helper in the VINS container (GEODE: compressed camera -> raw image republisher), set in seq.env
  if [ -n "${VINS_PRE_CMD:-}" ]; then
    docker exec $VINS_C bash -c "pkill -f '[r]epublish compressed'" 2>/dev/null
    docker exec -d -e ROS_MASTER_URI=http://$GPU:11311 -e ROS_IP=$VINS $VINS_C bash -c "$ROSK && $VINS_PRE_CMD > /root/thr/pre.out 2>&1"
  fi
  docker exec -d -e ROS_MASTER_URI=http://$GPU:11311 -e ROS_IP=$VINS $VINS_C bash -c "$ROSK && rosrun feature_tracker feature_tracker _config_file:=$VINS_CFG _vins_folder:=$VINS_DIR > /root/thr/ft.out 2>&1"
  docker exec -d -e ROS_MASTER_URI=http://$GPU:11311 -e ROS_IP=$VINS $VINS_C bash -c "$ROSK && rosrun vins_estimator vins_estimator _config_file:=$VINS_CFG _vins_folder:=$VINS_DIR > /root/thr/vins.out 2>&1"
  sleep 8
}
# ----------------------------------------------------------------------------------------------

declare -A CFG=(
  [F0]="FUSION_MODE=vins"
  [F1]="FUSION_MODE=fused C_T=$LASER_C_T KAPPA_MODE=fixed KAPPA_TH=15.7"
  [F2]="FUSION_MODE=fused C_T=$LASER_C_T KAPPA_MODE=otsu KAPPA_TH=15.7"
  [F3]="FUSION_MODE=fused C_T=$LASER_C_T KAPPA_TH=1e9"
  [F4]="FUSION_MODE=lidar PREDICT_WITH_VINS=1"
  [F5]="FUSION_MODE=lidar PREDICT_WITH_VINS=0"
  [F6]="FUSION_MODE=fused C_T=$LASER_C_T C_R=$LASER_C_R KAPPA_MODE=fixed KAPPA_TH=15.7"
  [F7]="FUSION_MODE=fused C_T=$UNGATED_C_T KAPPA_TH=1e9"      # no gate, C_T from the 5-s-horizon bag-0 rule (calibrate_c.py --horizon 5 --kappa-th 1e9)
  [F8]="FUSION_MODE=fused C_T=$UNGATED_C_T_HI KAPPA_TH=1e9"   # sensitivity run only (not a tuned result)
  [F9]="FUSION_MODE=fused C_T=$UNGATED_C_T_TOP KAPPA_TH=1e9"  # sensitivity run only (not a tuned result)
  [F10]="FUSION_MODE=fused C_T=3e-1 KAPPA_TH=1e9"               # sensitivity run only
  # weighting ablation at the fixed C_T = 0.03 (rotation always from VINS-Mono, no kappa gate):
  [F11]="FUSION_MODE=fused C_T=3e-2 KAPPA_TH=1e9 WEIGHT_MODE=iso"        # isotropic, same mean information
  [F12]="FUSION_MODE=fused C_T=3e-2 KAPPA_TH=15.7 WEIGHT_MODE=switch_ss" # hard switch, Switch-SLAM detection rule
  [F13]="FUSION_MODE=fused C_T=3e-2 KAPPA_TH=1e9 WEIGHT_MODE=proj"       # hard per-direction 0/1 (kappa_t > 10 dropped)
  [F14]="FUSION_MODE=fused C_T=3e-2 KAPPA_TH=1e9 WEIGHT_MODE=lidar"      # LiDAR translation, VINS rotation (W = I)
  [F15]="FUSION_MODE=fused C_T=3e-2 KAPPA_TH=1e9 WEIGHT_MODE=diag"       # diagonal block H_tt instead of Schur S_tt
  [F16]="FUSION_MODE=fused C_T=3e-2 KAPPA_TH=1e9 SAH=1"                  # F8 + structure-anchored heading (structure_heading.py)
  # fusion_v4 (FRONT=genz): same node, same rules; only the LiDAR front end and its information scale change
  [G0]="FUSION_MODE=lidar"                                               # GenZ-LIO alone (LiDAR-inertial baseline); logs VINS + H for replay
  [GV]="FUSION_MODE=vins"                                                # VINS-Mono control in the GenZ stack
  [G8]="FUSION_MODE=fused C_T=$GENZ_C_T_F8 KAPPA_TH=1e9"                   # ablation: F8 rule on GenZ (rotation from VINS-Mono, Schur S_RR only monitored)
  [F17]="FUSION_MODE=fused C_T=3e-2 C_R=${ROT_C_R_HEALTHY:-0} KAPPA_TH=1e9 SAH=1 ROT_CHECK=1"  # F16 + rotation-aware R channel (design B); healthy-state c_R from the grid of the protocol (0 = exactly F16 while the check is open)
  [F18]="FUSION_MODE=fused C_T=3e-2 KAPPA_TH=1e9 TCAP=1"                 # F8 + additional-T fail-safe (T caps the Schur translation information; docs/results/ChannelT_MultiFloor_Single_Test.md)
  [F19]="FUSION_MODE=fused C_T=3e-2 KAPPA_TH=1e9 SAH=1 TCAP=1"           # F16 + additional-T fail-safe
  [F20]="FUSION_MODE=fused C_T=3e-2 KAPPA_TH=1e9 SAH=1 ROT_CHECK=1 OT_SRC=geom OT_MODE=min"  # R + T + OT: Schur R (rotation check) + Schur T + orientation-tensor channel (geometric tensor of the keyframe scan, fail-safe cap; heading from the same normals = SAH). docs/results/OT_Channel_Study.md
  [F21]="FUSION_MODE=fused C_T=3e-2 KAPPA_TH=1e9 SAH=1 ROT_CHECK=1 OT_SRC=geom OT_MODE=gmax VIO_CHECK=1 VIO_CHECK_FAST=5 LIDAR_GUARD_T=2 LIDAR_GUARD_EX=4.325 VIO_CHECK_REF=0.157 VIO_CHECK_FAST_REF=0.277 VIO_CHECK_START=1"  # F20 + geometry-supported translation weight (gmax) + VIO-trust check (V1b). docs/results/OT_Channel_Round2.md
  [F22]="FUSION_MODE=fused C_T=3e-2 KAPPA_TH=1e9 SAH=1 ROT_CHECK=1 OT_SRC=geom OT_MODE=min HANDOVER=anchor"  # F20 + anchored WARMUP->FUSED handover (no new constant). docs/results/F22_Handover_Anchor.md
  [F23]="FUSION_MODE=fused C_T=3e-2 KAPPA_TH=1e9 SAH=1 ROT_CHECK=1 OT_SRC=geom OT_MODE=gmax VIO_CHECK=1 VIO_CHECK_FAST=5 LIDAR_GUARD_T=2 LIDAR_GUARD_EX=4.325 VIO_CHECK_REF=0.157 VIO_CHECK_FAST_REF=0.277 VIO_CHECK_START=1 HANDOVER=anchor"  # F21 + anchored handover. docs/results/F22_Handover_Anchor.md
  [F24]="FUSION_MODE=fused C_T=3e-2 KAPPA_TH=1e9 SAH=1 ROT_CHECK=1 OT_SRC=geom OT_MODE=gmax VIO_CHECK=1 VIO_CHECK_FAST=5 LIDAR_GUARD_T=2 LIDAR_GUARD_EX=4.325 VIO_CHECK_REF=0.157 VIO_CHECK_FAST_REF=0.277 VIO_CHECK_START=1 HANDOVER=anchor PREDICT_GUARD=1"  # F23 + no VINS motion in the mapping guess while VINS fails. docs/results/F24_Predict_Guard.md
  # F25A = F24 + one fix found in the F24 GEODE log (docs/results/F25_Fixes.md). Developed on GEODE: GEODE is tuned-on data. (A standstill hold, ZUPT=1, was tested offline and gave no gain; code kept, default off, no config.)
  [F25A]="FUSION_MODE=fused C_T=3e-2 KAPPA_TH=1e9 SAH=1 ROT_CHECK=1 OT_SRC=geom OT_MODE=gmax VIO_CHECK=1 VIO_CHECK_FAST=5 LIDAR_GUARD_T=2 LIDAR_GUARD_EX=4.325 VIO_CHECK_REF=0.157 VIO_CHECK_FAST_REF=0.277 VIO_CHECK_START=1 HANDOVER=anchor PREDICT_GUARD=1 HANDOVER_TRUST=1"  # F24 + anchor skipped while VINS is distrusted (GEODE)
  # F26 = F24 with the scan-to-map guess chosen by Switch-SLAM's degeneracy status (guess_status.py); the fusion is F24's. docs/results/F26_Status_Guess.md
  [F26]="FUSION_MODE=fused C_T=3e-2 KAPPA_TH=1e9 SAH=1 ROT_CHECK=1 OT_SRC=geom OT_MODE=gmax VIO_CHECK=1 VIO_CHECK_FAST=5 LIDAR_GUARD_T=2 LIDAR_GUARD_EX=4.325 VIO_CHECK_REF=0.157 VIO_CHECK_FAST_REF=0.277 VIO_CHECK_START=1 HANDOVER=anchor PREDICT_GUARD=1 GUESS_MODE=status"
  # F35 = F26 with the guess decided by our own channels (R kappa 15.7, T c_T 0.03, additional T min rule) instead of the published three thresholds; the fusion is F26's.
  # docs/results/F35_Guess_With_Own_Channels.md
  [F35]="FUSION_MODE=fused C_T=3e-2 KAPPA_TH=1e9 SAH=1 ROT_CHECK=1 OT_SRC=geom OT_MODE=gmax VIO_CHECK=1 VIO_CHECK_FAST=5 LIDAR_GUARD_T=2 LIDAR_GUARD_EX=4.325 VIO_CHECK_REF=0.157 VIO_CHECK_FAST_REF=0.277 VIO_CHECK_START=1 HANDOVER=anchor PREDICT_GUARD=1 GUESS_MODE=ours DET_CH=R,T,TT DET_CT=0.03 DET_KR=15.7 DET_TT_RULE=min"
  # F27 = F24 (VINS motion in the guess) but A-LOAM's own increment instead of 'no motion' whenever the VINS motion is unusable (VINS absent / starting / failed / guarded). docs/results/F26_Status_Guess.md
  [F27]="FUSION_MODE=fused C_T=3e-2 KAPPA_TH=1e9 SAH=1 ROT_CHECK=1 OT_SRC=geom OT_MODE=gmax VIO_CHECK=1 VIO_CHECK_FAST=5 LIDAR_GUARD_T=2 LIDAR_GUARD_EX=4.325 VIO_CHECK_REF=0.157 VIO_CHECK_FAST_REF=0.277 VIO_CHECK_START=1 HANDOVER=anchor PREDICT_GUARD=1 GUESS_MODE=vins_odom"
  # F28 / F29 = F16 (the best Cave02 configuration of 19 Oct: Schur T + SAH, none of the F17 to F24 additions) with the scan-to-map guess of F26 / F27.
  # Purpose: Cave02's error sits in the first 240 s, where VINS is absent and every version hands A-LOAM a no-motion guess (docs/results/Cave02_GEODE_Error_Diagnosis.md).
  # Development variants, selected on Cave02 and GEODE, which are development data; any gain needs a held-out confirmation (docs/protocols/Least_Error_4h_Protocol.md).
  [F28]="FUSION_MODE=fused C_T=3e-2 KAPPA_TH=1e9 SAH=1 GUESS_MODE=status"
  [F29]="FUSION_MODE=fused C_T=3e-2 KAPPA_TH=1e9 SAH=1 GUESS_MODE=vins_odom"
  # F30: Switch-SLAM's structure for the output (A-LOAM scan-to-map pose, status buffer, VINS-Mono guess when degenerate, Eq. 15/16 remap of the degenerate directions)
  # with OUR detection only: R (kappa(S_RR) > 15.7), T (information weight c_T 0.03 < 0.5 per direction) and the additional T (orientation tensor, min rule); none of the
  # paper's thresholds. docs/results/F30_Switch_Structure_Our_Detection.md
  [F30]="FUSION_MODE=switch_slam HESS_TOPIC=/laser_hessian N_BUF=5 LT_MODE=published EQ15_W=0.5 DETECT=ours_only DET_CH=R,T,TT DET_CT=0.03 DET_KR=15.7 DET_TT_RULE=min"
  # F32: F30 plus F24's VINS-Mono failure checks (step guard 1 m / 0.5 rad, scale-consistency gate 0.157 slow / 0.277 fast over 5 s, trusted at start):
  # a VINS-Mono that fails them counts as failed in Algorithm 1 (LiDAR guess, Eq. 16 line 2). docs/results/F32_F30_With_F24_VINS_Checks.md
  [F32]="FUSION_MODE=switch_slam HESS_TOPIC=/laser_hessian N_BUF=5 LT_MODE=published EQ15_W=0.5 DETECT=ours_only DET_CH=R,T,TT DET_CT=0.03 DET_KR=15.7 DET_TT_RULE=min VINS_JUMP_POS=1.0 VINS_JUMP_ROT_DEG=28.6479 VIO_CHECK=1 VIO_CHECK_REF=0.157 VIO_CHECK_FAST=5 VIO_CHECK_FAST_REF=0.277 VIO_CHECK_START=1"
  # F33: F32 with the rotation of the output taken from VINS-Mono on every scan where it is trusted (F26's rotation rule, c_R = 0);
  # translation as in F32. docs/results/F33_F32_With_VINS_Rotation.md
  [F33]="FUSION_MODE=switch_slam HESS_TOPIC=/laser_hessian N_BUF=5 LT_MODE=published EQ15_W=0.5 DETECT=ours_only DET_CH=R,T,TT DET_CT=0.03 DET_KR=15.7 DET_TT_RULE=min VINS_JUMP_POS=1.0 VINS_JUMP_ROT_DEG=28.6479 VIO_CHECK=1 VIO_CHECK_REF=0.157 VIO_CHECK_FAST=5 VIO_CHECK_FAST_REF=0.277 VIO_CHECK_START=1 ROT_SRC=vins"
  # F34: F33 + Eq. 15 split (flagged directions from VINS-Mono, the others from the LiDAR, nothing halved) + F24's structure-anchored heading (SAH,
  # same module and settings). docs/results/F34_F33_With_Split_Eq15_And_SAH.md
  [F34]="FUSION_MODE=switch_slam HESS_TOPIC=/laser_hessian N_BUF=5 LT_MODE=published EQ15_W=0.5 DETECT=ours_only DET_CH=R,T,TT DET_CT=0.03 DET_KR=15.7 DET_TT_RULE=min VINS_JUMP_POS=1.0 VINS_JUMP_ROT_DEG=28.6479 VIO_CHECK=1 VIO_CHECK_REF=0.157 VIO_CHECK_FAST=5 VIO_CHECK_FAST_REF=0.277 VIO_CHECK_START=1 ROT_SRC=vins EQ15_MODE=split SAH=1"
  # F31 (was F30 until 10 Nov, never run): F26's guess with A-LOAM's pose as the output and no remap. docs/results/F30_LiDAR_Primary_Status_Guess.md
  [F31]="FUSION_MODE=lidar GUESS_MODE=status"
  # Switch-SLAM as published (switch_slam_node.py: Algorithm 1 + Eqs. 11-16, no warm-up/weights/SAH/OT/guards). docs/protocols/SwitchSLAM_Exact_Replica.md
  [SW]="FUSION_MODE=switch_slam HESS_TOPIC=/laser_hessian N_BUF=5 LT_MODE=published EQ15_W=0.5"      # scan-to-scan Hessian (installed on every container), literal Eq. 15
  [SWM]="FUSION_MODE=switch_slam HESS_TOPIC=/mapping_hessian N_BUF=5 LT_MODE=published EQ15_W=0.5"  # scan-to-map Hessian as in the paper (needs fusion_v3/patch_mapping_hessian.py in A-LOAM)
  # Generation-1 Switch-SLAM-style node (switching_node_v7.py: the original switching_node_multifloor rule, ported; needs /vins_mono_hessian). docs/protocols/SwitchSLAM_Exact_Replica.md section 8
  [V7]="FUSION_MODE=switching_v7"
  [SWI]="FUSION_MODE=switch_slam HESS_TOPIC=/laser_hessian N_BUF=5 LT_MODE=published EQ15_W=0.5 GYRO=1"  # variant: LiDAR increment rotation from the integrated gyro (paper: LiDAR-IMU propagation, difference D1). docs/protocols/SwitchSLAM_Exact_Replica.md section 12
  # Switch-SLAM structure unchanged (LiDAR primary, VINS-Mono guess and remap when degenerate), detection = Switch-SLAM's rule plus our channels.
  # docs/protocols/Switch_SLAM_With_Our_Detection_Protocol.md.  Same Hessian topic, N_BUF, thresholds and Eq. 15 as SW.
  [SWD]="FUSION_MODE=switch_slam HESS_TOPIC=/laser_hessian N_BUF=5 LT_MODE=published EQ15_W=0.5 DETECT=ours DET_CH=R,T,TT"    # + R, T and additional T
  [SWDRT]="FUSION_MODE=switch_slam HESS_TOPIC=/laser_hessian N_BUF=5 LT_MODE=published EQ15_W=0.5 DETECT=ours DET_CH=R,T"      # ablation: R and T only, no tensor
  [SWF]="FUSION_MODE=switch_slam HESS_TOPIC=/laser_hessian N_BUF=5 LT_MODE=published EQ15_W=0.5 IMU_PROP=1"  # variant: LiDAR guess from a LiDAR-IMU propagation (gyro, accelerometer, bias, velocity; imu_prop.py), D1 closed as far as this stack allows. docs/protocols/SwitchSLAM_Exact_Replica.md section 18
  [SW1]="FUSION_MODE=switch_slam HESS_TOPIC=/laser_hessian N_BUF=5 LT_MODE=published EQ15_W=1.0"      # variant: whole projected LiDAR step in Eq. 15 (documented, not the literal reading)
  [G16]="FUSION_MODE=fused C_T=$GENZ_C_T_F8 KAPPA_TH=1e9 SAH=1"            # ablation: F16 rule on GenZ (+ SAH)
  [G9]="FUSION_MODE=fused C_T=$GENZ_C_T C_R=$GENZ_C_R KAPPA_TH=1e9"         # R and T both from Schur: S_RR and S_tt active weights
  [G17]="FUSION_MODE=fused C_T=$GENZ_C_T C_R=$GENZ_C_R KAPPA_TH=1e9 SAH=1"  # G9 + SAH (the additional T)
  [G18]="FUSION_MODE=fused C_T=$GENZ_C_T C_R=$GENZ_C_R KAPPA_TH=1e9 SAH=1 VIO_CHECK=1"                 # G17 + VINS-LiDAR scale-consistency gate (same R / T / SAH structure)
  [G19]="FUSION_MODE=fused C_T=$GENZ_C_T C_R=$GENZ_C_R KAPPA_TH=1e9 SAH=1 VIO_CHECK=1 VIO_SCALE_T=10"  # G18 + online VINS scale correction
  [G20]="FUSION_MODE=fused C_T=$GENZ_C_T C_R=$GENZ_C_R KAPPA_TH=1e9 SAH=1 VIO_CHECK=1 VIO_SCALE_T=10 VIO_CHECK_FAST=5 LIDAR_GUARD_T=2"  # G19 + fast VINS check + LiDAR blow-up guard
  [G21]="FUSION_MODE=fused C_T=$GENZ_C_T C_R=$GENZ_C_R KAPPA_TH=1e9 SAH=1 VIO_CHECK=1 VIO_SCALE_T=10 VIO_CHECK_FAST=5 LIDAR_GUARD_T=2 GAMMA_MIN=1e-3"  # G20 + VINS information floor (for degenerate-LiDAR tests)
  [G22]="FUSION_MODE=fused C_T=${GENZ_C_T_G22:-1e-5} C_R=$GENZ_C_R KAPPA_TH=1e9 SAH=1 VIO_CHECK=1 VIO_SCALE_T=10 VIO_CHECK_FAST=5 LIDAR_GUARD_T=2"  # G20 with the T-channel scale 3.3x larger (1e-5): candidate frozen 25 Oct 2026 after the Gazebo office result; chosen on development data, to be confirmed on new recordings
  [I0]="FUSION_MODE=lidar"                                               # iG-LIO alone (FRONT=iglio); also the recording from which I20 is replayed
  [I20]="FUSION_MODE=fused C_T=$IGLIO_C_T C_R=$IGLIO_C_R KAPPA_TH=1e9 SAH=1 VIO_CHECK=1 VIO_SCALE_T=10 VIO_CHECK_FAST=5 LIDAR_GUARD_T=2"  # the G20 settings on iG-LIO (FRONT=iglio); only the information scale is new
  [G23]="FUSION_MODE=fused C_T=$GENZ_C_T C_R=$GENZ_C_R KAPPA_TH=1e9 SAH=1 VIO_CHECK=1 VIO_SCALE_T=10 VIO_CHECK_FAST=5 LIDAR_GUARD_T=2 GAP_T=1"  # G20 + LiDAR-gap rule (26 Oct 2026); developed on the outage logs of 26 Oct, so those recordings are development data for it
  [M0]="FUSION_MODE=vins HESS_TOPIC=/mapping_hessian"
  [M1]="FUSION_MODE=fused C_T=$MAP_C_T KAPPA_MODE=fixed KAPPA_TH=15.7 HESS_TOPIC=/mapping_hessian"
)
ORDER="F0 F1 F2 F3 F4 F5"
[ "$FRONT" = genz ] && ORDER="G0 GV"
[ "$FRONT" = iglio ] && ORDER="I0"
DRY=0; SEL=()
for a in "$@"; do [ "$a" = "--dry" ] && DRY=1 || SEL+=("$a"); done
[ ${#SEL[@]} -eq 0 ] && SEL=($ORDER)
REPEAT=${REPEAT:-1}; SMOKE=${SMOKE:-0}; RECORD_KF=${RECORD_KF:-0}
[ -z "$BAGS" ] && { echo "no .bag files found in $BAG_DIR"; exit 1; }
[ -f "$GT" ] || { echo "ground truth not found: $GT"; exit 1; }
for f in fusion_core.py fusion_node_v2.py switch_slam_core.py switch_slam_node.py switch_slam_detect.py gyro_prior.py imu_prop.py switching_node_v7.py v2_tools.py fusion_summary.py structure_heading.py lio_bridge.py genz/make_genz_config.py; do
  [ -f "$FUSION_DIR/$f" ] || { echo "missing $FUSION_DIR/$f"; exit 1; }
done
if [ "$FRONT" = genz ]; then
  for s in "${SEL[@]}"; do
    case "$s" in G*) ;; *) echo "FRONT=genz runs the G configs (G0 GV G8 G9 G16 G17 G18 G19 G20 G21 G22 G23); $s belongs to the A-LOAM stack (FRONT=aloam)"; exit 1 ;; esac
  done
  docker exec $GPU_C bash -c "test -f $GENZ_WS/devel/setup.bash && grep -q GENZ_INFO_PATCH $GENZ_WS/src/genz-lio/ros/src/OdometryServer.cpp" \
    || { echo "patched GenZ-LIO not found in $GPU_C:$GENZ_WS - run genz/install_genz.sh first"; exit 1; }
fi
if [ "$FRONT" = iglio ]; then
  [ -f "$FUSION_DIR/ig_lio/make_iglio_config.py" ] || { echo "missing $FUSION_DIR/ig_lio/make_iglio_config.py"; exit 1; }
  for s in "${SEL[@]}"; do
    case "$s" in I0) ;; I20) [ -n "$IGLIO_C_T" ] && [ -n "$IGLIO_C_R" ] || { echo "I20 needs IGLIO_C_T and IGLIO_C_R (chosen on Multi Floor only, from an I0 recording; see docs/results/IgLIO_Feasibility_Protocol.md)"; exit 1; } ;;
      *) echo "FRONT=iglio runs the I configs (I0 I20); $s belongs to another stack"; exit 1 ;; esac
  done
  docker exec $GPU_C bash -c "test -f $IGLIO_WS/devel/setup.bash && grep -q IGLIO_INFO_PATCH $IGLIO_WS/src/ig_lio/src/ig_lio_node.cpp" \
    || { echo "patched iG-LIO not found in $GPU_C:$IGLIO_WS - run ig_lio/install_iglio.sh first"; exit 1; }
fi
for s_ in "${SEL[@]}"; do case "$s_" in SW*|V7*) [ "$FRONT" = aloam ] || { echo "$s_ (Switch-SLAM replica) runs on the A-LOAM stack: use FRONT=aloam"; exit 1; } ;; esac; done
echo "bags: $BAGS"
PLAY_DUR=${PLAY_DUR:-}            # window run: only the first PLAY_DUR seconds of the bag are played and scored; logs and index go to $OUT_DIR/window<PLAY_DUR>
OUT=$OUT_DIR${PLAY_DUR:+/window$PLAY_DUR}; mkdir -p $OUT; RES=$OUT/results_index.csv
[ -n "$PLAY_DUR" ] && MIN_ROWS=$((PLAY_DUR * 4))
exec 9>$OUT/.run.lock
flock -n 9 || { echo "another run_fusion_study.sh is already running - not starting"; exit 1; }
[ -f "$RES" ] || echo "tag,config,rows,ate_full_rmse,ate_full_max,finished" > "$RES"

envflags() { local s=""; for kv in $1; do s="$s -e $kv"; done; echo "$s"; }
cval() { echo "$1" | tr ' ' '\n' | grep '^C_T=' | cut -d= -f2; }

run_one() {
  local id=$1 r=$2 cfg=${CFG[$1]:-} tag="${1}_run${2}"
  [ $RECORD_KF = 1 ] && tag="${1}_kf_run${2}"
  [ -z "$cfg" ] && { echo "unknown config $id"; return 1; }
  echo "=== $tag : $cfg  ($(date +%T))"
  if [ $DRY = 1 ]; then echo "    would run: restart, stack, fusion_node_v2 $(envflags "$cfg") -e RUN_TAG=$tag, bag, score"; return 0; fi
  [ $SMOKE = 1 ] && tag="SMOKE_$tag"
  [ $SMOKE = 0 ] && grep -q "^$tag," "$RES" && { echo "    already in results_index.csv, skipping"; return 0; }
  # repeats of one configuration must use identical settings (e.g. the same LASER_C_T), or the mean is meaningless
  local prev=$(grep "^${id}_run[0-9]*," "$RES" | head -1 | cut -d'"' -f2)
  if [ $SMOKE = 0 ] && [ -n "$prev" ] && [ "$prev" != "$cfg" ]; then
    echo "    STOP: $id was run before with \"$prev\" but now with \"$cfg\"."
    echo "    Re-run with the same settings (e.g. LASER_C_T=...), or move ~/runs_v2 aside to start a new study."
    exit 1
  fi

  local NODE_PY=fusion_node_v2.py; case "$id" in SW*|F30*|F32*|F33*|F34*) NODE_PY=switch_slam_node.py;; V7*) NODE_PY=switching_node_v7.py;; esac
  $RESTART > $OUT/restart_$tag.out 2>&1
  GPU=$(docker inspect -f '{{.NetworkSettings.Networks.vins_bridge.IPAddress}}' $GPU_C)
  VINS=$(docker inspect -f '{{.NetworkSettings.Networks.vins_bridge.IPAddress}}' $VINS_C)
  for c in $GPU_C $VINS_C; do
    [ "$(docker inspect -f '{{.State.Running}}' $c 2>/dev/null)" = "true" ] || { echo "    container $c is not running after restart (see $OUT/restart_$tag.out; try: docker start $c; docker logs --tail 20 $c), abort"; exit 1; }
  done
  echo "$GPU $VINS" | grep -Eq '^[0-9]+\.[0-9]+\.[0-9]+\.[0-9]+ [0-9]+\.[0-9]+\.[0-9]+\.[0-9]+$' || { echo "    no vins_bridge IPs after restart (got: $GPU $VINS), abort"; exit 1; }
  docker exec $GPU_C bash -c "mkdir -p /root/thr; pkill -9 -f '[s]witching_node'; pkill -9 -f '[f]usion_node_v2'; pkill -9 -f '[s]witch_slam_node'; pkill -9 -f '[k]eyframe_recorder'; pkill -9 -f '[l]io_bridge'; pkill -9 -f '[g]enz_lio_node'; pkill -9 -f '[i]g_lio_node'; rm -f /root/thr/switching_log_v2_$tag.csv /root/thr/keyframes_$tag.npz /root/thr/aloam.out /root/thr/genz.out /root/thr/iglio.out /root/thr/bridge.out /root/thr/velodyne.out"
  for f in fusion_core.py fusion_node_v2.py still_detect.py guess_status.py switch_slam_core.py switch_slam_node.py switch_slam_detect.py gyro_prior.py imu_prop.py switching_node_v7.py keyframe_recorder.py structure_heading.py lio_bridge.py genz/make_genz_config.py; do
    docker cp $FUSION_DIR/$f $GPU_C:/root/thr/ || { echo "    docker cp $f failed"; exit 1; }
  done
  [ "$FRONT" = iglio ] && { docker cp $FUSION_DIR/ig_lio/make_iglio_config.py $GPU_C:/root/thr/ || { echo "    docker cp make_iglio_config.py failed"; exit 1; }; }
  if [ -n "${EXTRINSIC_YAML:-}" ]; then
    docker cp "$EXTRINSIC_YAML" $GPU_C:/root/thr/$(basename "$EXTRINSIC_YAML") || { echo "    docker cp extrinsics failed"; exit 1; }
  fi
  start_stack
  docker exec -d -e ROS_IP=$GPU $(envflags "$cfg") $NODE_EXTRA ${GIT:+-e IMU_TOPICS=$GIT} -e RUN_TAG=$tag $GPU_C \
    bash -c "$ROS1 && cd /root/thr && python3 -u $NODE_PY > /root/thr/node_$tag.out 2>&1"
  sleep 8
  docker exec $GPU_C head -3 /root/thr/node_$tag.out | tee $OUT/node_head_$tag.txt
  docker exec $GPU_C grep -q "FUSION_MODE=" /root/thr/node_$tag.out || { echo "    node did not start (see node_$tag.out), abort"; docker exec $GPU_C cat /root/thr/node_$tag.out; exit 1; }
  if [ $RECORD_KF = 1 ]; then
    docker exec -d -e ROS_IP=$GPU -e RUN_TAG=$tag $GPU_C \
      bash -c "$ROS1 && cd /root/thr && python3 -u keyframe_recorder.py > /root/thr/kf_$tag.out 2>&1"
    sleep 4
    docker exec $GPU_C grep -q "keyframe_recorder listening" /root/thr/kf_$tag.out || { echo "    keyframe_recorder did not start, abort"; docker exec $GPU_C cat /root/thr/kf_$tag.out; exit 1; }
  fi

  local PLAYOPT=""; [ $SMOKE = 1 ] && PLAYOPT="-u ${SMOKE_SECS:-70}"; [ -z "$PLAYOPT" ] && [ -n "$PLAY_DUR" ] && PLAYOPT="-u $PLAY_DUR"
  docker run --rm --network vins_bridge -v "$BAG_DIR":/bags:ro -e ROS_MASTER_URI=http://$GPU:11311 \
    --entrypoint bash ros:noetic -c "export ROS_IP=\$(hostname -i); source /opt/ros/noetic/setup.bash; rosbag play --clock -q -r ${PLAY_RATE:-1.0} $PLAYOPT $BAGS" \
    > $OUT/player_$tag.out 2>&1
  sleep 6
  docker exec $GPU_C bash -c "pkill -INT -f '[f]usion_node_v2'; pkill -INT -f '[s]witch_slam_node'; pkill -INT -f '[s]witching_node_v7'; pkill -INT -f '[k]eyframe_recorder'"; sleep 6
  if [ $RECORD_KF = 1 ]; then
    docker cp $GPU_C:/root/thr/keyframes_$tag.npz $OUT/ && echo "    keyframes saved: $OUT/keyframes_$tag.npz ($(du -h $OUT/keyframes_$tag.npz | cut -f1))" \
      || echo "    WARNING: no keyframe file (see kf_$tag.out)"
    docker cp $GPU_C:/root/thr/kf_$tag.out $OUT/ 2>/dev/null
  fi
  docker cp $GPU_C:/root/thr/switching_log_v2_$tag.csv $OUT/ || { echo "    no log produced"; return 1; }
  docker cp $GPU_C:/root/thr/node_$tag.out $OUT/node_$tag.out 2>/dev/null
  # only this run's stage logs (a stale aloam.out of an earlier A-LOAM run is ~700 MB and must not be copied for GenZ runs)
  local outs="aloam velodyne"; [ "$FRONT" = genz ] && outs="velodyne genz bridge"; [ "$FRONT" = iglio ] && outs="velodyne iglio bridge"
  for c in $outs; do docker cp $GPU_C:/root/thr/$c.out $OUT/${c}_$tag.out 2>/dev/null; done
  for c in ft vins; do docker cp $VINS_C:/root/thr/$c.out $OUT/${c}_$tag.out 2>/dev/null; done
  local rows=$(($(wc -l < $OUT/switching_log_v2_$tag.csv) - 1))
  if [ $SMOKE = 1 ]; then
    echo "    log rows in ${SMOKE_SECS:-70} s of bag: $rows (expect a few hundred)"
    if [ "$rows" -lt 10 ] && [ "$LIO" = 1 ]; then
      echo "    NO ROWS. Last lines of each stage (velodyne converter, GenZ-LIO, bridge):"
      for c in $outs; do echo "    --- $c"; tail -n 6 $OUT/${c}_$tag.out 2>/dev/null | sed 's/^/    /'; done
    fi
    python3 - "$OUT/switching_log_v2_$tag.csv" <<'PY'
import sys, pandas as pd
L = pd.read_csv(sys.argv[1]); print("    modes:", L["mode"].value_counts().to_dict())
print("    VINS present in rows:", int(L["v_px"].notna().sum()), "| Hessian present:", int(L["Hl_00"].notna().sum()))
print("    time looks like sim time:", L["time"].min() > 1.6e9)
t0 = L["time"].min()
for name, x in [("VINS-Mono pose", L.loc[L["v_px"].notna(), "time"]), ("FUSED row", L.loc[L["mode"] == "FUSED", "time"])]:
    print("    first %-14s %s" % (name, "%.1f s after the first mapped scan" % (x.min() - t0) if len(x) else "never"))
print("    expect: VINS-Mono from ~20 s into the bag, FUSED about 20 s later (F1/F2/F3 only; WARMUP before that)")
PY
    return 0
  fi
  if [ "$SCORER" = multifloor ]; then
    (cd $OUT && python3 "$ATE" --gt "$GT" --fmt switch switching_log_v2_$tag.csv) > $OUT/ate_$tag.txt 2>&1
  elif [ "$SCORER" = xy ]; then      # Handheld: GPS reference, horizontal error only (handheld/score_run_xy.py)
    (cd $FUSION_DIR && python3 handheld/score_run_xy.py --gt "$GT" --log $OUT/switching_log_v2_$tag.csv) > $OUT/ate_$tag.txt 2>&1
  elif [ "$SCORER" = hilti ]; then   # Hilti 2022: ATE of the IMU pose as the official script does it (hilti/score_run_hilti.py)
    (cd $FUSION_DIR && python3 hilti/score_run_hilti.py --gt "$GT" --log $OUT/switching_log_v2_$tag.csv --extrinsics "$EXTRINSIC_YAML" --est-out $OUT/est_imu_$tag.txt) > $OUT/ate_$tag.txt 2>&1
  else
    (cd $FUSION_DIR && python3 score_run.py --gt "$GT" --log $OUT/switching_log_v2_$tag.csv) > $OUT/ate_$tag.txt 2>&1
  fi
  local ct=$(cval "$cfg"); [ -z "$ct" ] && ct=1e-3
  (cd $FUSION_DIR && python3 fusion_summary.py --log $OUT/switching_log_v2_$tag.csv --gt "$GT" --c-t $ct $SUMMARY_EXTRA) > $OUT/summary_$tag.txt 2>&1
  local full=$(grep "full span of this run" $OUT/ate_$tag.txt | sed -E 's/.*RMSE = *([0-9.]+) m *Max = *([0-9.]+).*/\1,\2/')
  echo "    rows=$rows  full-span ATE (RMSE,max) = $full"
  if [ $rows -lt $MIN_ROWS ]; then
    echo "    FAILED: fewer than $MIN_ROWS rows - not added to results_index.csv"
    echo "$tag,\"$cfg\",$rows,$(date +%F_%T)" >> $OUT/failed_runs.csv
  else
    echo "$tag,\"$cfg\",$rows,$full,$(date +%F_%T)" >> "$RES"
  fi
  tail -3 $OUT/ate_$tag.txt
}

for id in "${SEL[@]}"; do for r in $(seq ${RUN_START:-1} $(( ${RUN_START:-1} + REPEAT - 1 ))); do run_one $id $r; done; done
echo "done $(date +%T). Index: $RES"
