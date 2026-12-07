#!/bin/bash
# Rebuild the stock LIO-SAM and LVI-SAM baselines without Docker or apt (cloud session, 8 Dec 2026).
# ROS Noetic from RoboStack (conda), GTSAM 4.0.3 from source (same version as the laptop images), same upstream commits and
# the same patch files as fusion_v4/stock_liosam and fusion_v4/stock_lvisam. No source change beyond those patches.
set -e
R=/home/claude; P=$(cd "$(dirname "$0")/.." && pwd)
export MAMBA_ROOT_PREFIX=$R/mamba
curl -sL -o $R/tools/micromamba https://github.com/mamba-org/micromamba-releases/releases/latest/download/micromamba-linux-64 && chmod +x $R/tools/micromamba
$R/tools/micromamba create -y -n lvi -c robostack-noetic -c conda-forge python=3.11 ros-noetic-ros-base ros-noetic-pcl-ros \
  ros-noetic-cv-bridge ros-noetic-image-transport ros-noetic-velodyne-pointcloud ros-noetic-tf ros-noetic-tf-conversions \
  ros-noetic-rosbag ros-noetic-robot-state-publisher ros-noetic-xacro ros-noetic-nav-msgs ros-noetic-visualization-msgs \
  ros-noetic-compressed-image-transport ros-noetic-image-transport-plugins catkin_tools "ceres-solver=2.0" \
  "gxx_linux-64=11" "gcc_linux-64=11" "empy=3.3.4" cmake ninja make opencv numpy scipy pyyaml
eval "$($R/tools/micromamba shell hook -s bash)"; micromamba activate lvi
git clone --depth 1 --branch 4.0.3 https://github.com/borglab/gtsam.git $R/gtsam-src
cmake -S $R/gtsam-src -B $R/gtsam-src/build -G Ninja -DCMAKE_POLICY_VERSION_MINIMUM=3.5 -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX=$R/gtsam403 -DGTSAM_BUILD_WITH_MARCH_NATIVE=OFF -DGTSAM_USE_SYSTEM_EIGEN=ON -DGTSAM_BUILD_UNSTABLE=ON \
  -DGTSAM_BUILD_TESTS=OFF -DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF -DGTSAM_BUILD_TIMING_ALWAYS=OFF -DGTSAM_BUILD_PYTHON=OFF \
  -DGTSAM_WITH_TBB=OFF -DCMAKE_PREFIX_PATH=$CONDA_PREFIX
cmake --build $R/gtsam-src/build -j2 && cmake --install $R/gtsam-src/build
source $CONDA_PREFIX/setup.bash; source "$(dirname "$0")/build_env.sh"
mkdir -p $R/ws_lio/src $R/ws_lvi/src
(cd $R/ws_lio/src && git clone https://github.com/TixiaoShan/LIO-SAM.git && cd LIO-SAM && git checkout 0be1fbe6275fb8366d5b800af4fc8c76a885c869 \
  && git apply $P/stock_liosam/liosam_noetic_build.patch)
(cd $R/ws_lvi/src && git clone https://github.com/TixiaoShan/LVI-SAM.git && cd LVI-SAM && git checkout 0d822f6dcac3378312f6703b4f45829e049f221a \
  && git apply $P/stock_lvisam/lvisam_noetic_build.patch && git apply $P/stock_lvisam/lvisam_extrinsics.patch)
(cd $R/ws_lio && catkin_make -j2 $CATKIN_FLAGS)
(cd $R/ws_lvi && catkin_make -j1 $CATKIN_FLAGS)   # -j2 runs out of memory on a 7 GB machine
