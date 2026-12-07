# Common catkin flags for the cloud build (environment only, no source change):
# LIO-SAM/LVI-SAM CMakeLists overwrite CMAKE_CXX_FLAGS, which drops conda's -isystem $PREFIX/include, so it is re-added here.
CATKIN_FLAGS="-DCMAKE_BUILD_TYPE=Release -DCMAKE_POLICY_VERSION_MINIMUM=3.5 -DGTSAM_DIR=/home/claude/gtsam403/lib/cmake/GTSAM -DCMAKE_PREFIX_PATH=/home/claude/gtsam403;/home/claude/mamba/envs/lvi -DCMAKE_CXX_STANDARD_INCLUDE_DIRECTORIES=/home/claude/mamba/envs/lvi/include -DCMAKE_C_STANDARD_INCLUDE_DIRECTORIES=/home/claude/mamba/envs/lvi/include"
