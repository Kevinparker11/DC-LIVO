# Cloud build of the stock baselines (8 Dec 2026)

`setup_cloud.sh` builds stock LIO-SAM (0be1fbe) and LVI-SAM (0d822f6) on a machine without Docker or apt, from the same
upstream commits and the same patch files as the laptop images. Built and start-checked on 8 Dec in a cloud session
(all 11 nodes start; no missing libraries). Not yet run on data: the SubT-MRS bags are on Google Drive, which that session
could not reach.

## Differences from the laptop images (must be stated if runs from here are reported)
| | Laptop image (ros:noetic, Ubuntu 20.04) | Cloud build |
|---|---|---|
| Compiler | GCC 9.4 | GCC 11.4 (conda-forge) |
| GTSAM | 4.0.3 | 4.0.3 from source, same flags |
| Ceres | 1.14 | 2.0 (2.2 removed LocalParameterization, which VINS needs) |
| OpenCV / PCL / Eigen / Boost | 4.2 / 1.10 / 3.3.7 / 1.71 | 4.11 / 1.14 / 3.4.0 / 1.86 |
| CPU | Ryzen 5 5600H, 6 cores | 2 vCPU Xeon 2.1 GHz, 7 GB RAM |

The paper ran in real time on an i7-1165G7 (4 cores). Replaying at 1.0x on 2 vCPUs gives the methods less compute per
second of data than the paper's machine, so dropped scans and frames are likely. Runs from here are a separate row, never
pooled with the laptop runs in one cell.

Build-environment flags only (no source change): `build_env.sh` re-adds conda's include folder, because both CMakeLists
overwrite CMAKE_CXX_FLAGS; `CMAKE_POLICY_VERSION_MINIMUM=3.5` for CMake 4; empy 3.3.4 for message generation.
