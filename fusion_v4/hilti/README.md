# Hilti SLAM Challenge 2022: held-out test of F35

Rules and sequences: [`docs/protocols/Hilti_Held_Out_Protocol.md`](../../docs/protocols/Hilti_Held_Out_Protocol.md) (fixed before any run). Dataset: <https://hilti-challenge.com/dataset-2022.html>, GitHub (ground truth, official scorer): <https://github.com/Hilti-Research/hilti-slam-challenge-2022>, bags on Hugging Face: `Hilti-Research/hilti-slam-challenge-2022`. Licence CC BY-NC-SA 3.0.

## Requirements check (2 Dec 2026)

| Need | State | Evidence or what is missing |
|---|---|---|
| Bags | **Exp04 only** | On the drive: `exp04_construction_upper_level.bag` (9.8 GB, 125 s). Exp05 (10 GB) and Exp06 (12 GB) are still to download for tier A; Exp07 (11 GB) and Exp03 (21 GB) for tier B. Hugging Face is not reachable from the cloud workspace, the laptop downloads with `curl`. |
| Ground truth, tier A | have | Dense IMU-frame files for Exp04, 05, 06 in the GitHub repo (`~/hilti_gh/groundtruth_2022/`). The Hugging Face copy of Exp04 has 7 surveyed points only; do not use it for tier A. |
| Ground truth, tier C | have | Dense IMU-frame files downloaded from Hugging Face: Exp14 689 poses, Exp16 2001, Exp18 789. Their bags are not downloaded. |
| Official scorer | have | `evaluation-2022/evaluation.py` (needs evo). `score_hilti.py` reproduces its RMSE and maximum to 1e-6 on synthetic dense and sparse cases (`crosscheck_official.py`). Sync window 2 s. |
| Sensors | verified on Exp04 (`bag_facts.py`) | `/hesai/pandar` 10 Hz, frame `PandarXT-32`, 57456 points per scan, fields x y z intensity timestamp ring; `/alphasense/imu` about 400 Hz, frame `imu_sensor_frame`; `/alphasense/cam0..4/image_raw` about 40 Hz, 720x540 mono8. Header stamps equal the bag time. The README of the dataset names the IMU: Bosch BMI085. |
| Calibration files | have | `lidar_calibration.yaml` (T_imu_lidar, quaternion 0.7071068 -0.7071068 0 0, t = -0.001 -0.00855 0.055) and the Kalibr `calib_3_cam{0-1,2,3,4}-camchain-imucam.yaml`. Camera cam0: pinhole + equidistant, 720x540, fu 351.31, fv 351.49, pu 367.85, pv 253.84, timeshift 1.907 ms. Optical axis of cam0 is the IMU +x axis, 5 cm ahead of the IMU. |
| IMU noise | measured 2 Dec 2026 | `allan_imu.py` on `imu_noise_calibration.bag` (5346 s, 399 Hz, 2.13 M samples): acc_n 1.083e-3, gyr_n 1.726e-4, acc_w 1.955e-4; gyr_w is not identified (the curve of the gyroscope has not turned up by 594 s, the longest cluster used). gyr_w keeps 2e-6 of the other sequences' configs (protocol addendum 1). Data sheet for comparison: acc 1.18e-3, gyro 2.44e-4. |
| VINS-Mono config | written, offline-tested; setting fixed 2 Dec 2026 | `make_hilti_config.py`: Kalibr equidistant to KANNALA_BRANDT, T_cam_imu inverted to the camera pose in the IMU, td fixed at the Kalibr time shift. With the extrinsic fixed VINS-Mono diverged on Exp04; with `estimate_extrinsic: 1` (refine around the Kalibr value, now the default) it ran stably in the 70 s test. Exp04 is therefore development data for this setting (protocol addendum 7); Exp05 and Exp06 are the held-out tier A. |
| LiDAR-IMU extrinsic vs gravity | verified on Exp04 | `gravity_check.py`: mean of 1198 IMU samples gives up = (0.024, 0.004, -1.000), |a| 9.71; the LiDAR z axis is 1.4 deg from up. The extrinsic is read the right way round; the `gravity` entry of the calibration file is not about this bag. |
| A-LOAM on the XT32 | patch checked, not yet built | `aloam_32line_layout.patch` applies to the installed `/root/catkin_ws/src/A-LOAM` (identical to the `ws_aloam_pristine` copy). `build_aloam_xt32.sh build` compiles it into a separate workspace and leaves the installed A-LOAM untouched. |
| Line angles of the XT32 | verified on Exp04 (`angle_check.py`, 30 scans) | 32 lines, spacing 1.000 deg, lowest -16.127 deg: `scan_line` 32, `vertical_angle_min` -16.127, `vertical_angle_step` 1.000. |
| Spin direction | verified on Exp04 | `spin_check.py`, 10 scans: azimuth swing -6.28 rad in 0.100 s (-62.8 rad/s), clockwise from above, the Velodyne convention A-LOAM assumes. |
| Setup script | written, dry-run with a stub docker only | `setup_hilti.sh <exp>`: configs, A-LOAM launch with the XT32 layout and `/hesai/pandar`, `seq.env` with `SCORER=hilti`. One bag per folder is needed because `run_fusion_study.sh` plays every `.bag` of the folder. |
| Scoring in the runner | written, offline-tested | `SCORER=hilti` branch of `run_fusion_study.sh` calls `score_run_hilti.py`: LiDAR pose to IMU pose with the real extrinsic, then the official ATE. Stock A-LOAM: `score_run_hilti.py --prefix aft_`. |
| Disk | tight | About 11 GB free on the laptop; bags stay on the drive. |
| Replay | untested | Five camera streams are published; only LiDAR, IMU and cam0 are used. First smoke test at half speed. |

## Files

| File | Role |
|---|---|
| `score_hilti.py` | the official ATE (nearest stamp within 2 s, one rigid alignment, no scale; pole-tip offset for sparse files) |
| `score_run_hilti.py` | scores a run log: LiDAR pose to IMU pose, then `score_hilti.py`; prints the line `run_fusion_study.sh` parses |
| `crosscheck_official.py` | proves the scorer against the official script (needs evo and the Hilti clone) |
| `log_to_tum.py` | `fused_`, `aft_` or `v_` pose of a run log to a TUM file of the IMU frame |
| `make_hilti_config.py` | calibration files to the VINS-Mono config and the fusion extrinsics file; no default IMU noise |
| `allan_imu.py` | the four IMU noise values from a static recording; says "not identified" when the record is too short |
| `aloam_32line_layout.patch`, `angle_check.py` | the XT32 layout, from the data |
| `build_aloam_xt32.sh` | checks and builds the patched scan registration in a separate workspace |
| `spin_check.py`, `gravity_check.py` | two read-only checks of the bag against assumptions of A-LOAM and of the extrinsic |
| `setup_hilti.sh` | prepares one sequence for `run_fusion_study.sh` |
| `bag_facts.py`, `check_hilti_laptop.sh` | facts of a bag; read-only check of disk, drive, containers, bag and ground truth |
| `test_hilti_tools.py` | thirteen offline tests |

## Next steps, in order

1. Done: gravity, spin, patch built, IMU noise, setup, smoke tests (replay 0.25 keeps up; VINS-Mono stable with `estimate_extrinsic: 1`).
2. Rerun `setup_hilti.sh exp04` (regenerates the config with the default), score the smoke log once as a check of the scoring path (development data).
3. Download Exp05 and Exp06, set them up, then three runs per arm at replay 0.25 (about 10 min a run).
