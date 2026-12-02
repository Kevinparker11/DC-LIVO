# Hilti SLAM Challenge 2022: held-out test of F35

Rules and sequences: [`docs/protocols/Hilti_Held_Out_Protocol.md`](../../docs/protocols/Hilti_Held_Out_Protocol.md) (fixed before any run). Dataset: <https://hilti-challenge.com/dataset-2022.html>, GitHub (ground truth, official scorer): <https://github.com/Hilti-Research/hilti-slam-challenge-2022>, bags on Hugging Face: `Hilti-Research/hilti-slam-challenge-2022`. Licence CC BY-NC-SA 3.0.

## Requirements check (1 Dec 2026)

| Need | State | Evidence or what is missing |
|---|---|---|
| Bags | **not here** | Hugging Face is not reachable from the cloud workspace; 6 to 34 GB each (Exp04 10 GB, Exp05 10 GB, Exp06 12 GB, Exp07 11 GB, Exp03 21 GB). Download on the laptop or desktop to the external drive. |
| Ground truth | partly | In the GitHub repo: dense IMU-frame files for Exp04, 05, 06 only (about 1250, 1250 and 1500 poses); 6 to 18 surveyed points for Exp01, 02, 03, 07, 09, 11, 15, 21. Exp14, 16, 18 are described as dense on the dataset page but their files are not in the GitHub repo: look on Hugging Face. |
| Official scorer | have | `evaluation-2022/evaluation.py` (needs evo). `score_hilti.py` reproduces its RMSE and maximum to 1e-6 on synthetic dense and sparse cases (`crosscheck_official.py`). Note its sync window is 2 s. |
| Sensors | **verified on Exp04** (`bag_facts.py`) | `/hesai/pandar` 10 Hz, frame `PandarXT-32`, 57456 points per scan, fields x y z intensity timestamp ring; `/alphasense/imu` about 400 Hz, frame `imu_sensor_frame`; `/alphasense/cam0..4/image_raw` about 40 Hz, 720x540 mono8. Header stamps equal the bag time on every topic. Bag: 125 s, 9.8 GB, ground truth covers it (dense, 10 Hz). `/Point_name` holds the 7 surveyed points. |
| A-LOAM on the XT32 | **needs the patch** | A-LOAM master's 32-line branch uses the HDL-32E formula `int((angle + 92/3) * 3/4)`, which drops XT32 lines above +10.67 deg and maps the rest to wrong ids (`test_stock_hdl32e_formula_misses_xt32_angles`). `aloam_32line_layout.patch` adds two optional parameters, applies cleanly to HKUST-Aerial-Robotics/A-LOAM master (e51f88c) with `git apply --check`, **not compiled** (no ROS in the cloud workspace). The container's copy of A-LOAM must be checked with `git diff` before applying. |
| Line angles of the XT32 | **verified on Exp04** (`angle_check.py`, 30 scans) | 32 lines, regular, spacing 1.000 deg, lowest line -16.127 deg: `scan_line` 32, `vertical_angle_min` -16.127, `vertical_angle_step` 1.000. |
| VINS-Mono config | **missing** | `make_vins_config.py` reads SubT-MRS files only. A Kalibr converter is not written, because the Hilti calibration file format has not been seen. IMU noise values are also needed. |
| Ground-truth frame | handled | IMU frame. `log_to_tum.py` turns the LiDAR pose of our logs into an IMU pose with the LiDAR-IMU extrinsic. |
| Setup script | missing | `setup_hilti.sh` (like `geode/setup_geode.sh`) still needs the camera-IMU and LiDAR-IMU extrinsics and the camera model from the calibration files, which are not in the bag folder. A-LOAM side is known: topic `/hesai/pandar`, the three layout numbers above. |
| Disk | tight | Laptop has about 6 GB free; bags go on the drive. |
| Replay | untested | Five camera streams: play back only the LiDAR, IMU and one camera topic. |

## Files

| File | Role |
|---|---|
| `score_hilti.py` | the official ATE (nearest stamp within 2 s, one rigid alignment, no scale; pole-tip offset for sparse files) |
| `crosscheck_official.py` | proves the line above against the official script (needs evo and the Hilti clone) |
| `log_to_tum.py` | `fused_`, `aft_` or `v_` pose of a run log to a TUM file of the IMU frame |
| `aloam_32line_layout.patch`, `angle_check.py` | the XT32 layout, from the data |
| `check_hilti_laptop.sh` | read-only check of disk, drive, containers, bag topics and ground truth |
| `test_hilti_tools.py` | six offline tests |

## Next steps, in order

1. Done: Exp04 bag on the drive (`exp04_construction_upper_level.bag`), facts and line angles read. Still to fetch: the calibration files; `BAG=... GTF=... ./check_hilti_laptop.sh`; paste the output.
2. Inside the container: `python3 angle_check.py <bag> <lidar topic>`, then `git apply --check` of the patch in the container's A-LOAM.
3. Write `setup_hilti.sh` and the Kalibr converter from the real files.
4. Smoke test 60 s, then three runs per arm, Exp04, 05, 06.
