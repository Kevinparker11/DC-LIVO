# Hilti SLAM Challenge 2022 as a held-out test of F35 (written 1 Dec 2026, before any bag was downloaded or run)

Why this file exists: the rules below are fixed now so that no result can change them. If a rule has to change, the change is written here with its date before the next run, and any run made before the change is reported as made under the old rule.

## What is being tested
The final version F35 (repo F26) with its constants frozen, on a site, a robot rig and a LiDAR it has never seen: handheld Phasma stick, Hesai PandarXT-32 LiDAR, Sevensense Alphasense Core cameras and IMU. Front end only, no loop closure. Everything else in this repo was developed on Ouster/Velodyne 16-line data.

## Frozen (nothing here may be changed after seeing a Hilti result)
All constants of Table 4.4 of the report: cT = 0.03, rotation check 2 s / 10 s (0.402 / 0.585 rad), VIO-trust 0.157 (5 s: 0.277), jump rule 1 m / 0.5 rad, 20 s warm-up, status thresholds 0.12 / 0.27 / 0.48, SAH 0.25 deg per scan, mapping-guess guard.

## Allowed, sensor-specific changes (each listed in `fusion_v4/hilti/README.md` and in the paper)
1. A-LOAM scan-line layout for the XT32 (`aloam_32line_layout.patch`, the two numbers come from `angle_check.py` run on the bag, not from a data sheet). Applied to F35, stock A-LOAM and A-LOAM alone alike.
2. LiDAR-IMU and camera-IMU extrinsics and the camera model from the supplied calibration files.
3. VINS-Mono IMU noise values from the supplied IMU calibration, or the data sheet if the file has none.
4. `minimum_range`, `mapping_line_resolution` and `mapping_plane_resolution` of A-LOAM are NOT changed unless A-LOAM alone cannot run at all; if they are, the change is made once for all arms and stated.
Anything else that is changed makes the sequence development data, and the report must say so.

## Sequences and scoring
| Tier | Sequences | Ground truth in the public repo | Metric |
|---|---|---|---|
| A (primary) | Exp04, Exp05, Exp06 (construction upper level, easy / easy / medium) | dense, IMU frame (`*_imu.txt`, 1250 to 1500 poses) | full-span ATE RMSE and maximum, `score_hilti.py` (same as the official script) |
| B (secondary, reported apart) | Exp07 long corridor, Exp03 stairs | 6 to 18 surveyed pole-tip points | official evaluator numbers, never put in the same table as tier A |
| C (only if the dense files are on the Hugging Face page) | Exp14, Exp16, Exp18 | not in the GitHub repo; unverified | as tier A |

Tier B has 6 to 17 reference points, so its ATE says little. It is reported because the official benchmark uses it and because corridor and stairs are the degeneracies of this work, not because it supports a claim.

## Arms (each from a full clean restart, one at a time, never in parallel)
F35; stock A-LOAM; A-LOAM alone (F5, through the fusion node); VINS-Mono alone (from the F35 log, valid because VINS-Mono takes no input from the fusion). Three runs each on every tier A sequence. F24 only if time allows.

## Run validity (fixed now)
A run is void and repeated, not scored, only for infrastructure faults: a container or node that died before the first pose, an empty bag mount, or a replay that dropped more than 10 % of the LiDAR messages (count them). A run that fails because the method fails (estimate more than 100 m from the truth, node crash inside the method) is a failed run and is reported as failed, with its number, and is not repeated.

## Reading rules
- One tie band: differences under max(0.1 m, 10 % of the smaller ATE) are ties.
- F35 is "better" on a sequence only if its mean of three is below the baseline mean by more than the tie band and it is lower in at least 2 of 3 paired runs.
- If F35 is worse than stock A-LOAM on a sequence, the paper says so.
- All three of Exp04, Exp05, Exp06 are reported, whatever they show.
- If F35 needs a fix after a Hilti run, the Hilti sequences become development data from that moment and a second, untouched source is needed for a held-out claim.

## Not claimed
Hilti is a construction and building dataset, not manufacturing. The paper calls it an independent held-out benchmark of a different sensor set, not an industrial test. The licence is CC BY-NC-SA 3.0: cite Zhang et al., RA-L 8(1), 2023 and keep derived figures non-commercial under the same licence.

## Addendum 1 (2 Dec 2026, before any run and before any bag but Exp04 was opened)
Nothing above is changed. These points settle things the first version left open, after the calibration files and the Tier C ground truth were read.
- Tier C: the dense IMU-frame ground-truth files of Exp14 (689 poses), Exp16 (2001) and Exp18 (789) exist on Hugging Face and are downloaded. Tier C is scored like tier A and reported in its own table. The bags are not downloaded yet; Tier C is run only after Tier A is finished.
- Camera of VINS-Mono: cam0 alone (monocular). Kalibr equidistant model mapped to VINS-Mono's KANNALA_BRANDT, camera-IMU extrinsic inverted from T_cam_imu, time offset fixed at the Kalibr value (1.907 ms, not estimated). The tracker, solver and 10 Hz image rate are those of the other sequences.
- IMU noise (item 3 of the allowed changes): the Hilti files hold no noise values. The values come from `allan_imu.py` run on the supplied `imu_noise_calibration.bag`, and the source is written into the config. If that recording is too short to show a random walk, the white-noise terms still come from it and the random-walk terms keep the values of the other sequences' configs (acc_w 4e-5, gyr_w 2e-6), stated as an assumption in the paper. If the bag cannot be used at all, the data-sheet noise densities of the Bosch BMI085 are used (gyroscope 0.014 deg/s/sqrt(Hz) = 2.44e-4 rad/s/sqrt(Hz), accelerometer 120 ug/sqrt(Hz) = 1.18e-3 m/s^2/sqrt(Hz), read from a preliminary copy of the data sheet) with the same random-walk values.
- Parameters of A-LOAM other than the scan-line layout are those of the GEODE launch file (`minimum_range` 0.3, mapping resolutions 0.2 and 0.4), which were not tuned for Hilti.
- Two data checks happen before the first scored run, because A-LOAM silently assumes them: `gravity_check.py` (LiDAR z axis points up, as the extrinsic says) and `spin_check.py` (azimuth falls with time). If the second shows the opposite direction, the fix is written here, with the date, and applied to every arm before any scored run.
- The patched scan registration is built in a separate workspace (`build_aloam_xt32.sh`); the installed A-LOAM used for every earlier result is not changed.
- A run that gives fewer than half of the scans a 10 Hz LiDAR produces over the ground-truth span is listed in `failed_runs.csv` and counts as a failed run (it is not repeated) unless the replay fault rule above applies.
- Stock A-LOAM and A-LOAM alone are scored with the same IMU-pose conversion (`score_run_hilti.py`, prefix `aft_` for stock A-LOAM).

## Addendum 2 (2 Dec 2026, before any run)
The noise bag turned out long enough for some terms and not others (5346 s). The rule of addendum 1 is applied per term: every term `allan_imu.py` identifies is used as measured (acc_n 1.083e-3, gyr_n 1.726e-4, acc_w 1.955e-4); the one it does not identify, gyr_w, keeps 2e-6 of the other sequences' configs. The gravity check (LiDAR z axis 1.4 deg from up) and the spin check (azimuth falls with time) both passed on Exp04, so neither needs a fix.

## Addendum 3 (2 Dec 2026, before any run)
Correction of a label in the tier table: the ground-truth file names say Exp04 is "construction upper level easy 2", Exp05 "easy" and Exp06 "hard", not "easy / easy / medium". The sequences and the rules are unchanged; only the difficulty word of Exp06 was wrong. The dense files are named `exp_04_..._imu.txt`, `exp_05_..._imu.txt` and `exp_06_..._imu.txt` in `groundtruth_2022/` of the Hilti GitHub repo.

## Addendum 4 (2 Dec 2026, after the first 70 s smoke test, before any scored run)
The rows of a run log are the mapped scans of A-LOAM, 5 per second (the smoke test gave 350 rows in 70 s), not the 10 scans per second of the sensor. The failed-run threshold of addendum 1 is therefore half of 5 rows per second over the ground-truth span (312 rows for Exp04), not half of 10. The scan count for the replay-drop rule (10 %) is still counted on the 10 Hz `/hesai/pandar` messages.

## Addendum 5 (2 Dec 2026, after the first smoke test, before any further diagnosis)
First 70 s smoke test on Exp04 at replay 0.5: A-LOAM ran (path 41.6 m, end point 1.9 m from the start); VINS-Mono started at 5.1 s, diverged to hundreds of metres within 15 s and was restarted by its own failure detection four times, so no FUSED row appeared. The log also fell behind the replay: 12 rows in 22 s around 28 to 50 s of bag time, where 5 per second are expected. Rules fixed now, so the diagnosis cannot steer the result:
- The replay rate is infrastructure and may be lowered for all arms (earlier sequences used 0.33 and 0.5). A run that lags the replay is void under the replay rule.
- A fault in the setup (extrinsic, camera model, topic, time offset, a bug in a converter) is fixed and stated.
- A change of the VINS-Mono noise values, tracker settings or solver settings after looking at a Hilti result is tuning on Hilti. The sequence it was tuned on becomes development data from then on, and the report says so.
- If VINS-Mono still fails with a faithful setup and a replay that keeps up, that is a result. It is reported as a failure of VINS-Mono alone; F35 then relies on the LiDAR, as its design does when VINS-Mono is lost.

## Addendum 6 (2 Dec 2026, correction of addenda 4 and 5, before any scored run)
Addenda 4 and 5 said a log gets 5 rows per second. That was wrong. `mapping_skip_frame` is 1, so A-LOAM maps every scan and a run that keeps up gives 10 rows per second; the 5 per second seen at replay 0.5 was the log lagging behind the replay. The second smoke test at replay 0.25 gave 10.0 rows per second in every 10 s window of the 70 s (699 rows), so 0.25 keeps up. The failed-run threshold is therefore half of 10 rows per second over the ground-truth span (625 rows for Exp04), as first written in `setup_hilti.sh`. Replay 0.25 is used for all arms on Hilti.

## Addendum 7 (2 Dec 2026, before any scored run)
Diagnostic on the first 70 s of Exp04 at replay 0.25, one change between two runs: the camera-IMU extrinsic fixed at the Kalibr value (`estimate_extrinsic: 0`) against refined by VINS-Mono around the Kalibr value (`estimate_extrinsic: 1`).
- Fixed: VINS-Mono ran away in both runs at the same moment (8.4 s), 5 restarts, no FUSED row (replays 0.5 and 0.25).
- Refined: no failure, largest step between rows 0.50 m, 447 FUSED rows, first FUSED row at 25.2 s. One run.
- The refined extrinsic differs from the Kalibr one by 0.65 deg in rotation (axis mostly along the IMU z axis) and 2.8 cm along the IMU z axis (x and y within 2 mm). These are small calibration differences, so this result does not show that the supplied calibration is wrong; the extra freedom may be absorbing some other mismatch (time offset, noise values). Which one is not known and is not investigated further.
Decision, fixed now: every Hilti arm and sequence uses `estimate_extrinsic: 1` with the Kalibr value as starting point (`make_hilti_config.py` default). No number is taken from the Hilti data. Because this setting was found by looking at Exp04, **Exp04 is development data for the VINS-Mono setting** and is reported as such. The held-out sequences of tier A are Exp05 and Exp06; tiers B and C are unchanged. The constants of F35 stay frozen. VINS-Mono alone is taken from the F26 logs with the same setting.
If the refined setting fails on Exp05 or Exp06, that is reported as the result and not repaired.

## Addendum 8 (2 Dec 2026, after the first F26 run on Exp05, before any decision about it)
Seen: F26 run 1 on Exp05 (replay 0.25): ATE RMSE 7.66 m, maximum 11.74 m, ground-truth path 70 m; the estimate's path is 219 m (3.1 times the truth) although the net displacement per 10 s window mostly matches. The log has 1113 of about 1246 rows, between 8.2 and 9.5 per second in most windows, so A-LOAM mapping fell behind the replay by about 11 %. `range_check.py` on the Exp05 bag: 27.4 % of the points of a scan lie within 0.3 m of the sensor, 47.7 % within 1 m, spread over all directions. Nothing was changed after this run; this addendum fixes what may be changed and when.
- Replay: a run whose log has fewer than 9.5 rows per second on average over the ground-truth span (about 95 %, so 1184 rows for Exp05) is void for lagging and is repeated at a lower replay rate, for all arms alike. The replay rate is infrastructure.
- Sensor-fixed points: `range_check.py` also reports which close points stay where they are in the sensor frame between scans 1 s and 3 s apart (housing, mount, operator, pole). Rule, decided now and applied mechanically from that table, not from any ATE: if the points between 0.3 m and T are mostly sensor-fixed, `minimum_range` of A-LOAM is raised to the smallest T in {0.5, 1.0, 1.5, 2.0 m} for which fewer than 2 % of the points beyond T are sensor-fixed at both lags. Otherwise it is not changed. If raised, it is raised for every arm (F35, A-LOAM alone, stock A-LOAM) and every sequence, and the reason is stated.
- Consequence if it is raised: that is a change made after seeing Hilti results. Exp04 and Exp05 are then development data (Exp04 already is for VINS-Mono); the held-out set is Exp06 plus tier C (Exp14, Exp16, Exp18, dense ground truth, bags still to download) and tier B. No claim of better or worse than stock A-LOAM is made from Exp04 or Exp05.
- Nothing about F35's constants changes in any case.

## Addendum 9 (2 Dec 2026, refinement of the measurement of addendum 8, before any decision)
The first output of the sensor-fixed check could not be used as the rule of addendum 8 intended. Points beyond 3 m, which cannot be part of the sensor, still showed 33 % (1 s apart) and 18 % (3 s apart) "staying in place", because the operator often stands still and then the whole scene stays put. A criterion of "fewer than 2 % stay put" can then never be met. The check was changed to the thing the rule meant: only scan pairs in which the sensor moved are used (at most 5 % of the points beyond 5 m stay in place), lags of 3 s and 5 s. The rule of addendum 8 is otherwise unchanged and is applied to this table.
Disclosure: from the first output, taking the band 0.3 m to 1 m on its own, about 60 to 75 % of its points stayed in place against a baseline of 18 to 33 % for far points, so the raised minimum range will probably be triggered. That reading comes from the point cloud, not from any ATE; the rule decides, not that estimate.
Also seen, and not acted on: the fused trajectory of Exp05 run 1 has steps of median 0.113 m and 90th percentile 0.54 m between rows, against 0.048 m and 0.13 m in the ground truth (smoothness of consecutive steps 0.41 against 0.93).

## Addendum 10 (2 Dec 2026, result of the check of addendum 9 and the decision it forces)
Exp05, 60 s of the bag, 59806 points per scan, scan pairs in which the sensor moved (19 of 29 at 3 s, 20 of 28 at 5 s). Share of the points beyond T that stay in place in the sensor frame, 3 s / 5 s apart:
T = 0.3 m: 13.3 % / 10.3 %;  T = 0.5 m: 1.5 % / 0.8 %;  T = 1.0 m: 1.1 % / 0.7 %;  T = 1.5 m: 0.9 % / 0.6 %;  T = 2.0 m: 0.7 % / 0.5 %.
Rule of addendum 8: the smallest T in {0.5, 1.0, 1.5, 2.0} m with under 2 % at both lags. That is T = 0.5 m. The decision is minimum_range = 0.5 for the Hilti launch file (setup_hilti.sh), for every arm, because the stock A-LOAM arm uses the same launch file with only the remap removed. Nothing else is changed by this addendum.
Correction of the disclosure in addendum 9: the expectation there that a range of about 1 m might be needed was wrong. The sensor-fixed structure sits in the band 0.3 to 0.5 m (25 % of all points are closer than 0.3 m, 14 % lie between 0.3 and 0.5 m); the band 0.5 to 1 m moves with the scene.
Status: this is a change made after seeing Exp05, that is tuning. Exp04 and Exp05 are development data. Exp06 and the tier B and C sequences are untouched and stay held out. Not decided yet: the replay rate (infrastructure), to be fixed before Exp06 is run.

## Addendum 11 (2 Dec 2026, Exp05 run with the settings of addendum 10, development data)
F26 on Exp05 with minimum_range 0.5 and replay rate 0.2: 1123 rows, RMSE 7.865 m, max 16.524 m, median 5.427 m (GT path 70.0 m over 124 s). Run 1 (minimum_range 0.3, rate 0.25) gave 1113 rows, RMSE 7.664 m, max 11.739 m. The larger minimum range did not improve the error (one run each, the run-to-run spread on this sequence is not known). The raised minimum range is therefore not shown to be the cause of the failure and is kept only because the rule of addendum 8 set it.
Row count: 1123 is below the 1184 of addendum 8, so this run is also void as a score. The rows did not increase when the replay rate went from 0.25 to 0.2 (1113 to 1123), so a slow replay is not what limits the rows. The reason is to be found before the rate is changed again. Exp05 stays development data.

## Addendum 12 (3 Dec 2026, what was found about the dropped scans on Exp05, development data)
Exp05, F26, minimum_range 0.5, replay rate 0.2: the bag holds 1248 scans; 1123 were mapped and 125 were dropped by A-LOAM's mapping step ("drop lidar frame in mapping"), 0 unsynchronised. Mapping time per frame: mean 173 ms, maximum 467 ms, none over 500 ms; it rises from 56 ms to 310 ms as the map grows to about 730k corner and 630k surface points. Drops per block of 90 mapped frames: 4 to 9, except 28 (about 50 to 60 s) and 31 (about 70 to 80 s). These are the two stretches in which the A-LOAM trajectory travels far more than the ground truth (12.8 against 9.4 m and 12.7 against 5.7 m). This is one run and the link is not shown to be causal.
Bag timing (bag_timing.py): all 1248 scans arrive evenly, receive time equals header stamp, no scan arrives less than 30 ms after the previous one and no gap exceeds 0.102 s. The drops are therefore not caused by bunched arrival in the bag.
The row-count rule of addendum 8 (void below 1184 rows) is not kept as the validity test, because the drop count did not change with the replay rate (135 at 0.25, 125 at 0.2) and A-LOAM drops frames in mapping by design. It will be replaced by a rule fixed before Exp06 is run, after the test below.
Test to be run next, on Exp05 only: the same run at replay rate 0.1. Reading, fixed now: if the drops disappear and the error falls clearly, the dropped frames matter and the replay rate becomes part of the setup for every arm; if the drops disappear and the error stays, the drops are not the cause; if the drops stay, they come from something other than replay speed.

## Addendum 13 (3 Dec 2026, result of the test of addendum 12, Exp05, development data)
F26, minimum_range 0.5, replay rate 0.1 (22 min): 1247 rows of 1248 scans (one dropped), RMSE 7.970 m, max 11.937 m, mean 7.556 m, median 7.514 m. Compared with 7.865 m at rate 0.2 (125 drops) and 7.664 m at rate 0.25 with minimum_range 0.3 (135 drops).
Reading fixed in addendum 12, third outcome: the drops disappeared and the error stayed. The dropped mapping frames are not the cause of the error on Exp05. The replay rate is infrastructure and is fixed at 0.25 for all arms (about 10 min per run); a run is reported with its drop count and is not voided for it. The row-count rule of addendum 8 is withdrawn for this reason, before any held-out sequence has been run.
Not explained: A-LOAM alone is about as wrong as the fused result (rigid RMSE 7.46 m, path 112.9 m against 70.0 m of ground truth) and the error does not depend on minimum_range or on replay rate. Exp05 remains development data.

## Addendum 14 (3 Dec 2026, settings frozen before Exp06 is run)
Exp06 (construction, "hard") has not been opened, run or looked at in any form before this addendum. Everything below is fixed now and is not changed after the first Exp06 result, whatever it is.
Setup: XT32 line layout patch (vertical_angle_min -16.127, step 1.000), minimum_range 0.5 (addendum 10), mapping resolutions 0.2 / 0.4 (the A-LOAM authors' own 32-line values, checked in their HDL_32 launch file), estimate_extrinsic 1 (addendum 7), IMU noise from the Allan deviation of the supplied noise bag with the gyroscope random walk fallback 2.0e-6 (addendum 2), cam0 only, replay rate 0.25, no scan filtering.
Arms, three runs each: F26 (the final method, called F35 in the report); F5 (LiDAR only through the same node, A-LOAM taking its initial guess from the node pose); stock A-LOAM (the remap removed, initial guess from A-LOAM's own odometry, scored from the aft_ column with the same official-style scorer); VINS-Mono alone, taken from the F26 logs (v_ columns), no extra runs.
Reporting: rigid ATE of the IMU pose against the dense ground truth, every run, mean and spread over the three runs, the number of mapped frames and dropped frames of each run. A run is not voided for dropped frames (addendum 13). A run that crashes (rows below the minimum, failed_runs.csv) is repeated with the same settings and the crash is reported. Large errors and failures are reported as they are.
Expectation, written before the run: Exp04 and Exp05 gave 5 to 8 m for every A-LOAM based arm, and Exp06 is the hardest of the three, so the A-LOAM based arms may fail. No outcome is assumed.
The stock A-LOAM runner (stock_aloam/run_stock_aloam.sh) is changed only so that, for a sequence whose seq.env sets SCORER=hilti, the aft_ pose is scored with hilti/score_run_hilti.py; nothing else in it changes.

## Addendum 15 (3 Dec 2026, first runs on Exp06 and a correction to addenda 12 and 13)
Exp06, first run of each arm, settings of addendum 14 (single runs, spread not yet known):
F26: 1494 rows, RMSE 8.110 m, max 18.762 m, median 5.699 m (GT path 93.2 m, 1499 reference poses).
stock A-LOAM (aft_ column, remap removed): 1507 rows, RMSE 2.753 m, max 5.500 m, median 2.105 m.
Correction. Addenda 12 and 13 and the text around them call the aft_ pose of an F26 log "A-LOAM alone". That is wrong. In the F26 and F5 runs the mapping step of A-LOAM takes its initial guess from the node pose (remap /laser_odom_to_init to /switch_fused_pose in hilti_aloam.launch), so the aft_ column of those logs depends on the fusion node. Only the stock runs (remap removed) show A-LOAM alone. The conclusion drawn on Exp05 that "the A-LOAM front end is unstable and the error does not depend on the fusion" is withdrawn: Exp05 has no stock run yet, and the Exp06 stock result (2.75 m) points the other way. What addenda 12 and 13 do show stays valid: dropped mapping frames, replay rate and minimum_range did not change the F26 error on Exp05.
Status: on Exp06 the final method is worse than stock A-LOAM in the first run. This is reported as it is. Any change to F26 made after this point is a new version and cannot be scored on Exp06, which then becomes development data.

## Addendum 16 (3 Dec 2026, rest of the first runs on Exp06, read only, nothing changed)
First run of each arm, Exp06, settings of addendum 14 (single runs): stock A-LOAM 2.753 / 5.500 m (RMSE / max); F5 6.155 / 11.465 m; F26 8.110 / 18.762 m. From the F26 log of the same run: fused pose 8.110 m, A-LOAM scan-to-map pose (aft_) 7.993 / 17.426 m, VINS-Mono alone 102.915 / 257.797 m (1469 poses, it diverged).
What F5 is: PREDICT_WITH_VINS=0, so the initial guess handed to A-LOAM's mapping is the last pose with no motion (fusion_node_v2.py, header comment); it is the no-motion ablation of the thesis and not a stock run. It is therefore not a test of the node feedback alone, as was written in the previous message; the stock runs, which use A-LOAM's own scan-to-scan odometry, are the only A-LOAM-alone result.
Mode timeline of F26 run 1 on Exp06 (smoke_diag.py): WARMUP from 0.1 s to 32.6 s with two short VO_FAIL spells at 12 s; FUSED 32.6 to 54.5 s, 74.6 to 77.6 s and 97.9 to 122.8 s (about 50 s of 151 s); VO_FAIL at VINS steps of 2.06, 1.53 and 1.78 m (54.5, 77.6 and 122.8 s) and again several times after 131 s. The guard therefore fired on the large VINS jumps; whether smaller VINS errors reached the scan-to-map guess is not yet read from the log (guess_kind column).
The Exp06 result so far: the final method is worse than stock A-LOAM (8.11 against 2.75 m, one run each). Runs 2 and 3 of every arm are still to be done under addendum 14.
