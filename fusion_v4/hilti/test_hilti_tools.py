"""Offline tests for the Hilti tools (no ROS, no evo): python3 -m pytest fusion_v4/hilti or python3 test_hilti_tools.py"""
import os
import sys
import tempfile

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import allan_imu as AL
import gravity_check as GC
import angle_check as AC
import log_to_tum as LT
import make_hilti_config as MC
import score_hilti as S
import score_run_hilti as SR
import spin_check as SC

rng = np.random.default_rng(0)


def rot_z(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def make_est(n=400):
    t = np.linspace(1000, 1040, n)
    p = np.column_stack([np.cos(t / 6) * 10, np.sin(t / 6) * 10, t / 20])
    ang = t / 12
    q = np.array([LT.R_to_quat(rot_z(a)) for a in ang])
    return np.column_stack([t, p, q])


def test_dense_perfect_after_rigid_transform():
    est = make_est()
    R, tr = rot_z(0.7), np.array([5., -3, 2])
    ref = est.copy(); ref[:, 1:4] = est[:, 1:4] @ R.T + tr
    r = S.score(est, ref[::2], "x_imu.txt")
    assert r["dense"] and r["rmse"] < 1e-9 and r["matched"] == len(ref[::2])


def test_sparse_uses_tip_offset():
    est = make_est()
    Rm = S.quat_to_R(est[:, 4:8])
    tip = est[:, 1:4] + np.einsum("nij,j->ni", Rm, S.T_TIP)
    ref = np.column_stack([est[::50, 0], tip[::50], np.tile([0, 0, 0, 1.], (len(est[::50]), 1))])
    good = S.score(est, ref, "exp07_long_corridor.txt")
    bad = S.score(est, ref, "x_imu.txt")             # wrong kind of reference: offset not applied
    assert not good["dense"] and good["tip_offset"] and good["rmse"] < 1e-9 and bad["rmse"] > 0.02


def test_no_overlap_stops():
    est = make_est(); ref = est[:5].copy(); ref[:, 0] += 1e5
    try:
        S.score(est, ref, "x_imu.txt")
    except SystemExit:
        return
    raise AssertionError("expected SystemExit")


def test_log_to_tum_applies_extrinsic():
    import pandas as pd
    est = make_est(50)
    df = pd.DataFrame({"time": est[:, 0], "fused_x": est[:, 1], "fused_y": est[:, 2], "fused_z": est[:, 3],
                       "fused_qx": est[:, 4], "fused_qy": est[:, 5], "fused_qz": est[:, 6], "fused_qw": est[:, 7]})
    T = np.eye(4); T[:3, 3] = [0.1, 0, 0.2]
    out = LT.convert(df, "fused_", T)
    R0 = S.quat_to_R(est[:, 4:8])
    want = est[:, 1:4] + np.einsum("nij,j->ni", R0, [0.1, 0, 0.2])
    assert np.allclose(out[:, 1:4], want, atol=1e-9)
    q = out[:, 4:8]; assert np.allclose(np.abs(np.einsum("ij,ij->i", q, est[:, 4:8])), 1, atol=1e-9)


def test_angle_layout_xt32_like():
    lines = np.arange(-16, 15.01, 1.0)                 # 32 lines at 1 deg
    ang = np.concatenate([l + rng.normal(0, 0.02, 800) for l in lines])
    found, amin, step, regular = AC.suggest(ang)
    assert len(found) == 32 and regular and abs(amin + 16) < 0.05 and abs(step - 1.0) < 0.02
    # the scan-line formula of the patch, applied to the same angles, gives lines 0..31 exactly
    ids = (np.floor((ang - amin) / step + 0.5)).astype(int)
    assert ids.min() == 0 and ids.max() == 31


def test_stock_hdl32e_formula_misses_xt32_angles():
    """Why the patch is needed: the stock 32-line formula of A-LOAM drops XT32 lines above +10.67 deg and maps the rest to the wrong ids."""
    lines = np.arange(-16, 15.01, 1.0)
    ids = np.floor((lines + 92.0 / 3.0) * 3.0 / 4.0).astype(int)
    assert (ids > 31).sum() >= 4 and len(set(ids[ids <= 31])) < 32


LIDAR_YAML = """sensors:
  imu:
    extrinsics: {quaternion: [0.0, 0.0, 0.0, 1.0], translation: [0.0, 0.0, 0.0]}
    parent: base_link
  PandarXT-32:
    extrinsics:
      quaternion: [ 0.7071068, -0.7071068, 0, 0 ]
      translation: [ -0.001, -0.00855, 0.055 ]
    parent: imu
"""
CAM_YAML = """cam0:
  T_cam_imu: [[0.006708021451800439, 0.9999264200621176, -0.01010727015365992, -0.04586422589354697],
              [0.002425643641803532, 0.010091197021688258, 0.9999461405473755, 0.012631813183337478],
              [0.9999745590269407, -0.00673217679702115, -0.0023577731969991467, -0.05098782892861867],
              [0.0, 0.0, 0.0, 1.0]]
  camera_model: pinhole
  distortion_coeffs: [-0.03696737352869157, -0.008917880497032812, 0.008912969593422046, -0.0037685977496087313]
  distortion_model: equidistant
  intrinsics: [351.31400364193297, 351.4911744656785, 367.8522793375995, 253.8402144980996]
  resolution: [720, 540]
  rostopic: /alphasense/cam0/image_raw
  timeshift_cam_imu: 0.0019071204237431304
"""


def _write_calib(d):
    open(os.path.join(d, "lidar_calibration.yaml"), "w").write(LIDAR_YAML)
    open(os.path.join(d, "calib_3_cam0-1-camchain-imucam.yaml"), "w").write(CAM_YAML)


def test_lidar_extrinsic_is_the_gravity_consistent_rotation():
    with tempfile.TemporaryDirectory() as d:
        _write_calib(d)
        T = MC.read_lidar_extrinsic(os.path.join(d, "lidar_calibration.yaml"))
    assert np.allclose(T[:3, :3], [[0, -1, 0], [-1, 0, 0], [0, 0, -1]], atol=1e-6)
    assert np.allclose(T[:3, 3], [-0.001, -0.00855, 0.055])


def test_camera_extrinsic_inverse_and_kb_mapping():
    with tempfile.TemporaryDirectory() as d:
        _write_calib(d)
        cam = MC.read_camera(os.path.join(d, "calib_3_cam0-1-camchain-imucam.yaml"), "cam0")
    T_ic = MC.invert(cam["T_cam_imu"])
    assert np.allclose(T_ic @ cam["T_cam_imu"], np.eye(4), atol=1e-12)
    # a point at the camera origin, written in the IMU frame, is the camera translation of VINS-Mono (TIC)
    assert np.allclose((cam["T_cam_imu"] @ np.append(T_ic[:3, 3], 1))[:3], 0, atol=1e-12)
    txt = MC.vins_text(cam, "x.yaml", "t", "/alphasense/imu", (1e-3, 1e-4, 1e-5, 1e-6), "unit test", "cam0")
    assert "model_type: KANNALA_BRANDT" in txt and "k2: -0.03696737352869157" in txt and "k5: -0.0037685977496087313" in txt
    assert "mu: 351.31400364193297" in txt and "u0: 367.8522793375995" in txt and "td: 0.0019071204237431304" in txt
    assert "estimate_extrinsic: 1" in txt and "acc_n: 0.001" in txt and "# IMU noise source: unit test" in txt and "image_width: 720" in txt


def test_config_needs_noise_and_rejects_bad_rotation():
    import subprocess
    with tempfile.TemporaryDirectory() as d:
        _write_calib(d)
        base = [sys.executable, os.path.join(os.path.dirname(os.path.abspath(__file__)), "make_hilti_config.py"), "--calib", d, "--out-dir", d]
        assert subprocess.run(base, capture_output=True).returncode != 0                      # no noise given: refuses
        ok = subprocess.run(base + ["--imu-noise", "1e-3", "1e-4", "1e-5", "1e-6", "--noise-source", "t"], capture_output=True)
        assert ok.returncode == 0 and os.path.exists(os.path.join(d, "hilti_extrinsics.yaml"))
        open(os.path.join(d, "calib_3_cam0-1-camchain-imucam.yaml"), "w").write(CAM_YAML.replace("0.9999745590269407", "0.5"))
        assert subprocess.run(base + ["--imu-noise", "1e-3", "1e-4", "1e-5", "1e-6", "--noise-source", "t"], capture_output=True).returncode != 0


def test_score_run_hilti_moves_lidar_pose_to_imu_and_scores_zero():
    """A log of the LiDAR pose, made from a known IMU trajectory through the real extrinsic, must score ~0 against that IMU trajectory."""
    import pandas as pd
    with tempfile.TemporaryDirectory() as d:
        _write_calib(d)
        T_il = MC.read_lidar_extrinsic(os.path.join(d, "lidar_calibration.yaml"))
        open(os.path.join(d, "ext.yaml"), "w").write(MC.extrinsics_text(T_il, np.eye(4), "t"))
        est = make_est(300)                                        # pose of the IMU in the world
        rows = []
        for r in est:
            T = np.eye(4); T[:3, :3] = S.quat_to_R(r[None, 4:8])[0]; T[:3, 3] = r[1:4]
            Tl = T @ T_il                                          # T_world_lidar = T_world_imu @ T_imu_lidar
            rows.append([r[0], *Tl[:3, 3], *LT.R_to_quat(Tl[:3, :3])])
        rows = np.array(rows)
        df = pd.DataFrame(rows, columns=["time", "fused_x", "fused_y", "fused_z", "fused_qx", "fused_qy", "fused_qz", "fused_qw"])
        df.to_csv(os.path.join(d, "log.csv"), index=False)
        np.savetxt(os.path.join(d, "x_imu.txt"), est[::2], fmt="%.9f")
        out = SR.load_T_lidar_imu(os.path.join(d, "ext.yaml"))
        assert np.allclose(out, MC.invert(T_il), atol=1e-8)
        got = LT.convert(df, "fused_", out)
        assert np.allclose(got[:, 1:4], est[:, 1:4], atol=1e-6)
        r = S.score(got, S.read_tum(os.path.join(d, "x_imu.txt")), "x_imu.txt")
        assert r["rmse"] < 1e-6 and r["dense"]
        # skipping the extrinsic leaves a lever-arm error of the size of the translation (about 5.6 cm), not zero
        wrong = LT.convert(df, "fused_", np.eye(4))
        assert S.score(wrong, S.read_tum(os.path.join(d, "x_imu.txt")), "x_imu.txt")["rmse"] > 1e-3


def test_spin_direction_sign():
    n = 4000
    t = np.linspace(0, 0.1, n)
    for sign, word in ((-1, "decreases"), (+1, "INCREASES")):
        az = sign * 2 * np.pi * 10 * t + 0.3
        s, sw = SC.spin_slope(np.cos(az) * 5, np.sin(az) * 5, t)
        assert np.sign(s) == sign and abs(abs(s) - 2 * np.pi * 10) < 1.0
        assert word in SC.verdict([s])


def test_allan_recovers_known_noise():
    r = np.random.default_rng(3)
    fs = 50.0; n = int(3600 * fs); dt = 1 / fs
    t = np.arange(n) * dt
    sim = lambda N, K: r.normal(0, N / np.sqrt(dt), (n, 3)) + np.cumsum(r.normal(0, K * np.sqrt(dt), (n, 3)), axis=0)
    res = AL.analyse(t, sim(2e-3, 2e-4), sim(2.4e-4, 1e-5))
    assert abs(res["acc_n"] / 2e-3 - 1) < 0.1 and abs(res["gyr_n"] / 2.4e-4 - 1) < 0.1
    assert res["acc_w"] is not None and abs(res["acc_w"] / 2e-4 - 1) < 0.35
    short = AL.analyse(np.arange(6000) * dt, r.normal(0, 2e-3 / np.sqrt(dt), (6000, 3)), r.normal(0, 2e-4 / np.sqrt(dt), (6000, 3)))
    assert short["acc_w"] is None                                   # a 2 min white-noise record has no random walk to find: no number invented


def test_gravity_agreement_with_real_extrinsic():
    R = np.array([[0, -1, 0], [-1, 0, 0], [0, 0, -1.0]])
    acc = np.tile([0.02, 0.05, -9.73], (200, 1)) + rng.normal(0, 0.01, (200, 3))      # the Exp04 reading: IMU z reads -9.73, so up is -z
    up, g = GC.up_in_imu(acc)
    assert abs(g - 9.73) < 0.02 and GC.lidar_up_agreement(up, R) < 1.0
    assert GC.lidar_up_agreement(-up, R) > 179                                         # read the other way round: caught


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for f in fns:
        f(); print("ok", f.__name__)
