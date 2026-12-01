"""Offline tests for the Hilti tools (no ROS, no evo): python3 -m pytest fusion_v4/hilti or python3 test_hilti_tools.py"""
import os
import sys
import tempfile

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import angle_check as AC
import log_to_tum as LT
import score_hilti as S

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


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for f in fns:
        f(); print("ok", f.__name__)
