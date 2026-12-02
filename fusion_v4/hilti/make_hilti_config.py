#!/usr/bin/env python3
"""Hilti SLAM Challenge 2022 calibration files -> a VINS-Mono config and the extrinsics file of fusion_node_v2.

usage: python3 make_hilti_config.py --calib <folder with lidar_calibration.yaml and calib_3_cam0-1-camchain-imucam.yaml> \
           --imu-noise ACC_N GYR_N ACC_W GYR_W --noise-source "where the four numbers come from" --out-dir <folder> [--cam cam0]

Writes <out-dir>/hilti_config.yaml (VINS-Mono) and <out-dir>/hilti_extrinsics.yaml (T_imu_lidar as 'laser_to_imu', the format that
fusion_node_v2.py reads through EXTRINSIC_YAML, and T_imu_cam as 'rgb_camera_to_imu').

What is converted, and how:
  * Kalibr 'pinhole' + 'equidistant' (intrinsics fu fv pu pv, distortion k1..k4) is VINS-Mono's KANNALA_BRANDT model with
    k2 k3 k4 k5 = the four distortion coefficients and mu mv u0 v0 = fu fv pu pv (same equidistant projection).
  * Kalibr T_cam_imu maps IMU points into the camera. VINS-Mono wants the camera pose in the IMU frame (RIC, TIC), so it is inverted.
  * Kalibr timeshift_cam_imu is t_imu = t_cam + shift, the same sign as VINS-Mono's td (image time + td = IMU time). It is set as
    a fixed value, not estimated.
  * estimate_extrinsic is 1 by default: VINS-Mono refines the Kalibr camera-IMU extrinsic online, starting from it (protocol addendum 7).
  * The IMU noise is NOT in the Hilti calibration files. The four numbers must be given and their source is written into the config;
    there is no default, so a config can never carry a made-up noise value. allan_imu.py computes them from imu_noise_calibration.bag.
  * Everything else (feature tracker, solver, 10 Hz image rate) is copied unchanged from make_vins_config.py, nothing is tuned.
"""
import argparse
import os
import sys

import numpy as np
import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from log_to_tum import quat_to_R  # noqa: E402

TEMPLATE = """%YAML:1.0
# Hilti SLAM Challenge 2022, Alphasense {cam}, made by make_hilti_config.py from {camfile}
# IMU noise source: {noise_source}
imu_topic: "{imu}"
image_topic: "{img}"
output_path: "/root/vins_output_{name}/"
model_type: KANNALA_BRANDT
camera_name: camera
image_width: {w}
image_height: {h}
projection_parameters:
   k2: {k2!r}
   k3: {k3!r}
   k4: {k4!r}
   k5: {k5!r}
   mu: {mu!r}
   mv: {mv!r}
   u0: {u0!r}
   v0: {v0!r}
estimate_extrinsic: {est}
extrinsicRotation: !!opencv-matrix
   rows: 3
   cols: 3
   dt: d
   data: [{r0}, {r1}, {r2},
         {r3}, {r4}, {r5},
         {r6}, {r7}, {r8}]
extrinsicTranslation: !!opencv-matrix
   rows: 3
   cols: 1
   dt: d
   data: [{t0}, {t1}, {t2}]
max_cnt: 150
min_dist: 30
freq: 10
F_threshold: 1.0
show_track: 1
equalize: 1
fisheye: 0
max_solver_time: 0.04
max_num_iterations: 8
keyframe_parallax: 10.0
acc_n: {acc_n!r}
gyr_n: {gyr_n!r}
acc_w: {acc_w!r}
gyr_w: {gyr_w!r}
g_norm: 9.81007
loop_closure: 0
load_previous_pose_graph: 0
fast_relocalization: 0
pose_graph_save_path: "/root/vins_output_{name}/pose_graph/"
estimate_td: 0
td: {td!r}
rolling_shutter: 0
rolling_shutter_tr: 0
save_image: 0
visualize_imu_forward: 0
visualize_camera_size: 0.4
"""


def _T(R, t):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def _check_rotation(R, what):
    err = np.abs(R @ R.T - np.eye(3)).max()
    if err > 1e-3 or np.linalg.det(R) < 0.99:
        raise SystemExit("%s: rotation is not a proper rotation matrix (orthonormality error %.2g)" % (what, err))


def read_lidar_extrinsic(path, sensor="PandarXT-32"):
    """T_imu_lidar from the Phasma calibration file (quaternion x y z w, translation, parent: imu)."""
    cal = yaml.safe_load(open(path))["sensors"]
    imu = cal["imu"]["extrinsics"]
    if np.abs(np.array(imu["quaternion"]) - [0, 0, 0, 1]).max() > 1e-9 or np.abs(imu["translation"]).max() > 1e-9:
        raise SystemExit("the IMU is not the origin of the calibration; this reader assumes it is")
    s = cal[sensor]
    if s.get("parent") != "imu":
        raise SystemExit("%s: parent is %r, expected 'imu'" % (sensor, s.get("parent")))
    R = quat_to_R(np.array(s["extrinsics"]["quaternion"], float))
    _check_rotation(R, sensor)
    return _T(R, np.array(s["extrinsics"]["translation"], float))


def read_camera(path, cam="cam0"):
    """Kalibr camchain-imucam: returns T_cam_imu, intrinsics (fu fv pu pv), distortion (4), size (w, h), timeshift, topic."""
    c = yaml.safe_load(open(path))[cam]
    if c["camera_model"] != "pinhole" or c["distortion_model"] != "equidistant":
        raise SystemExit("%s: %s/%s is not pinhole/equidistant; the VINS-Mono mapping below only covers that pair"
                         % (cam, c["camera_model"], c["distortion_model"]))
    T = np.array(c["T_cam_imu"], float)
    if T.shape != (4, 4):
        raise SystemExit("%s: T_cam_imu has shape %s" % (cam, T.shape))
    _check_rotation(T[:3, :3], cam + " T_cam_imu")
    d = [float(v) for v in c["distortion_coeffs"]]
    if len(d) != 4:
        raise SystemExit("%s: %d distortion coefficients, expected 4" % (cam, len(d)))
    return dict(T_cam_imu=T, intr=[float(v) for v in c["intrinsics"]], dist=d, size=tuple(int(v) for v in c["resolution"]),
                shift=float(c.get("timeshift_cam_imu", 0.0)), topic=c["rostopic"])


def invert(T):
    R = T[:3, :3]
    return _T(R.T, -R.T @ T[:3, 3])


def vins_text(cam, camfile, name, imu_topic, noise, noise_source, cam_name, est=1):
    T_ic = invert(cam["T_cam_imu"])
    r = ["%.10f" % (v + 0.0) for v in T_ic[:3, :3].ravel()]
    fu, fv, pu, pv = cam["intr"]
    k2, k3, k4, k5 = cam["dist"]
    w, h = cam["size"]
    return TEMPLATE.format(cam=cam_name, camfile=camfile, name=name, imu=imu_topic, img=cam["topic"], w=w, h=h, k2=k2, k3=k3, k4=k4,
                           k5=k5, mu=fu, mv=fv, u0=pu, v0=pv, t0="%.10f" % T_ic[0, 3], t1="%.10f" % T_ic[1, 3],
                           t2="%.10f" % T_ic[2, 3], acc_n=noise[0], gyr_n=noise[1], acc_w=noise[2], gyr_w=noise[3],
                           td=cam["shift"], est=int(est), noise_source=noise_source.replace("\n", " "),
                           **{"r%d" % i: r[i] for i in range(9)})


def extrinsics_text(T_imu_lidar, T_imu_cam, note):
    def blk(key, T):
        rows = ",\n         ".join(", ".join("%.10f" % (v + 0.0) for v in T[i]) for i in range(4))
        return "%s:\n  rows: 4\n  cols: 4\n  data: [%s]\n" % (key, rows)
    return "%%YAML 1.2\n---\n# %s\n%s\n%s" % (note, blk("laser_to_imu", T_imu_lidar), blk("rgb_camera_to_imu", T_imu_cam))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--calib", required=True, help="folder holding lidar_calibration.yaml and the camchain files")
    ap.add_argument("--cam", default="cam0", choices=["cam0", "cam1"], help="camera of the cam0-1 pair used by VINS-Mono")
    ap.add_argument("--camfile", default="calib_3_cam0-1-camchain-imucam.yaml")
    ap.add_argument("--imu-topic", default="/alphasense/imu")
    ap.add_argument("--imu-noise", type=float, nargs=4, required=True, metavar=("ACC_N", "GYR_N", "ACC_W", "GYR_W"))
    ap.add_argument("--noise-source", required=True, help="one line saying where the four noise numbers come from")
    ap.add_argument("--estimate-extrinsic", type=int, default=1, choices=[0, 1],
                    help="1 (default, protocol addendum 7): VINS-Mono refines the camera-IMU extrinsic around the Kalibr value; 0: keep it fixed "
                         "(this diverged on Exp04)")
    ap.add_argument("--name", default="hilti")
    ap.add_argument("--out-dir", required=True)
    a = ap.parse_args()
    if min(a.imu_noise) <= 0:
        raise SystemExit("IMU noise values must be positive")
    T_il = read_lidar_extrinsic(os.path.join(a.calib, "lidar_calibration.yaml"))
    cam = read_camera(os.path.join(a.calib, a.camfile), a.cam)
    os.makedirs(a.out_dir, exist_ok=True)
    cfg = os.path.join(a.out_dir, "hilti_config.yaml")
    ext = os.path.join(a.out_dir, "hilti_extrinsics.yaml")
    open(cfg, "w").write(vins_text(cam, a.camfile, a.name, a.imu_topic, a.imu_noise, a.noise_source, a.cam, a.estimate_extrinsic))
    open(ext, "w").write(extrinsics_text(T_il, invert(cam["T_cam_imu"]),
                                         "Hilti 2022 Phasma. laser_to_imu = T_imu_lidar (x_imu = R x_lidar + t) from lidar_calibration.yaml; "
                                         "rgb_camera_to_imu = T_imu_%s, the inverse of Kalibr T_cam_imu." % a.cam))
    T_ic = invert(cam["T_cam_imu"])
    print("wrote %s and %s" % (cfg, ext))
    print("  camera %s: %dx%d, topic %s, td %.6f s, camera->IMU t = %s" % (a.cam, cam["size"][0], cam["size"][1], cam["topic"],
                                                                         cam["shift"], np.round(T_ic[:3, 3], 4)))
    print("  camera optical axis (z) in the IMU frame: %s" % np.round(T_ic[:3, 2], 3))
    print("  LiDAR->IMU t = %s; LiDAR z axis in the IMU frame: %s" % (np.round(T_il[:3, 3], 4), np.round(T_il[:3, 2], 3)))
    print("  IMU noise acc_n %g gyr_n %g acc_w %g gyr_w %g (%s)" % (*a.imu_noise, a.noise_source))


if __name__ == "__main__":
    main()
