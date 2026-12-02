#!/usr/bin/env python3
"""IMU noise for VINS-Mono from a static recording (the Hilti imu_noise_calibration.bag), by Allan deviation.

usage: python3 allan_imu.py --bag imu_noise_calibration.bag [--topic /alphasense/imu]      (needs the 'rosbag' python module: run it in a ROS container)
       python3 allan_imu.py --csv imu.csv                                                  (columns t ax ay az gx gy gz, SI units, no header)
       add --plot allan.png to save the curves.

Per axis the overlapping Allan deviation sigma(tau) is computed. Following IEEE Std 952, the white-noise density N is sigma on the -1/2 slope
line at tau = 1 s, and the random-walk coefficient K is sigma on the +1/2 slope line at tau = 3 s. The two lines are fitted in log space with the
slope fixed, N on the short-tau side of the minimum and K on the long-tau side. The three axes are averaged. Output is in VINS-Mono's naming:
  acc_n [m/s^2/sqrt(Hz)], gyr_n [rad/s/sqrt(Hz)], acc_w [m/s^3/sqrt(Hz)], gyr_w [rad/s^2/sqrt(Hz)].
The curve is only used up to one ninth of the record length. If the recording is too short for a +1/2 slope to appear (fewer than 3 points beyond 3 times the minimum, or no rising slope there) the random walk is reported as
NOT identified, and no number is made up: use a longer record or the data-sheet value and say so.
"""
import argparse
import sys

import numpy as np


def allan_dev(x, fs, m_list):
    """Overlapping Allan deviation of a rate signal x sampled at fs, for cluster sizes m (samples). Returns (tau, sigma)."""
    c = np.concatenate([[0.0], np.cumsum(x, dtype=np.float64)])
    n = len(x)
    taus, sig = [], []
    for m in m_list:
        if 2 * m + 1 > n:
            break
        mean = (c[m:] - c[:-m]) / m                   # mean over every window of m samples (overlapping)
        d = mean[m:] - mean[:-m]                      # differences of adjacent windows
        taus.append(m / fs)
        sig.append(np.sqrt(0.5 * np.mean(d * d)))
    return np.array(taus), np.array(sig)


def cluster_sizes(n, per_decade=12, min_clusters=9):
    """Log-spaced cluster sizes up to n / min_clusters: beyond that the curve rests on fewer than about 9 independent clusters and its noise
    can fake a minimum."""
    mmax = max(1, n // min_clusters)
    m = np.unique(np.floor(10 ** np.arange(0, np.log10(mmax) + 1e-9, 1.0 / per_decade)).astype(int))
    return m[m <= mmax]


def fit_noise(tau, sig):
    """N and K for one axis. Returns (N, K or None, tau at the minimum)."""
    i0 = int(np.argmin(sig))
    t0 = tau[i0]
    # white noise: points with tau <= t0/3 (and at least a few samples long), slope -1/2 fixed
    sel = (tau <= t0 / 3.0) & (tau >= tau[1])
    if sel.sum() < 3:
        sel = np.arange(len(tau)) <= max(2, i0 // 2)
    N = float(np.exp(np.mean(np.log(sig[sel]) + 0.5 * np.log(tau[sel]))))
    K = None
    selk = tau >= 3.0 * t0
    if selk.sum() >= 3 and np.polyfit(np.log(tau[selk]), np.log(sig[selk]), 1)[0] > 0.25:      # a rising branch exists
        K = float(np.exp(np.mean(np.log(sig[selk]) - 0.5 * np.log(tau[selk]))) * np.sqrt(3.0))
    return N, K, float(t0)


def analyse(t, acc, gyr):
    """t (n,), acc (n,3), gyr (n,3). Returns dict with the VINS-Mono noise values and the per-axis detail."""
    dt = np.diff(t)
    fs = 1.0 / float(np.median(dt))
    if dt.max() > 5.0 / fs:
        print("warning: the longest gap in the stamps is %.3f s (median step %.4f s); Allan assumes even sampling" % (dt.max(), 1 / fs),
              file=sys.stderr)
    out = {"fs": fs, "duration": float(t[-1] - t[0])}
    m_list = cluster_sizes(len(t))
    for name, X in (("acc", acc), ("gyr", gyr)):
        Ns, Ks, mins, curves = [], [], [], []
        for k in range(3):
            tau, sig = allan_dev(X[:, k], fs, m_list)
            N, K, t0 = fit_noise(tau, sig)
            Ns.append(N); mins.append(t0); curves.append((tau, sig))
            if K is not None:
                Ks.append(K)
        out[name + "_n"] = float(np.mean(Ns))
        out[name + "_w"] = float(np.mean(Ks)) if len(Ks) == 3 else None
        out[name + "_axes_n"] = Ns
        out[name + "_axes_w"] = Ks
        out[name + "_tau_min"] = mins
        out[name + "_curves"] = curves
    return out


def read_bag(path, topic):
    import rosbag
    t, a, g = [], [], []
    with rosbag.Bag(path) as bag:
        for _, m, ts in bag.read_messages(topics=[topic]):
            t.append(m.header.stamp.to_sec() if m.header.stamp.to_sec() > 0 else ts.to_sec())
            a.append([m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z])
            g.append([m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z])
    if not t:
        raise SystemExit("no messages on %s in %s" % (topic, path))
    return np.array(t), np.array(a), np.array(g)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bag")
    ap.add_argument("--topic", default="/alphasense/imu")
    ap.add_argument("--csv")
    ap.add_argument("--plot")
    a = ap.parse_args()
    if bool(a.bag) == bool(a.csv):
        raise SystemExit("give exactly one of --bag or --csv")
    if a.bag:
        t, acc, gyr = read_bag(a.bag, a.topic)
    else:
        d = np.loadtxt(a.csv)
        t, acc, gyr = d[:, 0], d[:, 1:4], d[:, 4:7]
    r = analyse(t, acc, gyr)
    print("%d samples, %.0f s, %.1f Hz" % (len(t), r["duration"], r["fs"]))
    for name, unit_n, unit_w in (("acc", "m/s^2/sqrt(Hz)", "m/s^3/sqrt(Hz)"), ("gyr", "rad/s/sqrt(Hz)", "rad/s^2/sqrt(Hz)")):
        print("%s_n = %.6g %s   (axes %s; Allan minimum at tau = %s s)" % (name, r[name + "_n"], unit_n,
              ", ".join("%.3g" % v for v in r[name + "_axes_n"]), ", ".join("%.0f" % v for v in r[name + "_tau_min"])))
        if r[name + "_w"] is None:
            print("%s_w = NOT identified: the Allan curve does not rise within this record (needs a longer recording)" % name)
        else:
            print("%s_w = %.6g %s   (axes %s)" % (name, r[name + "_w"], unit_w, ", ".join("%.3g" % v for v in r[name + "_axes_w"])))
    if r["acc_w"] is not None and r["gyr_w"] is not None:
        print("\nmake_hilti_config.py --imu-noise %.6g %.6g %.6g %.6g" % (r["acc_n"], r["gyr_n"], r["acc_w"], r["gyr_w"]))
    if a.plot:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(1, 2, figsize=(10, 4))
        for axi, name in zip(ax, ("acc", "gyr")):
            for k, (tau, sig) in enumerate(r[name + "_curves"]):
                axi.loglog(tau, sig, label="xyz"[k])
            axi.set_title(name); axi.set_xlabel("tau [s]"); axi.set_ylabel("Allan deviation"); axi.grid(True, which="both", alpha=.3); axi.legend()
        fig.tight_layout(); fig.savefig(a.plot, dpi=130)


if __name__ == "__main__":
    main()
