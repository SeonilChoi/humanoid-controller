#!/usr/bin/env python3
"""Hip roll static compliance test: analysis (guide section 5).

    python3 tools/hiproll_static/analyze_hiproll_static.py <run_dir> [--out <dir>]

<run_dir> is one directory written by example_hiproll_static (hiproll_<date>_<time>_<L|R>[_dryrun]). Writes to
<run_dir>/analysis (or --out): holds_<leg>.csv, axis_cal_<leg>.json, fit_<leg>.json, fig_delta_tau_<leg>.pdf,
fig_residual_<leg>.pdf, README.md.

Definitions
- q_e: encoder angle of the tested hip roll (URDF joint convention), tau: torque reported by the driver.
- q_l: rotation of the roll housing relative to the pelvis about the calibrated axis n: the rotation IMU (roll housing)
  relative to the reference IMU (pelvis Xsens), R_rel = R_ref^T R_rot, and q_l = (log(R_rel0^T R_rel)) . n in the
  ROTATION IMU frame, without the component about the vertical. In that frame the hip roll axis is fixed whatever the
  two AHRS headings do (they differ and drift: 12-02 hiproll_20261202_133300_R, an axis taken in the reference frame
  turned 90 deg about the vertical between axiscal_pre and axiscal_post). n and its sign come from the free-motion axis
  calibration (axiscal_pre): the first principal direction of the rotation vectors, signed so that q_l rises with q_e.
- delta = dq_e - dq_l per hold, relative to the first 0 N*m hold of the same repetition; c = slope of delta = c tau + b.
- c covers the path from the pelvis IMU to the roll housing IMU, so it includes the tilt compliance of the hip yaw
  bearing (the same scope as the walking-data analysis, which also uses pelvis-referenced kinematics).

Needs numpy and matplotlib; SciencePlots (pip install SciencePlots) for the paper style (science + ieee).
"""
import argparse
import csv
import glob
import json
import math
import os
import shutil
import sys
import xml.etree.ElementTree as ET

import numpy as np

NAVY = "#1F4E79"
ACCENT = "#B5523B"


# ------------------------------------------------------------------------------------------------ files
def read_csv(path):
    """Columns of a CSV as numpy arrays (float where possible, else str)."""
    with open(path, newline="") as f:
        r = csv.reader(f)
        header = next(r)
        rows = list(r)
    cols = {}
    for k, name in enumerate(header):
        vals = [row[k] for row in rows]
        try:
            cols[name] = np.array(vals, dtype=float)
        except ValueError:
            cols[name] = np.array(vals, dtype=object)
    return cols


def phase_files(run_dir, stem, phase):
    base = os.path.join(run_dir, f"{stem}_{phase}")
    if not os.path.exists(base + "_motors.csv"):
        return None
    out = {"motors": read_csv(base + "_motors.csv")}
    for s in ("imu_ref", "imu_rot"):
        out[s] = read_csv(base + f"_{s}.csv")
    return out


# ------------------------------------------------------------------------------------------------ rotations (w, x, y, z)
def qmul(a, b):
    a, b = np.broadcast_arrays(np.asarray(a, float), np.asarray(b, float))
    w1, x1, y1, z1 = np.moveaxis(a, -1, 0)
    w2, x2, y2, z2 = np.moveaxis(b, -1, 0)
    return np.stack([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
                     w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                     w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
                     w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2], axis=-1)


def qconj(q):
    q = np.asarray(q, float)
    return q * np.array([1.0, -1.0, -1.0, -1.0])


def qnormalize(q):
    return q / np.linalg.norm(q, axis=-1, keepdims=True)


def qmat(q):
    w, x, y, z = np.moveaxis(qnormalize(np.asarray(q, float)), -1, 0)
    return np.stack([np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], -1),
                     np.stack([2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)], -1),
                     np.stack([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], -1)], -2)


def rotvec(q):
    """log map: rotation vector (rad) of unit quaternions, shortest rotation."""
    q = qnormalize(np.asarray(q, float))
    q = np.where(q[..., :1] < 0, -q, q)
    v = q[..., 1:]
    s = np.linalg.norm(v, axis=-1)
    ang = 2.0 * np.arctan2(s, q[..., 0])
    scale = np.where(s > 1e-12, ang / np.maximum(s, 1e-12), 2.0)
    return v * scale[..., None]


def drop_vertical(rv, q_frame):
    """Remove from rotation vectors rv (expressed in an IMU frame) their component about the vertical seen by that IMU's
    orientation q_frame (here the rotation IMU: q_l uses right differences in its frame). Each AHRS keeps its own heading, and a heading drift of either one shows
    up in the relative rotation only about the vertical (12-02: pelvis Xsens up to 0.17 deg/s on the bolted pelvis,
    hiproll_20261202_132031_R q_l drifted 108 mrad/min in the unloaded baseline). The hip roll axis is horizontal, so
    its rotation is kept; the controller's link check does the same (rotation_without_heading)."""
    up = np.einsum("nji,j->ni", qmat(q_frame), np.array([0.0, 0.0, 1.0]))  # R^T e_z
    return rv - np.sum(rv * up, axis=1, keepdims=True) * up


def qmean(q):
    """Chordal mean of a quaternion cloud (sign-aligned, normalised)."""
    q = np.asarray(q, float)
    q = np.where((q @ q[0])[:, None] < 0, -q, q)
    return qnormalize(q.mean(axis=0))


def q_interp(t_src, q_src, t):
    """Quaternions at times t by normalised linear interpolation (sign made continuous first)."""
    q = np.array(q_src, float)
    flip = np.cumsum(np.r_[0, (np.sum(q[1:] * q[:-1], axis=1) < 0).astype(int)]) % 2 == 1
    q[flip] *= -1
    out = np.stack([np.interp(t, t_src, q[:, k]) for k in range(4)], axis=-1)
    return qnormalize(out)


def imu_q(d):
    return np.stack([d["qw"], d["qx"], d["qy"], d["qz"]], axis=-1)


def imu_g(d):
    return np.stack([d["gx"], d["gy"], d["gz"]], axis=-1)


def rpy_mat(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def axis_angle_mat(axis, a):
    k = np.asarray(axis, float) / np.linalg.norm(axis)
    kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(a) * kx + (1 - math.cos(a)) * kx @ kx


def urdf_axis_in_pelvis(urdf, joint, q_of_joint):
    """Axis of 'joint' in the pelvis frame, composing the URDF joint origins (and the angles of the joints between)."""
    root = ET.parse(urdf).getroot()
    joints = {}
    for j in root.findall("joint"):
        o = j.find("origin")
        rpy = [float(v) for v in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()]
        ax = j.find("axis")
        axis = [float(v) for v in (ax.get("xyz") if ax is not None else "1 0 0").split()]
        joints[j.get("name")] = dict(parent=j.find("parent").get("link"), child=j.find("child").get("link"), rpy=rpy, axis=axis)
    by_child = {v["child"]: k for k, v in joints.items()}
    chain = [joint]
    link = joints[joint]["parent"]
    while link != "pelvis":
        if link not in by_child:
            raise RuntimeError(f"no path from pelvis to {joint} in {urdf}")
        chain.append(by_child[link])
        link = joints[by_child[link]]["parent"]
    R = np.eye(3)
    for name in reversed(chain):
        j = joints[name]
        R = R @ rpy_mat(*j["rpy"])
        if name != joint:
            R = R @ axis_angle_mat(j["axis"], q_of_joint.get(name, 0.0))
    a = R @ np.asarray(joints[joint]["axis"], float)
    return a / np.linalg.norm(a), [c for c in reversed(chain)]


def angle_deg(a, b):
    c = float(np.dot(a, b) / (np.linalg.norm(a) * np.linalg.norm(b)))
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


# ------------------------------------------------------------------------------------------------ regression
def linfit(x, y):
    x, y = np.asarray(x, float), np.asarray(y, float)
    n = len(x)
    if n < 3 or np.ptp(x) == 0:
        return None
    A = np.c_[x, np.ones(n)]
    coef, *_ = np.linalg.lstsq(A, y, rcond=None)
    res = y - A @ coef
    ss_res = float(res @ res)
    ss_tot = float(((y - y.mean()) ** 2).sum())
    s2 = ss_res / (n - 2)
    cov = s2 * np.linalg.inv(A.T @ A)
    return dict(slope=float(coef[0]), intercept=float(coef[1]), r2=1 - ss_res / ss_tot if ss_tot > 0 else float("nan"),
                n=n, slope_se=float(math.sqrt(cov[0, 0])), resid_rms=float(math.sqrt(ss_res / n)), residuals=res.tolist())


# ------------------------------------------------------------------------------------------------ axis calibration (5.1)
def axis_calibration(ph, hip, mount_R, urdf_axis, warnings, label):
    m, ref, rot = ph["motors"], ph["imu_ref"], ph["imu_rot"]
    t, qe, dq, seg = m["t"], m[f"{hip}_q"], m[f"{hip}_dq"], m["seg"]
    sine = seg == "sine"
    if sine.sum() < 50 or len(rot["t"]) < 20 or len(ref["t"]) < 20:
        warnings.append(f"{label}: not enough data for the axis calibration")
        return None
    t_sine0 = t[sine][0]
    still = (seg == "still") & (t < t_sine0)
    q_ref_all, q_rot_all = imu_q(ref), imu_q(rot)

    def rel_at(times, offset):
        qr = q_interp(ref["t"], q_ref_all, times)
        qo = q_interp(rot["t"], q_rot_all, times + offset)
        return qmul(qconj(qr), qo)

    def axis_from(offset):
        q_rel = rel_at(t, offset)
        q0 = qmean(q_rel[still])
        rv = drop_vertical(rotvec(qmul(qconj(q0), q_rel)), q_interp(rot["t"], q_rot_all, t + offset))
        _, _, vt = np.linalg.svd(rv[sine], full_matrices=False)
        n = vt[0]
        dqe = qe - qe[still].mean()
        f = linfit(dqe[sine], rv[sine] @ n)
        if f["slope"] < 0:
            n = -n
        return n, rv, dqe

    n0, _, _ = axis_from(0.0)
    # time offset of the rotation IMU against the encoder: cross-correlate the relative angular rate about n with dq_e
    # (the pelvis is fixed on the jig, so the reference IMU rate carries no signal to correlate)
    tr = rot["t"]
    in_sine = (tr >= t_sine0) & (tr <= t[sine][-1])
    q_rel_r = qmul(qconj(q_interp(ref["t"], q_ref_all, tr)), q_rot_all)
    # relative angular rate in the rotation IMU frame (where n lives): w_rot - R_rel^T w_ref
    w_rel = imu_g(rot) - np.einsum("nji,nj->ni", qmat(q_rel_r), np.stack(
        [np.interp(tr, ref["t"], imu_g(ref)[:, k]) for k in range(3)], -1))
    s = w_rel @ n0
    grid = np.arange(t[sine][0] + 0.5, t[sine][-1] - 0.5, 0.001)
    v = np.interp(grid, t, dq)
    lags = np.arange(-0.3, 0.3001, 0.001)
    corr = []
    for L in lags:
        su = np.interp(grid + L, tr[in_sine], s[in_sine])
        corr.append(np.corrcoef(su, v)[0, 1])
    corr = np.array(corr)
    k = int(np.argmax(corr))
    lag = float(lags[k])
    if 0 < k < len(lags) - 1:
        y0, y1, y2 = corr[k - 1], corr[k], corr[k + 1]
        den = y0 - 2 * y1 + y2
        if den != 0:
            lag += 0.001 * 0.5 * (y0 - y2) / den
    n, rv, dqe = axis_from(lag)
    ql = rv @ n
    f = linfit(dqe[sine], ql[sine])
    # The free leg is a pendulum about the roll axis, so the joint carries a gravity torque while it swings and a
    # real compliance alone pulls the plain slope below 1 (slope ~ 1 / (1 + c k_gravity)). q_l = a dq_e + beta tau + d
    # separates the two: a ~ 1 whatever c is, beta ~ -c.
    tau = m[f"{hip}_tau"] - m[f"{hip}_tau"][still].mean()
    A = np.c_[dqe[sine], tau[sine], np.ones(int(sine.sum()))]
    coef_t, *_ = np.linalg.lstsq(A, ql[sine], rcond=None)
    perp = rv[sine] - np.outer(ql[sine], n)
    res = dict(
        n_rot_imu=n.tolist(), urdf_axis_pelvis=urdf_axis.tolist(),
        # the mount record puts the rotation IMU z axis along the hip roll motor axis
        angle_to_rot_imu_z_deg=float(min(angle_deg(n, [0.0, 0.0, 1.0]), angle_deg(n, [0.0, 0.0, -1.0]))),
        slope_ql_vs_qe=f["slope"], intercept=f["intercept"], r2=f["r2"], slope_se=f["slope_se"],
        slope_in_0p95_1p05=bool(0.95 <= f["slope"] <= 1.05),
        slope_ql_vs_qe_with_tau=float(coef_t[0]), tau_coefficient_rad_per_Nm=float(coef_t[1]),
        tau_range_sine_Nm=float(np.ptp(tau[sine])),
        off_axis_rms_deg=float(math.degrees(math.sqrt((perp ** 2).sum(axis=1).mean()))),
        sine_amplitude_qe_rad=float(np.ptp(dqe[sine]) / 2), sine_amplitude_ql_rad=float(np.ptp(ql[sine]) / 2),
        rot_imu_time_offset_s=lag, rot_imu_time_offset_note="rotation IMU stream time minus encoder time (positive = the IMU "
        "sample is stamped later); from the cross-correlation of its angular rate about n with dq_e",
        xcorr_peak=float(corr[k]), samples_sine=int(sine.sum()), samples_still=int(still.sum()),
        rot_imu_rate_hz=float(1.0 / np.median(np.diff(rot["t"]))), ref_imu_rate_hz=float(1.0 / np.median(np.diff(ref["t"]))),
    )
    if not res["slope_in_0p95_1p05"]:
        warnings.append(f"{label}: q_l-q_e slope {f['slope']:.4f} outside 0.95-1.05 (guide 5.1): check the IMU holder and the time "
                        f"alignment. With the swing torque as a second regressor the slope is {coef_t[0]:.4f} (tau coefficient "
                        f"{1e3 * coef_t[1]:+.2f} mrad/(N*m)); a value near 1 there points to joint compliance under the leg's "
                        "gravity load rather than to the IMU")
    if res["xcorr_peak"] < 0.9:
        warnings.append(f"{label}: weak rate cross-correlation ({res['xcorr_peak']:.3f}); the time offset may be unreliable")
    return res


# ------------------------------------------------------------------------------------------------ holds and fit (5.2)
def q_link_series(ph, n, q_rel_ref, offset):
    m, ref, rot = ph["motors"], ph["imu_ref"], ph["imu_rot"]
    qr = q_interp(ref["t"], imu_q(ref), m["t"])
    qo = q_interp(rot["t"], imu_q(rot), m["t"] + offset)
    rv = drop_vertical(rotvec(qmul(qconj(q_rel_ref), qmul(qconj(qr), qo))), qo)
    return rv @ np.asarray(n)


def holds_of(ph, hip, ql, phase, leg):
    m = ph["motors"]
    avg = m["seg"] == "avg"
    keys = sorted({(int(r), int(s)) for r, s in zip(m["rep"][avg], m["step"][avg])})
    out = []
    for rep, step in keys:
        sel = avg & (m["rep"] == rep) & (m["step"] == step)
        qe, tau = m[f"{hip}_q"][sel], m[f"{hip}_tau"][sel]
        d = qe - ql[sel]
        out.append(dict(
            leg=leg, phase=phase, rep=rep, step=step, target_tau=float(m["target_tau"][sel][0]),
            t_start=float(m["t"][sel][0]), t_end=float(m["t"][sel][-1]), n=int(sel.sum()),
            tau_mean=float(tau.mean()), tau_std=float(tau.std(ddof=1)), tauff_mean=float(m[f"{hip}_tauff"][sel].mean()),
            qe_mean=float(qe.mean()), qe_std=float(qe.std(ddof=1)), ql_mean=float(ql[sel].mean()), ql_std=float(ql[sel].std(ddof=1)),
            qdes_mean=float(m[f"{hip}_qdes"][sel].mean()), kp_mean=float(m[f"{hip}_kp"][sel].mean()),
            qe_minus_ql_std=float(d.std(ddof=1)), temp_mean=float(m[f"{hip}_temp"][sel].mean())))
    # direction and deltas per repetition
    for rep in sorted({h["rep"] for h in out}):
        hs = sorted([h for h in out if h["rep"] == rep], key=lambda h: h["step"])
        h0 = hs[0]
        for k, h in enumerate(hs):
            if k == 0:
                h["direction"] = "start"
            else:
                dt = h["target_tau"] - hs[k - 1]["target_tau"]
                h["direction"] = "increasing" if dt > 0 else ("decreasing" if dt < 0 else "same")
            h["dqe"] = h["qe_mean"] - h0["qe_mean"]
            h["dql"] = h["ql_mean"] - h0["ql_mean"]
            h["delta"] = h["dqe"] - h["dql"]
            h["used_in_fit"] = int(phase == "load")
    return out


def fit_block(hs):
    f = linfit([h["tau_mean"] for h in hs], [h["delta"] for h in hs])
    if f is None:
        return None
    f = dict(f)
    f["c_rad_per_Nm"] = f.pop("slope")
    f["c_mrad_per_Nm"] = 1e3 * f["c_rad_per_Nm"]
    f["c_se_mrad_per_Nm"] = 1e3 * f.pop("slope_se")
    f["b_rad"] = f.pop("intercept")
    f.pop("residuals")
    return f


def hysteresis(hs):
    out = {}
    for rep in sorted({h["rep"] for h in hs}):
        r = [h for h in hs if h["rep"] == rep]
        for tau in sorted({h["target_tau"] for h in r}):
            inc = [h["delta"] for h in r if h["target_tau"] == tau and h["direction"] == "increasing"]
            dec = [h["delta"] for h in r if h["target_tau"] == tau and h["direction"] == "decreasing"]
            if inc and dec:
                out.setdefault(tau, []).append(float(np.mean(inc) - np.mean(dec)))
    return {f"{t:+g}": dict(per_rep_mrad=[1e3 * v for v in vals], mean_mrad=1e3 * float(np.mean(vals))) for t, vals in out.items()}


def backlash(hs):
    """delta at the middle 0 N*m hold (reached from +) minus delta at the last 0 N*m hold (reached from -), per rep."""
    out = []
    for rep in sorted({h["rep"] for h in hs}):
        z = sorted([h for h in hs if h["rep"] == rep and h["target_tau"] == 0 and h["direction"] != "start"], key=lambda h: h["step"])
        if len(z) >= 2 and z[0]["direction"] == "decreasing" and z[-1]["direction"] == "increasing":
            out.append(dict(rep=rep, jump_mrad=1e3 * (z[0]["delta"] - z[-1]["delta"]),
                            tau_at_mid_zero=z[0]["tau_mean"], tau_at_end_zero=z[-1]["tau_mean"]))
    return out


def baseline_stats(ph, hip, ql):
    m = ph["motors"]
    t = m["t"] - m["t"][0]
    qe = m[f"{hip}_q"]
    def drift(y):
        return float(np.polyfit(t, y, 1)[0] * 60.0) if len(t) > 2 else float("nan")
    return dict(duration_s=float(t[-1]), qe_std_mrad=1e3 * float(qe.std()), ql_std_mrad=1e3 * float(ql.std()),
                qe_drift_mrad_per_min=1e3 * drift(qe), ql_drift_mrad_per_min=1e3 * drift(ql),
                tau_mean=float(m[f"{hip}_tau"].mean()), tau_std=float(m[f"{hip}_tau"].std()))


# ------------------------------------------------------------------------------------------------ figures
def setup_style(warnings):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    try:
        import scienceplots  # noqa: F401
        styles = ["science", "ieee"]
        if shutil.which("latex") is None:
            styles.append("no-latex")
            warnings.append("LaTeX not found: figures use SciencePlots science + ieee with 'no-latex' (mathtext fonts)")
        plt.style.use(styles)
    except ImportError:
        warnings.append("SciencePlots not installed (pip install SciencePlots): figures use the matplotlib default style")
    plt.rcParams.update({"text.color": "black", "axes.labelcolor": "black", "xtick.color": "black", "ytick.color": "black",
                         "axes.edgecolor": "black", "legend.edgecolor": "black"})
    return plt


def plot_delta_tau(plt, hs, fit, path):
    fig, ax = plt.subplots()
    markers = {1: "o", 2: "s", 3: "^", 4: "D", 5: "v"}
    for h in hs:
        mk = markers.get(h["rep"], "o")
        if h["direction"] == "decreasing":
            ax.plot(h["tau_mean"], 1e3 * h["delta"], mk, ms=3.2, mfc="none", mec=ACCENT, mew=0.8, ls="none")
        else:
            ax.plot(h["tau_mean"], 1e3 * h["delta"], mk, ms=3.2, mfc=NAVY, mec=NAVY, mew=0.8, ls="none")
    x = np.linspace(min(h["tau_mean"] for h in hs), max(h["tau_mean"] for h in hs), 2)
    ax.plot(x, 1e3 * (fit["c_rad_per_Nm"] * x + fit["b_rad"]), "-", color=NAVY, lw=0.9)
    handles = [plt.Line2D([], [], marker="o", ls="none", mfc=NAVY, mec=NAVY, ms=3.2, label="Increasing"),
               plt.Line2D([], [], marker="o", ls="none", mfc="none", mec=ACCENT, ms=3.2, label="Decreasing"),
               plt.Line2D([], [], color=NAVY, lw=0.9, label="Fit")]
    for rep in sorted({h["rep"] for h in hs}):
        handles.append(plt.Line2D([], [], marker=markers.get(rep, "o"), ls="none", mfc="none", mec="black", ms=3.2,
                                  label=f"Rep. {rep}"))
    ax.legend(handles=handles, loc="upper left", fontsize=6)
    ax.set_xlabel(r"Joint torque $\tau$ (N$\cdot$m)")
    ax.set_ylabel(r"Deflection $\delta$ (mrad)")
    fig.savefig(path)
    plt.close(fig)


def plot_residual(plt, hs, fit_all, path):
    fig, ax = plt.subplots()
    for h, r in zip(hs, fit_all["residuals"]):
        c = ACCENT if h["direction"] == "decreasing" else NAVY
        mfc = "none" if h["direction"] == "decreasing" else c
        ax.plot(h["tau_mean"], 1e3 * r, "o", ms=3.0, mfc=mfc, mec=c, mew=0.8, ls="none")
    ax.axhline(0.0, color="black", lw=0.5)
    ax.set_xlabel(r"Joint torque $\tau$ (N$\cdot$m)")
    ax.set_ylabel(r"Residual (mrad)")
    fig.savefig(path)
    plt.close(fig)


# ------------------------------------------------------------------------------------------------ main
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run_dir")
    ap.add_argument("--out", default=None)
    args = ap.parse_args()
    run_dir = os.path.abspath(args.run_dir)
    metas = glob.glob(os.path.join(run_dir, "*_meta.json"))
    if len(metas) != 1:
        sys.exit(f"expected one *_meta.json in {run_dir}, found {len(metas)}")
    meta = json.load(open(metas[0]))
    stem, leg, hip = meta["stem"], meta["leg"], meta["hip_joint"]
    out = args.out or os.path.join(run_dir, "analysis")
    os.makedirs(out, exist_ok=True)
    warnings = []
    if meta["dry_run"]:
        warnings.append("DRY RUN: the data are from the simulated rig (example_hiproll_static --dry-run), not a measurement")
    if meta.get("zero_mode") == "none":
        warnings.append("zero_mode none: joint angles are raw encoder angles (no homing); the URDF axis is taken at hip yaw 0. "
                        "dq_e, dq_l, delta and c use only changes and are not affected")
    if meta.get("procedure") == "lifted":
        lf = meta.get("lifted", {})
        warnings.append(f"procedure lifted: one-sided stop (outward only), load direction {lf.get('load_direction')}, preload "
                        f"{lf.get('preload')} N*m; delta is relative to the first preload hold of each repetition, only one torque "
                        "sign is loaded (no positive / negative comparison, no backlash estimate), axis calibration swings one-sided")
    if meta["status"] != "done":
        warnings.append(f"run status '{meta['status']}' ({meta.get('abort_reason', '')}); phases {meta['phases']}")

    phases = {p: phase_files(run_dir, stem, p) for p in
              ("axiscal_pre", "baseline_pre", "load_check", "load_confirm", "load", "baseline_post", "axiscal_post")}
    urdf = glob.glob(os.path.join(run_dir, "*_robot.urdf"))
    if not urdf:
        sys.exit("no *_robot.urdf in the run directory")
    xyzw = meta["imu"]["ref_mount_xyzw"]
    mount_R = qmat(np.array([xyzw[3], xyzw[0], xyzw[1], xyzw[2]]))
    yaw_joint = f"{'left' if leg == 'L' else 'right'}_hip_yaw"

    def urdf_axis(ph):
        # without homing the logged angles are raw encoder angles: take the hip yaw as 0 (the jig holds it there)
        q_yaw = float(ph["motors"][f"{yaw_joint}_q"].mean()) if ph and meta.get("zero_mode", "homing") != "none" else 0.0
        a, chain = urdf_axis_in_pelvis(urdf[0], hip, {yaw_joint: q_yaw})
        return a, chain, q_yaw

    # 5.1 axis calibration
    axis = {}
    for label in ("axiscal_pre", "axiscal_post"):
        ph = phases[label]
        if ph is None:
            warnings.append(f"{label}: no data")
            continue
        ua, chain, q_yaw = urdf_axis(ph)
        res = axis_calibration(ph, hip, mount_R, ua, warnings, label)
        if res is not None:
            res["urdf_chain"] = chain
            res["hip_yaw_angle_rad"] = q_yaw
            axis[label] = res
    if "axiscal_pre" not in axis:
        sys.exit("axis calibration (axiscal_pre) missing or failed: " + "; ".join(warnings))
    pre = axis["axiscal_pre"]
    if "axiscal_post" in axis:
        post = axis["axiscal_post"]
        axis["pre_post_axis_angle_deg"] = angle_deg(pre["n_rot_imu"], post["n_rot_imu"])
        axis["pre_post_slope_change"] = post["slope_ql_vs_qe"] - pre["slope_ql_vs_qe"]
    axis["guide_axis_statement"] = "test guide 5.1: L +x, R -x in the pelvis frame; the URDF gives the axis above"
    json.dump(axis, open(os.path.join(out, f"axis_cal_{leg}.json"), "w"), indent=2)

    n, offset = pre["n_rot_imu"], pre["rot_imu_time_offset_s"]
    if phases["baseline_pre"] is None:
        sys.exit("baseline_pre missing")
    bp = phases["baseline_pre"]
    q_rel_ref = qmean(qmul(qconj(q_interp(bp["imu_ref"]["t"], imu_q(bp["imu_ref"]), bp["motors"]["t"])),
                           q_interp(bp["imu_rot"]["t"], imu_q(bp["imu_rot"]), bp["motors"]["t"] + offset)))

    # 5.2 holds
    holds, ql_of = [], {}
    for p in ("load_check", "load"):
        if phases[p] is None:
            continue
        ql = q_link_series(phases[p], n, q_rel_ref, offset)
        ql_of[p] = ql
        holds += holds_of(phases[p], hip, ql, p, leg)
    if not any(h["phase"] == "load" for h in holds):
        warnings.append("no completed holds in the 'load' phase: c below comes from the check run only")
    cols = ["leg", "phase", "rep", "step", "target_tau", "direction", "t_start", "t_end", "n", "tau_mean", "tau_std",
            "tauff_mean", "qdes_mean", "kp_mean", "qe_mean", "qe_std", "ql_mean", "ql_std", "dqe", "dql", "delta",
            "qe_minus_ql_std", "temp_mean", "used_in_fit"]
    with open(os.path.join(out, f"holds_{leg}.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=cols)
        w.writeheader()
        for h in holds:
            w.writerow({k: h[k] for k in cols})

    main_h = [h for h in holds if h["phase"] == "load"] or [h for h in holds if h["phase"] == "load_check"]
    fit = dict(dry_run=meta["dry_run"], leg=leg, joint=hip, method=meta["method"],
               torque="reported driver torque, hold mean", scope="pelvis IMU to roll housing IMU (includes the hip yaw bearing tilt compliance)",
               delta_definition="dq_e - dq_l relative to the first 0 N*m hold of each repetition")
    sub = {"all": main_h,
           "increasing": [h for h in main_h if h["direction"] == "increasing"],
           "decreasing": [h for h in main_h if h["direction"] == "decreasing"],
           "positive": [h for h in main_h if h["target_tau"] > 0],
           "negative": [h for h in main_h if h["target_tau"] < 0]}
    fit["fits"] = {k: fit_block(v) for k, v in sub.items()}
    fit["fit_subsets_note"] = "positive / negative: holds with target > 0 / < 0 (0 N*m holds excluded); increasing / decreasing: torque direction from the previous step (the first hold of each repetition excluded)"
    per_rep = {}
    for rep in sorted({h["rep"] for h in main_h}):
        fb = fit_block([h for h in main_h if h["rep"] == rep])
        if fb:
            per_rep[str(rep)] = fb
    fit["per_rep"] = per_rep
    cs = [v["c_mrad_per_Nm"] for v in per_rep.values()]
    fit["per_rep_c_mean_mrad_per_Nm"] = float(np.mean(cs)) if cs else None
    fit["per_rep_c_std_mrad_per_Nm"] = float(np.std(cs, ddof=1)) if len(cs) > 1 else None
    fit["hysteresis_inc_minus_dec"] = hysteresis(main_h)
    fit["backlash_zero_jump"] = backlash(main_h)
    fp, fn = fit["fits"]["positive"], fit["fits"]["negative"]
    fit["intercept_difference_pos_minus_neg_mrad"] = 1e3 * (fp["b_rad"] - fn["b_rad"]) if fp and fn else None
    dmax = max(abs(h["delta"]) for h in main_h)
    lmax = max(abs(h["dql"]) for h in main_h)
    fit["link_check"] = dict(max_abs_dql_mrad=1e3 * lmax, max_abs_delta_mrad=1e3 * dmax, ratio=lmax / dmax if dmax > 0 else None,
                             max_link_rotation_deg_logged=float(max(phases[p]["motors"]["link_rot_deg"].max() for p in ql_of)))
    if meta["method"] == "A":
        r = [h["tau_mean"] / h["tauff_mean"] for h in main_h if abs(h["tauff_mean"]) >= 1.0]
        fit["torque_consistency"] = dict(kind="reported tau / commanded tau_ff (method A)", mean=float(np.mean(r)),
                                         min=float(np.min(r)), max=float(np.max(r)), n=len(r))
    else:
        kp = meta["walk_kp_joint"][meta["hip_index"]]
        r = [h["tau_mean"] / (kp * (h["qdes_mean"] - h["qe_mean"])) for h in main_h if abs(h["tau_mean"]) >= 1.0]
        fit["torque_consistency"] = dict(kind="reported tau / (kp (q_des - q_e)) (method B)", kp_joint=kp, mean=float(np.mean(r)),
                                         min=float(np.min(r)), max=float(np.max(r)), n=len(r))
    chk = [h for h in holds if h["phase"] == "load_check"]
    fit["check_run_fit"] = fit_block(chk) if chk else None
    fit["baselines"] = {}
    for p in ("baseline_pre", "baseline_post"):
        if phases[p] is not None:
            fit["baselines"][p] = baseline_stats(phases[p], hip, q_link_series(phases[p], n, q_rel_ref, offset))
    fit["hip_temperature_start_end"] = [meta["hip_temperature_start"], meta["hip_temperature_end"]]

    plt = setup_style(warnings)
    fa = linfit([h["tau_mean"] for h in main_h], [h["delta"] for h in main_h])
    plot_delta_tau(plt, main_h, fit["fits"]["all"], os.path.join(out, f"fig_delta_tau_{leg}.pdf"))
    plot_residual(plt, main_h, fa, os.path.join(out, f"fig_residual_{leg}.pdf"))
    fit["warnings"] = warnings
    json.dump(fit, open(os.path.join(out, f"fit_{leg}.json"), "w"), indent=2)
    write_readme(out, meta, axis, fit, warnings, run_dir)
    print(open(os.path.join(out, "README.md")).read())


def write_readme(out, meta, axis, fit, warnings, run_dir):
    a = fit["fits"]["all"]
    pre = axis["axiscal_pre"]
    L = []
    L.append(f"# Hip roll static compliance: {meta['leg']} leg ({meta['hip_joint']})\n")
    if meta["dry_run"]:
        L.append("**DRY RUN: simulated rig, not a measurement. Do not use these numbers.**\n")
    L.append("| Item | Value |\n|---|---|")
    L.append(f"| Run | `{os.path.basename(run_dir)}` (start {meta['start_local_time']}, status {meta['status']}) |")
    L.append(f"| Controller commit | `{meta['git']}` |")
    L.append(f"| Method | {meta['method']} ({'torque command: kp 0, kd %.3g N*m*s/rad, tau_ff steps' % meta['method_a_kd_joint'] if meta['method'] == 'A' else 'position command, q_des loop on the reported torque'}) |")
    L.append(f"| Walking gains, tested hip roll (joint side) | kp {meta['walk_kp_joint'][meta['hip_index']]:.2f} N*m/rad, kd {meta['walk_kd_joint'][meta['hip_index']]:.3f} N*m*s/rad |")
    im = meta["imu"]
    L.append(f"| Reference IMU | index {im['ref_index']}, {im['ref_type']} {im['ref_device']}, mount (x y z w) {im['ref_mount_xyzw']} |")
    L.append(f"| Rotation IMU | index {im['rot_index']}, {im['rot_type']} {im['rot_device']}, model: {im['rot_model'] or 'not recorded'}, mount: {im.get('rot_mount') or 'not recorded'} (the analysis does not use it: the axis comes from the axis calibration) |")
    L.append(f"| Quaternion order | {im['quaternion_order']} |")
    L.append(f"| Hip roll temperature start / end | {meta['hip_temperature_start']} / {meta['hip_temperature_end']} C |")
    L.append(f"| Loop overruns | {meta['loop_overruns']} |\n")
    L.append("## Axis calibration (free motion)\n")
    L.append("| | pre | post |\n|---|---|---|")
    post = axis.get("axiscal_post", {})
    def row(name, key, fmt):
        L.append(f"| {name} | {fmt.format(pre[key])} | {fmt.format(post[key]) if key in post else '-'} |")
    row("axis n (rotation IMU frame)", "n_rot_imu", "{}")
    row("angle n to the rotation IMU z axis (deg; mount record: z along the motor axis)", "angle_to_rot_imu_z_deg", "{:.2f}")
    row("slope q_l vs q_e", "slope_ql_vs_qe", "{:.4f}")
    row("R^2", "r2", "{:.5f}")
    row("slope q_l vs q_e, with tau regressor", "slope_ql_vs_qe_with_tau", "{:.4f}")
    row("tau coefficient (rad/(N*m))", "tau_coefficient_rad_per_Nm", "{:+.5f}")
    row("swing torque range (N*m)", "tau_range_sine_Nm", "{:.2f}")
    row("off-axis rotation RMS (deg)", "off_axis_rms_deg", "{:.3f}")
    row("rotation IMU time offset (s)", "rot_imu_time_offset_s", "{:.4f}")
    row("rate cross-correlation peak", "xcorr_peak", "{:.3f}")
    if "pre_post_axis_angle_deg" in axis:
        L.append(f"\nAxis change pre to post: {axis['pre_post_axis_angle_deg']:.2f} deg; slope change {axis['pre_post_slope_change']:+.4f}.")
    L.append(f"\n{axis['guide_axis_statement']}. The time offset is taken against the encoder rate because the pelvis "
             "IMU is fixed on the jig and has no rate signal to correlate.\n")
    L.append("## Compliance\n")
    L.append("c covers the path from the pelvis IMU to the roll housing IMU and so includes the tilt compliance of the hip yaw bearing.\n")
    L.append("| Fit | c (mrad/(N*m)) | SE | b (mrad) | R^2 | n |\n|---|---|---|---|---|---|")
    for k, f in fit["fits"].items():
        if f:
            L.append(f"| {k} | {f['c_mrad_per_Nm']:.3f} | {f['c_se_mrad_per_Nm']:.3f} | {1e3 * f['b_rad']:.3f} | {f['r2']:.5f} | {f['n']} |")
    for r, f in fit["per_rep"].items():
        L.append(f"| rep {r} | {f['c_mrad_per_Nm']:.3f} | {f['c_se_mrad_per_Nm']:.3f} | {1e3 * f['b_rad']:.3f} | {f['r2']:.5f} | {f['n']} |")
    if fit["per_rep_c_std_mrad_per_Nm"] is not None:
        L.append(f"\nPer repetition: c = {fit['per_rep_c_mean_mrad_per_Nm']:.3f} +- {fit['per_rep_c_std_mrad_per_Nm']:.3f} mrad/(N*m) (mean +- std).")
    if fit["check_run_fit"]:
        L.append(f"Check run (+-{meta['sequence']['first_check_max']:g} N*m): c = {fit['check_run_fit']['c_mrad_per_Nm']:.3f} mrad/(N*m).")
    bl = fit["backlash_zero_jump"]
    if bl:
        L.append(f"Zero-torque jump (middle 0 from + minus final 0 from -): " + ", ".join(f"rep {b['rep']} {b['jump_mrad']:.3f}" for b in bl) + " mrad.")
    if fit["intercept_difference_pos_minus_neg_mrad"] is not None:
        L.append(f"Intercept difference positive - negative fit: {fit['intercept_difference_pos_minus_neg_mrad']:.3f} mrad.")
    hy = fit["hysteresis_inc_minus_dec"]
    if hy:
        L.append("Hysteresis delta(increasing) - delta(decreasing), mrad: " + ", ".join(f"{k} N*m {v['mean_mrad']:.3f}" for k, v in hy.items()) + ".")
    lc = fit["link_check"]
    L.append(f"Link rotation during the holds: max |dq_l| {lc['max_abs_dql_mrad']:.3f} mrad vs max |delta| {lc['max_abs_delta_mrad']:.3f} mrad "
             f"(ratio {lc['ratio']:.3f}); max logged housing rotation {lc['max_link_rotation_deg_logged']:.3f} deg.")
    tc = fit["torque_consistency"]
    L.append(f"Torque consistency, {tc['kind']}: mean {tc['mean']:.3f} (min {tc['min']:.3f}, max {tc['max']:.3f}, n {tc['n']}).")
    for p, b in fit["baselines"].items():
        L.append(f"{p}: q_e std {b['qe_std_mrad']:.3f} mrad, q_l std {b['ql_std_mrad']:.3f} mrad, drift q_e {b['qe_drift_mrad_per_min']:+.3f} / "
                 f"q_l {b['ql_drift_mrad_per_min']:+.3f} mrad/min, tau {b['tau_mean']:+.3f} +- {b['tau_std']:.3f} N*m.")
    L.append(f"\nAll-holds fit: c = {a['c_mrad_per_Nm']:.3f} mrad/(N*m), R^2 = {a['r2']:.5f}.\n")
    L.append("## Anomalies and notes\n")
    L += [f"- {w}" for w in warnings] or ["- none recorded by the analysis"]
    L.append("\n## Files\n\n`holds_*.csv` per hold, `axis_cal_*.json`, `fit_*.json`, `fig_delta_tau_*.pdf`, `fig_residual_*.pdf`.")
    open(os.path.join(out, "README.md"), "w").write("\n".join(L) + "\n")


if __name__ == "__main__":
    main()
