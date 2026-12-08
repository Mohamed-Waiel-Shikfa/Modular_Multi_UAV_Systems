"""Realism and mission metrics of one run, from its true-state flight log and run summary (evidence harness).

Inputs: the flight log of save_log (utils/flight_log.py: timestamps (N, K) s; states (N, 16, K) as Logger stores
them, TRUE state: pos 0:3 world m, vel 3:6 world m/s, roll/pitch/yaw 6:9 rad, body rates 9:12 rad/s, commanded
rotor RPM 12:16; controls (N, 12, K), target position 0:3 world m) and the summary JSON (utils/run_summary.py).
Use log_rate >= 120 Hz so the 1-50 Hz band is resolved (the harness logs at 240 Hz).

Windows (sim time): task: hover -> the second half of the flight. task: dock -> tracking over CIRCLE if flown,
else over the second half of HOVER; hover metrics over the second half of HOVER (the whole of HOVER if that half
is under 0.5 s). Phases come from the summary (mission.py phase trace).

Metrics (NaN when not defined for the run):
  tracking_rmse_mm  RMS of |centroid - target centroid| over the tracking window, mm (all modules' true positions)
  hover_jitter_mm   RMS 3-D deviation of the centroid from its mean over the hover window, mm
  pos_psd_mm2       centroid position band power 1-50 Hz (Welch, detrended, x+y+z), mm^2
  att_psd_deg2      roll+pitch band power 1-50 Hz, mean over modules, deg^2
  motor_cmd_cv      std/mean of each commanded rotor RPM over the hover window, mean over rotors (cf. Garanger 2026)
  dock_time_s       sim time of the snap, s;  snap_success 1/0
  peak_downwash_N   largest realism diagnostic whose name contains "downwash", N (if the aero layer reports one)
  checks_pass       1 if every self-check passed, else 0;  wall_s  whole-run wall time, s
"""
from pathlib import Path

import numpy as np

NAMES = ("tracking_rmse_mm", "hover_jitter_mm", "pos_psd_mm2", "att_psd_deg2", "motor_cmd_cv", "dock_time_s",
         "snap_success", "peak_downwash_N", "checks_pass", "wall_s")
BAND = (1.0, 50.0)          # Hz


def load_log(path):
    """{timestamps, states, controls} of a save-flight-*.npy (an npz) file."""
    with np.load(Path(path)) as d:
        return {k: d[k] for k in ("timestamps", "states", "controls")}


def band_power(x, fs, lo, hi):
    """Power of signal x (sampled at fs Hz) between lo and hi Hz (Welch, Hann, linear detrend), units of x^2."""
    from scipy.signal import welch
    x = np.asarray(x, float)
    if x.size < 16:
        return np.nan
    f, p = welch(x, fs=fs, nperseg=min(x.size, 512), detrend="linear")
    m = (f >= lo) & (f <= min(hi, fs / 2))
    return float(np.sum(p[m]) * (f[1] - f[0])) if m.any() else np.nan


def windows(summary, t):
    """(tracking mask, hover mask) over the log times t."""
    def between(a, b):
        return (t >= a) & (t <= b)
    if summary.get("task") == "hover":
        T = summary.get("hover_duration") or t[-1]
        w = between(T / 2, T)
        return w, w
    ph = (summary.get("missions") or [{}])[0].get("phases", {})
    hover = None
    if "HOVER" in ph:
        a, b = ph["HOVER"]
        hover = between((a + b) / 2, b) if b - a >= 1.0 else between(a, b)
    track = between(*ph["CIRCLE"]) if "CIRCLE" in ph else hover
    if hover is None:
        hover = np.zeros_like(t, bool)
    return (track if track is not None else hover), hover


def metrics(summary, log):
    """{name: value} for one run (see the module docstring)."""
    out = dict.fromkeys(NAMES, np.nan)
    out["wall_s"] = summary.get("wall_s", np.nan)
    checks = summary.get("checks") or {}
    out["checks_pass"] = float(bool(checks) and all(checks.values()))
    if summary.get("task") != "hover":
        mlog = (summary.get("missions") or [{}])[0].get("log", {})
        out["snap_success"] = float("snap" in mlog)
        out["dock_time_s"] = mlog["snap"]["t"] if "snap" in mlog else np.nan
    dw = [v for k, v in (summary.get("diagnostics") or {}).items() if "downwash" in k and v is not None]
    if dw:
        out["peak_downwash_N"] = float(np.max(dw))
    if log is None:
        return out
    t, S, C = log["timestamps"][0], log["states"], log["controls"]
    fs = 1.0 / np.median(np.diff(t)) if t.size > 1 else np.nan
    com, target = S[:, 0:3].mean(0), C[:, 0:3].mean(0)            # (3, K)
    track, hover = windows(summary, t)
    if track.sum() >= 2:
        e = com[:, track] - target[:, track]
        out["tracking_rmse_mm"] = 1e3 * float(np.sqrt(np.mean(np.sum(e ** 2, axis=0))))
    if hover.sum() >= 2:
        p = com[:, hover]
        out["hover_jitter_mm"] = 1e3 * float(np.sqrt(np.mean(np.sum((p - p.mean(1, keepdims=True)) ** 2, axis=0))))
        out["pos_psd_mm2"] = 1e6 * sum(band_power(p[k], fs, *BAND) for k in range(3))
        rp = np.degrees(S[:, 6:8][:, :, hover])                    # (N, 2, k) roll, pitch
        out["att_psd_deg2"] = float(np.mean([band_power(rp[n, k], fs, *BAND) for n in range(len(S)) for k in range(2)])
                                    * 2)
        rpm = S[:, 12:16][:, :, hover]
        mean = rpm.mean(-1)
        with np.errstate(invalid="ignore", divide="ignore"):
            cv = np.where(mean > 0, rpm.std(-1) / mean, np.nan)
        out["motor_cmd_cv"] = float(np.nanmean(cv)) if np.isfinite(cv).any() else np.nan
    return out
