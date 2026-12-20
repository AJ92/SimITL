"""Automated motor+propeller+battery system identification for SimITL / Pr0Drone.

Decodes a Betaflight Blackbox (.bbl) SYS_ID thrust-stand log, fits SimITL
physics parameters in decoupled physical stages, writes new '-measured'
Pr0Drone component/quad JSONs, verifies them against the real C++
`simitl-replicator` binary, and emits diagnostic plots + JSON summary.
"""

from __future__ import annotations

import argparse
import json
import math
import re
import subprocess
import tempfile
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.optimize import least_squares

from bbl_decoder import (
    SysIdSegments,
    ThrustStandTrace,
    decode_bbl,
    extract_thrust_stand_trace,
    load_tuner_csv,
    segment_sysid_trace,
)
from config_io import QuadConfigBundle, load_quad_bundle, write_measured_bundle
from sim_model import (
    MotorPropParams,
    eddy_core_loss_torque,
    esc_effective_duty,
    prop_thrust_static,
    simulate_motor_trace,
)


def _measure_noload_kv(noload_bbl_path: str | Path) -> Tuple[Optional[float], Dict[str, Any]]:
    """Measure exact motor KV from a prop-off no-load BBL log (e.g. 50% / 100% spin)."""
    bbl = decode_bbl(noload_bbl_path)
    trace = extract_thrust_stand_trace(bbl)
    t, u, v, rpm = trace.time_s, trace.throttle, trace.vbat_v, trace.rpm
    dt = np.gradient(t)
    drpm = np.abs(np.gradient(rpm) / np.maximum(dt, 1e-4))
    steady = (u > 0.25) & (rpm > 3000.0) & (drpm < 3000.0) & (v > 3.0)

    levels: List[Dict[str, Any]] = []
    if np.any(steady):
        u_round = np.round(u[steady], 2)
        for lv in sorted(set(u_round)):
            m = steady & (np.abs(u - lv) < 0.015)
            if int(np.sum(m)) < 30:
                continue
            um = float(np.median(u[m]))
            vm = float(np.median(v[m]))
            rm = float(np.median(rpm[m]))
            levels.append({
                "throttle": round(um, 4),
                "vbat_v": round(vm, 2),
                "rpm": round(rm, 1),
                "kv": round(rm / (um * vm), 1),
                "samples": int(np.sum(m)),
            })

    # Prefer >=90% throttle steady frames (zero PWM switching), else >=45% throttle
    hi = steady & (u >= 0.90)
    mid = steady & (u >= 0.45)
    sel = hi if int(np.sum(hi)) >= 50 else mid
    if int(np.sum(sel)) < 30:
        return None, {
            "bbl": str(Path(noload_bbl_path).resolve()),
            "measured_kv": None,
            "levels": levels,
        }

    kv_vals = rpm[sel] / (u[sel] * v[sel])
    kv_meas = float(np.median(kv_vals))
    return kv_meas, {
        "bbl": str(Path(noload_bbl_path).resolve()),
        "measured_kv": round(kv_meas, 1),
        "samples": int(np.sum(sel)),
        "levels": levels,
    }


def _parse_prop_diameter_inch(prop_name: str, fallback: float = 5.0) -> float:
    """Extract propeller diameter in inches from names like 'SProp 4x3x3' or '5.1x4.3x3'."""
    m = re.search(r"(\d+(?:\.\d+)?)\s*[xX×]", prop_name)
    if m:
        val = float(m.group(1))
        if 1.0 <= val <= 15.0:
            return val
    return fallback


def _parse_prop_pitch_inch(prop_name: str, config_pitch: Optional[float] = None) -> Optional[float]:
    """Resolve propeller pitch in inches from config field or names like 'SProp 4x3x3'."""
    if config_pitch is not None and 0.5 <= float(config_pitch) <= 15.0:
        return float(config_pitch)
    m = re.search(r"\d+(?:\.\d+)?\s*[xX×]\s*(\d+(?:\.\d+)?)", prop_name)
    if m:
        val = float(m.group(1))
        if 0.5 <= val <= 15.0:
            return val
    return None


def _estimate_motor_poles_fft(
    trace: ThrustStandTrace, seg: SysIdSegments, erpm_raw: Optional[np.ndarray], header_poles: int
) -> Dict[str, Any]:
    """Verify/estimate true motor pole count by matching gyroUnfilt 1x FFT peak against eRPM."""
    result: Dict[str, Any] = {
        "bbl_header": header_poles,
        "fft_estimated": None,
        "confidence": None,
        "match": None,
    }
    if erpm_raw is None or np.all(trace.gyro_unfilt == 0):
        return result

    dt = float(np.median(np.diff(trace.time_s)))
    fs = 1.0 / max(dt, 1e-5)
    nyq = 0.5 * fs
    candidates = [8, 10, 12, 14, 16]
    scores = {p: 0.0 for p in candidates}
    used_plateaus = 0

    for a, b in seg.plateaus[1:]:  # skip idle plateau (low SNR)
        m = (trace.time_s >= a) & (trace.time_s <= b)
        n = int(np.sum(m))
        if n < 128:
            continue
        f_erpm = float(np.median(erpm_raw[m])) * 100.0 / 60.0
        if f_erpm < 200.0:
            continue

        g = trace.gyro_unfilt[m]
        g = g - np.mean(g, axis=0, keepdims=True)
        win = np.hanning(n)[:, None]
        spec = np.abs(np.fft.rfft(g * win, axis=0))
        mag = np.linalg.norm(spec, axis=1)
        freqs = np.fft.rfftfreq(n, d=dt)

        # Only score plateaus where at least 12-pole and 14-pole fundamentals are below Nyquist
        if (f_erpm / 6.0) >= nyq * 0.92:
            continue
        used_plateaus += 1
        for p in candidates:
            f_cand = f_erpm / (p / 2.0)
            if 35.0 <= f_cand < nyq * 0.95:
                fm = (freqs >= f_cand - 6.0) & (freqs <= f_cand + 6.0)
                if np.any(fm):
                    scores[p] += float(np.max(mag[fm]))

    if used_plateaus == 0 or max(scores.values()) <= 0.0:
        return result

    ranked = sorted(scores.items(), key=lambda kv: kv[1], reverse=True)
    best_poles, best_score = ranked[0]
    second_score = ranked[1][1] if len(ranked) > 1 else 0.0
    conf = best_score / max(second_score, 1e-6)

    result["fft_estimated"] = int(best_poles)
    result["confidence"] = round(float(conf), 2)
    result["match"] = bool(best_poles == header_poles)
    return result


def _estimate_kv_from_plateaus(
    trace: ThrustStandTrace, seg: SysIdSegments, rated_kv: float, kv_tol_pct: float = 5.0
) -> Tuple[float, Dict[str, Any]]:
    """Current-free motor KV regression from steady plateaus: u*V = c0 + (1/KV)*RPM + cT*T."""
    u_l, v_l, rpm_l, t_l = [], [], [], []
    for a, b in seg.plateaus:
        m = (trace.time_s >= a) & (trace.time_s <= b)
        if np.sum(m) < 10:
            continue
        rpm = float(np.median(trace.rpm[m]))
        if rpm < 2000.0:
            continue
        u_l.append(float(np.median(trace.throttle[m])))
        v_l.append(float(np.median(trace.vbat_v[m])))
        rpm_l.append(rpm)
        t_l.append(float(np.median(trace.thrust_n[m])))

    tol_frac = max(0.005, kv_tol_pct / 100.0)
    if len(rpm_l) < 3:
        return rated_kv, {
            "rated_kv": round(rated_kv, 1),
            "regression_kv": None,
            "anchor_kv": round(rated_kv, 1),
            "anchor_source": "rated_kv",
            "bound_pct": round(kv_tol_pct, 2),
            "bound_low": round(rated_kv * (1.0 - tol_frac), 1),
            "bound_high": round(rated_kv * (1.0 + tol_frac), 1),
        }

    u_a = np.asarray(u_l, dtype=np.float64)
    v_a = np.asarray(v_l, dtype=np.float64)
    rpm_a = np.asarray(rpm_l, dtype=np.float64)
    t_a = np.asarray(t_l, dtype=np.float64)
    volts = u_a * v_a

    A = np.column_stack([np.ones_like(rpm_a), rpm_a, t_a])
    coef, *_ = np.linalg.lstsq(A, volts, rcond=None)
    c0, inv_kv, c_t = float(coef[0]), float(coef[1]), float(coef[2])
    v_rmse = float(np.sqrt(np.mean((volts - A @ coef) ** 2)))

    if inv_kv > 1e-6:
        reg_kv = 1.0 / inv_kv
    else:
        reg_kv = rated_kv

    # Anchor +/-kv_tol_pct bounds on rated_kv when regression_kv agrees within +/-25%
    # (same motor class, keeps fit physically anchored to manufacturer spec);
    # otherwise anchor on regression_kv (e.g. fitting a new motor on a different base quad).
    if 500.0 <= reg_kv <= 30000.0:
        if abs(reg_kv - rated_kv) / max(rated_kv, 1.0) <= 0.25:
            anchor_kv = rated_kv
            anchor_source = "rated_kv"
        else:
            anchor_kv = reg_kv
            anchor_source = "regression_kv"
    else:
        anchor_kv = rated_kv
        anchor_source = "rated_kv"
    return anchor_kv, {
        "rated_kv": round(rated_kv, 1),
        "regression_kv": round(reg_kv, 1),
        "anchor_kv": round(anchor_kv, 1),
        "anchor_source": anchor_source,
        "regression_c0_v": round(c0, 4),
        "regression_cT_v_per_n": round(c_t, 4),
        "voltage_rmse_v": round(v_rmse, 4),
        "bound_pct": round(kv_tol_pct, 2),
        "bound_low": round(anchor_kv * (1.0 - tol_frac), 1),
        "bound_high": round(anchor_kv * (1.0 + tol_frac), 1),
    }


def _estimate_current_scale(
    trace: ThrustStandTrace,
    seg: SysIdSegments,
    kv_est: float,
    prop_diameter_in: float,
    fm: float = 0.65,
) -> Tuple[float, Dict[str, Any]]:
    """Estimate current sensor multiplier via actuator-disk momentum theory at high-load plateaus."""
    rho = 1.225
    radius_m = 0.5 * prop_diameter_in * 0.0254
    area_m2 = math.pi * radius_m * radius_m

    ratios: List[float] = []
    peak_ibat = 0.0
    peak_p_in = 0.0
    peak_p_ideal = 0.0

    # Use top 2 plateaus (P5, P6) where thrust & current SNR are highest
    for a, b in seg.plateaus[-2:]:
        m = (trace.time_s >= a) & (trace.time_s <= b)
        if np.sum(m) < 10:
            continue
        u = float(np.median(trace.throttle[m]))
        v = float(np.median(trace.vbat_v[m]))
        rpm = float(np.median(trace.rpm[m]))
        thrust = float(np.median(trace.thrust_n[m]))
        ibat = float(np.median(trace.ibat_a[m]))
        if thrust <= 0.1 or rpm <= 1000.0 or ibat <= 0.05:
            continue

        p_ideal = (thrust ** 1.5) / math.sqrt(2.0 * rho * area_m2)
        p_mech = p_ideal / fm
        back_emf = rpm / max(kv_est, 100.0)
        i_phase_est = p_mech / max(back_emf, 0.5)
        i_bat_est = u * i_phase_est
        ratios.append(i_bat_est / ibat)

        if thrust >= peak_p_ideal or ibat > peak_ibat:
            peak_ibat = ibat
            peak_p_in = v * ibat
            peak_p_ideal = p_ideal

    est_scale = float(np.clip(np.median(ratios), 0.25, 6.0)) if ratios else 1.0
    return est_scale, {
        "prop_diameter_in": round(prop_diameter_in, 2),
        "assumed_figure_of_merit": fm,
        "peak_logged_ibat_a": round(peak_ibat, 2),
        "peak_logged_power_w": round(peak_p_in, 1),
        "peak_ideal_power_w": round(peak_p_ideal, 1),
        "estimated_scale": round(est_scale, 3),
    }


def _fit_static_thrust(
    trace: ThrustStandTrace, seg: SysIdSegments, initial_max_rpm: float
) -> Tuple[float, float, float]:
    """Stage 1: Fit propMaxRpm, propAFactor, propThrustFactor.z from RPM -> Thrust."""
    rpms: List[float] = []
    thrusts: List[float] = []

    for a, b in seg.plateaus:
        m = (trace.time_s >= a) & (trace.time_s <= b)
        if np.sum(m) > 10:
            rpms.append(float(np.median(trace.rpm[m])))
            thrusts.append(float(np.median(trace.thrust_n[m])))

    # Also include quasi-steady samples from the full active trace (|dRPM/dt| small)
    dt = np.gradient(trace.time_s)
    drpm_dt = np.abs(np.gradient(trace.rpm) / np.maximum(dt, 1e-4))
    steady_mask = (trace.rpm > 2000.0) & (trace.thrust_n > 0.02) & (drpm_dt < 8000.0)
    if np.sum(steady_mask) > 50:
        # Bin by RPM so high-density plateaus don't bias the curve
        bins = np.linspace(2000.0, float(trace.rpm.max()), 16)
        for lo, hi in zip(bins[:-1], bins[1:]):
            bm = steady_mask & (trace.rpm >= lo) & (trace.rpm < hi)
            if np.sum(bm) >= 10:
                rpms.append(float(np.median(trace.rpm[bm])))
                thrusts.append(float(np.median(trace.thrust_n[bm])))

    r_arr = np.asarray(rpms, dtype=np.float64)
    t_arr = np.asarray(thrusts, dtype=np.float64)

    # T(rpm) = b * rpm + a * rpm^2
    A = np.column_stack([r_arr, r_arr * r_arr])
    res = least_squares(
        lambda x: A @ x - t_arr,
        x0=[0.0, float(t_arr.max() / max(r_arr.max() ** 2, 1.0))],
        bounds=([-1e-2, 0.0], [1e-2, 1e-6]),
    )
    b_coef, a_coef = float(res.x[0]), float(res.x[1])

    peak_rpm = float(np.percentile(trace.rpm, 99.5))
    # Give ~28% headroom above static peak RPM so forward-flight unloading stays within propMaxRpm
    prop_max_rpm = round(max(peak_rpm * 1.28, initial_max_rpm * 0.5, 10000.0), -2)
    prop_thrust_z = max(0.1, b_coef * prop_max_rpm + a_coef * prop_max_rpm * prop_max_rpm)
    return prop_max_rpm, a_coef, prop_thrust_z


def _fit_steady_electromech(
    trace: ThrustStandTrace,
    seg: SysIdSegments,
    prop_max_rpm: float,
    prop_a: float,
    prop_z: float,
    init_kv: float,
    init_r: float,
    init_i0: float,
    init_tf: float,
    kv_bounds: Tuple[float, float],
) -> Tuple[float, float, float, float]:
    """Stage 2: Fit (motorKV, motorR, motorI0, propTorqueFactor) from steady plateaus."""
    pts = []
    for a, b in seg.plateaus:
        m = (trace.time_s >= a) & (trace.time_s <= b)
        if np.sum(m) < 10:
            continue
        rpm = float(np.median(trace.rpm[m]))
        if rpm < 2000.0:
            continue
        pts.append((
            float(np.median(trace.throttle[m])),
            float(np.median(trace.vbat_v[m])),
            rpm,
            float(np.median(trace.thrust_n[m])),
            float(np.median(trace.ibat_a[m])),
        ))

    u_p = np.array([p[0] for p in pts])
    v_p = np.array([p[1] for p in pts])
    rpm_p = np.array([p[2] for p in pts])
    t_p = np.array([p[3] for p in pts])
    i_p = np.array([p[4] for p in pts])

    max_rpm = max(float(rpm_p.max()), 1.0)
    max_i = max(float(i_p.max()), 0.5)

    def residuals(x: np.ndarray) -> np.ndarray:
        kv, r, i0, tf = x
        volts = esc_effective_duty(kv, r, u_p) * v_p
        # Predict steady-state torque balance including Km-scaled eddy core loss.
        i_elec = (volts - rpm_p / kv) / r
        eddy_torque = eddy_core_loss_torque(kv, r, rpm_p)
        m_torque = (i_elec - i0) * (8.3 / kv) - eddy_torque
        p_torque = prop_thrust_static(rpm_p, prop_max_rpm, prop_a, prop_z) * tf
        # Express torque balance error in RPM-equivalent units for well-scaled optimization.
        rpm_eq_err = (m_torque - p_torque) * (kv * r / (8.3 / kv)) / max_rpm
        ibat_pred = np.abs(i_elec) * u_p
        i_err = (ibat_pred - i_p) / max_i
        return np.concatenate([rpm_eq_err * 1.5, i_err * 1.0])

    x0 = np.array([init_kv, init_r, init_i0, init_tf], dtype=np.float64)
    lb = np.array([kv_bounds[0], 0.015, 0.05, 0.0005])
    ub = np.array([kv_bounds[1], 1.5, 3.5, 0.05])
    x0 = np.clip(x0, lb + 1e-6, ub - 1e-6)

    res = least_squares(residuals, x0=x0, bounds=(lb, ub), x_scale="jac", max_nfev=400)
    return tuple(float(v) for v in res.x)


def _fit_dynamic_trace(
    trace: ThrustStandTrace,
    seg: SysIdSegments,
    init_params: MotorPropParams,
    kv_bounds: Tuple[float, float],
    open_loop: bool = True,
) -> MotorPropParams:
    """Stage 3: Full time-series dynamic fit for propInertia + electromechanical refinement."""
    # Focus optimization window on active SYS_ID waveform (from preroll end through chirp end + 0.3s)
    t_start = max(0.0, seg.active_start_s - 0.1)
    t_end = min(float(trace.time_s[-1]), seg.phase3_window[1] + 0.3)
    mask = (trace.time_s >= t_start) & (trace.time_s <= t_end)

    t_sub = trace.time_s[mask]
    u_sub = trace.throttle[mask]
    v_sub = trace.vbat_v[mask]
    rpm_sub = trace.rpm[mask]
    thrust_sub = trace.thrust_n[mask]
    ibat_sub = trace.ibat_a[mask]

    # Weight Phase 2 (steps) and Phase 3 (chirp) higher for inertia identification
    p2_mask = (t_sub >= seg.phase2_window[0]) & (t_sub <= seg.phase2_window[1])
    p3_mask = (t_sub >= seg.phase3_window[0]) & (t_sub <= seg.phase3_window[1])
    w_time = np.ones_like(t_sub)
    w_time[p2_mask] = 2.0
    w_time[p3_mask] = 1.5
    # Downweight very low RPM (<1500) where ESC startup/commutation differs from ideal DC motor
    w_time[rpm_sub < 1500.0] *= 0.25

    max_rpm = max(float(rpm_sub.max()), 1.0)
    max_t = max(float(thrust_sub.max()), 0.1)
    max_i = max(float(np.percentile(ibat_sub, 98)), 0.5)

    # Optimize [kv, r, i0, torque_factor, log10(inertia)]
    x0 = np.array([
        init_params.motor_kv,
        init_params.motor_r,
        init_params.motor_i0,
        init_params.prop_torque_factor,
        np.log10(max(init_params.prop_inertia, 1e-7)),
    ], dtype=np.float64)

    lb = np.array([
        kv_bounds[0],
        0.015,
        0.05,
        0.0005,
        -7.5,  # 3.16e-8 kg*m^2
    ])
    ub = np.array([
        kv_bounds[1],
        1.5,
        3.5,
        0.05,
        -4.0,  # 1e-4 kg*m^2
    ])
    x0 = np.clip(x0, lb + 1e-6, ub - 1e-6)

    # Subsample residuals every 2 ms for fast optimization (still 500 Hz Nyquist >> 6 Hz chirp)
    stride = 2

    def residuals(x: np.ndarray) -> np.ndarray:
        p = MotorPropParams(
            motor_kv=float(x[0]),
            motor_r=float(x[1]),
            motor_i0=float(x[2]),
            prop_max_rpm=init_params.prop_max_rpm,
            prop_a_factor=init_params.prop_a_factor,
            prop_thrust_z=init_params.prop_thrust_z,
            prop_torque_factor=float(x[3]),
            prop_inertia=float(10.0 ** x[4]),
            motor_rth=init_params.motor_rth,
            motor_cth=init_params.motor_cth,
            ambient_temp=init_params.ambient_temp,
        )
        rpm_sim, t_sim, ibat_sim, _ = simulate_motor_trace(t_sub, u_sub, v_sub, p, open_loop=open_loop)
        w = w_time[::stride]
        r_rpm = w * (rpm_sim[::stride] - rpm_sub[::stride]) / max_rpm
        r_t = 0.8 * w * (t_sim[::stride] - thrust_sub[::stride]) / max_t
        r_i = 0.5 * w * (ibat_sim[::stride] - ibat_sub[::stride]) / max_i
        return np.concatenate([r_rpm, r_t, r_i])

    res = least_squares(residuals, x0=x0, bounds=(lb, ub), x_scale="jac", max_nfev=160, xtol=1e-4, ftol=1e-4)
    return MotorPropParams(
        motor_kv=float(res.x[0]),
        motor_r=float(res.x[1]),
        motor_i0=float(res.x[2]),
        prop_max_rpm=init_params.prop_max_rpm,
        prop_a_factor=init_params.prop_a_factor,
        prop_thrust_z=init_params.prop_thrust_z,
        prop_torque_factor=float(res.x[3]),
        prop_inertia=float(10.0 ** res.x[4]),
        motor_rth=init_params.motor_rth,
        motor_cth=init_params.motor_cth,
        ambient_temp=init_params.ambient_temp,
    )


def _fit_battery_sag(trace: ThrustStandTrace, seg: SysIdSegments, cell_count: int) -> Tuple[float, float]:
    """Stage 4: Estimate pack internal resistance R_bat and 4-motor maxVoltageSag."""
    m = (trace.time_s >= seg.active_start_s) & (trace.time_s <= seg.phase3_window[1])
    i_vals = trace.ibat_raw_a[m]
    v_vals = trace.vbat_v[m]

    # Linear regression V = V_oc - R_bat * I
    A = np.column_stack([np.ones_like(i_vals), -i_vals])
    coef, *_ = np.linalg.lstsq(A, v_vals, rcond=None)
    r_bat = max(0.005, float(coef[1]))

    # Peak steady 1-motor current (from P6 plateau)
    p6_a, p6_b = seg.plateaus[-1]
    p6_m = (trace.time_s >= p6_a) & (trace.time_s <= p6_b)
    i_full_1m = float(np.median(trace.ibat_a[p6_m])) if np.sum(p6_m) > 10 else float(np.percentile(trace.ibat_a, 98))

    # physics.cpp applies maxVoltageSag * powerFactor^2 for all 4 motors at full throttle
    max_sag = float(np.clip(4.0 * r_bat * i_full_1m, 0.2, cell_count * 0.9))
    return r_bat, max_sag


def _fit_gyro_harmonics(trace: ThrustStandTrace, seg: SysIdSegments) -> Tuple[Optional[float], Optional[float]]:
    """Stage 5: Estimate propHarmonic1Amp (2x) and propHarmonic2Amp (3x) relative to 1x RPM."""
    if np.all(trace.gyro_unfilt == 0):
        return None, None

    dt = float(np.median(np.diff(trace.time_s)))
    fs = 1.0 / max(dt, 1e-5)
    nyq = 0.5 * fs

    h1_ratios: List[float] = []
    h2_ratios: List[float] = []

    for a, b in seg.plateaus[1:]:  # skip idle plateau
        m = (trace.time_s >= a) & (trace.time_s <= b)
        n = int(np.sum(m))
        if n < 128:
            continue
        f1 = float(np.median(trace.rpm[m])) / 60.0
        if f1 < 40.0 or 2.0 * f1 >= nyq * 0.95:
            continue

        g = trace.gyro_unfilt[m]
        g = g - np.mean(g, axis=0, keepdims=True)
        win = np.hanning(n)[:, None]
        spec = np.abs(np.fft.rfft(g * win, axis=0))
        mag = np.linalg.norm(spec, axis=1)
        freqs = np.fft.rfftfreq(n, d=dt)

        def peak_near(f_target: float, bw: float = 10.0) -> float:
            fm = (freqs >= f_target - bw) & (freqs <= f_target + bw)
            return float(np.max(mag[fm])) if np.any(fm) else 0.0

        a1 = peak_near(f1)
        if a1 <= 1e-6:
            continue
        a2 = peak_near(2.0 * f1)
        h1_ratios.append(a2 / a1)
        if 3.0 * f1 < nyq * 0.95:
            a3 = peak_near(3.0 * f1)
            h2_ratios.append(a3 / a1)

    h1 = float(np.clip(np.median(h1_ratios), 0.0, 2.0)) if h1_ratios else None
    h2 = float(np.clip(np.median(h2_ratios), 0.0, 2.0)) if h2_ratios else None
    return h1, h2


def _measure_step_times(
    time_s: np.ndarray, rpm: np.ndarray, seg: SysIdSegments
) -> Tuple[float, float]:
    """Compute ensemble-averaged T90 spool-up and T10 spool-down times (ms) on Phase 2."""
    t90s: List[float] = []
    t10s: List[float] = []

    for t_up in seg.step_up_times:
        pre = (time_s >= t_up - 0.15) & (time_s < t_up - 0.01)
        post = (time_s >= t_up + 0.25) & (time_s <= t_up + 0.39)
        win = (time_s >= t_up) & (time_s <= t_up + 0.4)
        if np.sum(pre) < 5 or np.sum(post) < 5:
            continue
        r0 = float(np.median(rpm[pre]))
        r1 = float(np.median(rpm[post]))
        target = r0 + 0.9 * (r1 - r0)
        idx = np.where(win & (rpm >= target))[0]
        if len(idx) > 0:
            t90s.append((float(time_s[idx[0]]) - t_up) * 1000.0)

    for t_dn in seg.step_down_times:
        pre = (time_s >= t_dn - 0.15) & (time_s < t_dn - 0.01)
        post = (time_s >= t_dn + 0.30) & (time_s <= t_dn + 0.48)
        win = (time_s >= t_dn) & (time_s <= t_dn + 0.48)
        if np.sum(pre) < 5 or np.sum(post) < 5:
            continue
        r0 = float(np.median(rpm[pre]))
        r1 = float(np.median(rpm[post]))
        target = r1 + 0.1 * (r0 - r1)
        idx = np.where(win & (rpm <= target))[0]
        if len(idx) > 0:
            t10s.append((float(time_s[idx[0]]) - t_dn) * 1000.0)

    return (
        float(np.mean(t90s)) if t90s else float("nan"),
        float(np.mean(t10s)) if t10s else float("nan"),
    )


def _run_cpp_replicator(
    exe_path: Path, quad_json: Path, trace: ThrustStandTrace, out_csv: Path
) -> Dict[str, np.ndarray]:
    """Run the real C++ simitl-replicator binary on the recorded (time, throttle, vbat) trace."""
    with tempfile.NamedTemporaryFile("w", suffix=".csv", delete=False, encoding="utf-8") as tmp:
        tmp_path = Path(tmp.name)
        tmp.write("time_s,throttle,vbat\n")
        for t, u, v in zip(trace.time_s, trace.throttle, trace.vbat_v):
            tmp.write(f"{t:.6f},{u:.6f},{v:.4f}\n")
    try:
        cmd = [
            str(exe_path),
            "--config", str(quad_json),
            "--out", str(out_csv),
            "--trace", str(tmp_path),
            "--single-motor",
            "--no-variance",
        ]
        subprocess.run(cmd, check=True, capture_output=True, text=True)
    finally:
        tmp_path.unlink(missing_ok=True)
    return load_tuner_csv(out_csv)


def _metrics(real: np.ndarray, sim: np.ndarray, mask: np.ndarray) -> Tuple[float, float]:
    y = real[mask]
    yhat = sim[mask]
    rmse = float(np.sqrt(np.mean((yhat - y) ** 2)))
    ss_res = float(np.sum((y - yhat) ** 2))
    ss_tot = float(np.sum((y - np.mean(y)) ** 2))
    r2 = 1.0 - ss_res / max(ss_tot, 1e-12)
    return rmse, r2


def _plot_report(
    out_png: Path,
    trace: ThrustStandTrace,
    seg: SysIdSegments,
    before: Dict[str, np.ndarray],
    after: Dict[str, np.ndarray],
) -> None:
    t = trace.time_s
    fig, axes = plt.subplots(2, 2, figsize=(15, 9), dpi=140)
    fig.suptitle("SimITL Replicator — Real Thrust Stand vs. Before / After C++ Sim", fontsize=13)

    # 1. Full RPM trace
    ax = axes[0, 0]
    ax.plot(t, trace.rpm, label="Real BBL", color="#111111", lw=1.2)
    ax.plot(t, before["RPM"], label="Before (C++ Sim)", color="#d62728", lw=1.0, alpha=0.75)
    ax.plot(t, after["RPM"], label="After (C++ Sim)", color="#1f77b4", lw=1.1, alpha=0.9)
    ax.set_title("Mechanical RPM (Full SYS_ID Run)")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("RPM")
    ax.grid(True, alpha=0.3)
    ax.legend(fontsize=8)

    # 2. Full Thrust trace
    ax = axes[0, 1]
    ax.plot(t, trace.thrust_n, label="Real BBL", color="#111111", lw=1.2)
    ax.plot(t, before["Thrust"], label="Before (C++ Sim)", color="#d62728", lw=1.0, alpha=0.75)
    ax.plot(t, after["Thrust"], label="After (C++ Sim)", color="#2ca02c", lw=1.1, alpha=0.9)
    ax.set_title("Static Thrust (N)")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Thrust (N)")
    ax.grid(True, alpha=0.3)
    ax.legend(fontsize=8)

    # 3. Zoomed Phase 2 Step Response (RPM)
    ax = axes[1, 0]
    p2_a, p2_b = seg.phase2_window
    m2 = (t >= p2_a + 0.35) & (t <= p2_b)
    ax.plot(t[m2], trace.rpm[m2], label="Real BBL", color="#111111", lw=1.4)
    ax.plot(t[m2], before["RPM"][m2], label="Before", color="#d62728", lw=1.1, alpha=0.75)
    ax.plot(t[m2], after["RPM"][m2], label="After", color="#1f77b4", lw=1.3, alpha=0.9)
    ax.set_title("Phase 2 Step Pairs (Spool-Up & Active Braking)")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("RPM")
    ax.grid(True, alpha=0.3)
    ax.legend(fontsize=8)

    # 4. Battery Current & Phase 3 Chirp Thrust
    ax = axes[1, 1]
    ibat_before = np.abs(before["Current"]) * trace.throttle
    ibat_after = np.abs(after["Current"]) * trace.throttle
    ax.plot(t, trace.ibat_a, label="Real I_bat", color="#111111", lw=1.1)
    ax.plot(t, ibat_before, label="Before I_bat", color="#d62728", lw=0.9, alpha=0.7)
    ax.plot(t, ibat_after, label="After I_bat", color="#ff7f0e", lw=1.1, alpha=0.9)
    ax.set_title("Battery Current (A)")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Current (A)")
    ax.grid(True, alpha=0.3)
    ax.legend(fontsize=8)

    plt.tight_layout()
    fig.savefig(out_png)
    plt.close(fig)


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Fit SimITL / Pr0Drone motor, propeller & battery parameters from a Betaflight BBL thrust-stand log."
    )
    parser.add_argument("--bbl", required=True, help="Path to Betaflight .bbl log")
    parser.add_argument("--noload-bbl", default=None, help="Optional prop-off no-load .bbl log for exact direct motorKV measurement")
    parser.add_argument("--quad", required=True, help="Path to base Pr0Drone quad JSON config")
    parser.add_argument("--suffix", default="measured", help="Suffix for generated component & quad configs (default: measured)")
    parser.add_argument("--out-dir", default="output", help="Directory for diagnostic plots, CSVs & fit summary")
    parser.add_argument("--sim-exe", default=None, help="Path to compiled simitl-replicator executable")
    parser.add_argument("--dwell", type=float, default=0.8, help="SYS_ID plateau dwell in seconds (default: 0.8)")
    parser.add_argument("--cycles", type=int, default=2, help="SYS_ID step pairs (default: 2)")
    parser.add_argument("--chirp", type=float, default=3.5, help="SYS_ID chirp duration in seconds (default: 3.5)")
    parser.add_argument("--kv-tol", type=float, default=5.0, help="Allowed +/-%% motorKV deviation around anchor when --noload-bbl is not supplied (default: 5.0)")
    parser.add_argument("--current-scale", default="auto", help="Multiplier for logged amperageLatest ('auto' uses momentum-theory estimation, or pass a float like 1.0)")
    parser.add_argument("--prop-inch", type=float, default=None, help="Propeller diameter in inches for auto current scaling (default: parsed from prop name)")
    parser.add_argument("--prop-pitch", type=float, default=None, help="Propeller pitch in inches for forward-flight thrust dropoff (default: propPitch config field or parsed from prop name)")
    parser.add_argument("--no-write", action="store_true", help="Do not write '-measured' JSON configs")
    args = parser.parse_args()

    out_dir = Path(args.out_dir).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)

    # 1. Decode BBL & segment SYS_ID waveform
    bbl = decode_bbl(args.bbl)
    trace = extract_thrust_stand_trace(bbl)
    seg = segment_sysid_trace(trace, plateau_dwell_s=args.dwell, step_pairs=args.cycles, chirp_duration_s=args.chirp)

    # 2. Load base Pr0Drone quad + component JSON bundle
    bundle = load_quad_bundle(args.quad)
    init_p = MotorPropParams(
        motor_kv=float(bundle.motor["motorKV"]),
        motor_r=float(bundle.motor["motorR"]),
        motor_i0=float(bundle.motor["motorI0"]),
        prop_max_rpm=float(bundle.prop["propMaxRpm"]),
        prop_a_factor=float(bundle.prop["propAFactor"]),
        prop_thrust_z=float(bundle.prop["propThrustFactor"]["z"]),
        prop_torque_factor=float(bundle.prop["propTorqueFactor"]),
        prop_inertia=float(bundle.prop["propInertia"]),
        motor_rth=float(bundle.motor.get("motorRth", 12.0)),
        motor_cth=float(bundle.motor.get("motorCth", 9.5)),
        ambient_temp=float(bundle.quad.get("ambientTemp", 25.0)),
    )
    cell_count = int(bundle.battery["batCellCount"])

    print(f"Decoded {len(trace.time_s)} frames ({trace.time_s[-1]:.2f}s), active motor[{trace.active_motor_idx}]")
    print(f"Base quad: {bundle.quad['name']} | motor={bundle.motor['name']} | prop={bundle.prop['name']} | bat={bundle.battery['name']}")

    # 2b. Diagnostics: motor pole verification (gyro FFT), KV estimate / no-load lock, and current scaling
    erpm_key = f"eRPM[{trace.active_motor_idx}]"
    erpm_raw = bbl.data.get(erpm_key)
    pole_diag = _estimate_motor_poles_fft(trace, seg, erpm_raw, bbl.motor_poles)
    anchor_kv, kv_diag = _estimate_kv_from_plateaus(trace, seg, init_p.motor_kv, kv_tol_pct=args.kv_tol)
    tol_frac = max(0.005, args.kv_tol / 100.0)
    kv_bounds = (anchor_kv * (1.0 - tol_frac), anchor_kv * (1.0 + tol_frac))

    if args.noload_bbl:
        noload_kv, noload_diag = _measure_noload_kv(args.noload_bbl)
        kv_diag["noload"] = noload_diag
        if noload_kv is not None:
            anchor_kv = noload_kv
            kv_bounds = (noload_kv * 0.995, noload_kv * 1.005)
            kv_diag["anchor_kv"] = round(noload_kv, 1)
            kv_diag["anchor_source"] = "noload_bbl"
            kv_diag["bound_pct"] = 0.5
            kv_diag["bound_low"] = round(kv_bounds[0], 1)
            kv_diag["bound_high"] = round(kv_bounds[1], 1)

    prop_diam_in = (
        args.prop_inch
        if args.prop_inch is not None
        else (float(bundle.prop["propDiameter"]) if bundle.prop.get("propDiameter") else _parse_prop_diameter_inch(str(bundle.prop.get("name", ""))))
    )
    est_cscale, curr_diag = _estimate_current_scale(trace, seg, anchor_kv, prop_diam_in)
    if str(args.current_scale).strip().lower() == "auto":
        applied_cscale = est_cscale
        curr_diag["mode"] = "auto"
    else:
        applied_cscale = float(args.current_scale)
        curr_diag["mode"] = "manual"
    curr_diag["applied_scale"] = round(applied_cscale, 3)

    if applied_cscale != 1.0:
        trace.ibat_a = trace.ibat_a * applied_cscale
        trace.ibat_raw_a = trace.ibat_raw_a * applied_cscale

    print(
        f"Motor poles check: BBL header={pole_diag['bbl_header']}, "
        f"gyro FFT={pole_diag['fft_estimated']} (conf={pole_diag['confidence']}x, match={pole_diag['match']})"
    )
    print(
        f"KV estimation ({kv_diag['anchor_source']}): anchor={kv_diag['anchor_kv']} KV, "
        f"loaded_reg={kv_diag.get('regression_kv')} KV, rated={kv_diag['rated_kv']} KV "
        f"-> constrained to [{kv_bounds[0]:.0f}, {kv_bounds[1]:.0f}] KV (+/-{kv_diag['bound_pct']}%)"
    )
    print(
        f"Current scaling ({curr_diag['mode']}, {prop_diam_in:.1f}\" prop): "
        f"peak logged={curr_diag['peak_logged_ibat_a']}A ({curr_diag['peak_logged_power_w']}W vs "
        f"{curr_diag['peak_ideal_power_w']}W ideal min) -> scale={applied_cscale:.3f}x"
    )

    # 3. Staged parameter identification
    prop_max_rpm, prop_a, prop_z = _fit_static_thrust(trace, seg, init_p.prop_max_rpm)
    kv2, r2, i02, tf2 = _fit_steady_electromech(
        trace, seg, prop_max_rpm, prop_a, prop_z,
        anchor_kv, init_p.motor_r, init_p.motor_i0, init_p.prop_torque_factor,
        kv_bounds=kv_bounds,
    )
    stage2_p = MotorPropParams(
        motor_kv=kv2, motor_r=r2, motor_i0=i02,
        prop_max_rpm=prop_max_rpm, prop_a_factor=prop_a, prop_thrust_z=prop_z,
        prop_torque_factor=tf2, prop_inertia=init_p.prop_inertia,
        motor_rth=init_p.motor_rth, motor_cth=init_p.motor_cth, ambient_temp=init_p.ambient_temp,
    )
    fitted_p = _fit_dynamic_trace(trace, seg, stage2_p, kv_bounds=kv_bounds, open_loop=True)
    r_bat, max_sag = _fit_battery_sag(trace, seg, cell_count)
    h1_amp, h2_amp = _fit_gyro_harmonics(trace, seg)

    # 4. Write new/overwritten '-measured' configs
    motor_updates = {
        "motorKV": round(fitted_p.motor_kv, 2),
        "motorR": round(fitted_p.motor_r, 5),
        "motorI0": round(fitted_p.motor_i0, 4),
    }
    prop_pitch_in = (
        float(args.prop_pitch)
        if args.prop_pitch is not None
        else _parse_prop_pitch_inch(str(bundle.prop.get("name", "")), bundle.prop.get("propPitch"))
    )
    prop_thrust_vec = dict(bundle.prop["propThrustFactor"])
    if prop_pitch_in is not None:
        # Anchor forward-flight velocity dropoff so propF(v) = 0 at effective pitch speed (~1.12 * pitch * propMaxRpm)
        v0_ms = max(5.0, 1.12 * (prop_pitch_in * 0.0254) * (fitted_p.prop_max_rpm / 60.0))
        prop_thrust_vec["x"] = round(-0.45 * fitted_p.prop_thrust_z / (v0_ms * v0_ms), 6)
        prop_thrust_vec["y"] = round(-0.55 * fitted_p.prop_thrust_z / v0_ms, 4)
    else:
        z_scale = fitted_p.prop_thrust_z / max(init_p.prop_thrust_z, 0.1)
        rpm_ratio = init_p.prop_max_rpm / max(fitted_p.prop_max_rpm, 1.0)
        prop_thrust_vec["x"] = round(float(prop_thrust_vec["x"]) * z_scale * rpm_ratio * rpm_ratio, 6)
        prop_thrust_vec["y"] = round(float(prop_thrust_vec["y"]) * z_scale * rpm_ratio, 4)
    prop_thrust_vec["z"] = round(fitted_p.prop_thrust_z, 4)
    prop_updates = {
        "propDiameter": round(float(prop_diam_in), 2),
        "propMaxRpm": round(fitted_p.prop_max_rpm, 1),
        "propAFactor": float(f"{fitted_p.prop_a_factor:.6e}"),
        "propTorqueFactor": round(fitted_p.prop_torque_factor, 6),
        "propInertia": float(f"{fitted_p.prop_inertia:.6e}"),
        "propThrustFactor": prop_thrust_vec,
    }
    if prop_pitch_in is not None:
        prop_updates["propPitch"] = round(prop_pitch_in, 2)
    if h1_amp is not None:
        prop_updates["propHarmonic1Amp"] = round(h1_amp, 4)
    if h2_amp is not None:
        prop_updates["propHarmonic2Amp"] = round(h2_amp, 4)

    battery_updates = {
        "batInternalR": round(r_bat, 4),
    }

    measured_bundle: Optional[QuadConfigBundle] = None
    if not args.no_write:
        measured_bundle = write_measured_bundle(
            bundle, motor_updates, prop_updates, battery_updates, suffix=args.suffix
        )
        print(f"Wrote measured quad config: {measured_bundle.quad_path}")

    # 5. Verify with real C++ simitl-replicator binary (fallback to Python twin if exe missing)
    default_exe = Path(__file__).resolve().parents[2] / "build" / "win" / "install" / "bin" / "simitl-replicator.exe"
    sim_exe = Path(args.sim_exe) if args.sim_exe else default_exe

    if sim_exe.exists() and measured_bundle is not None:
        print(f"Verifying with real C++ engine: {sim_exe}")
        before_sim = _run_cpp_replicator(sim_exe, bundle.quad_path, trace, out_dir / "sim_before.csv")
        after_sim = _run_cpp_replicator(sim_exe, measured_bundle.quad_path, trace, out_dir / "sim_after.csv")
        verifier = "cpp:simitl-replicator"
    else:
        print("C++ simitl-replicator not found; verifying with Python digital twin")
        r_b, t_b, _, ip_b = simulate_motor_trace(trace.time_s, trace.throttle, trace.vbat_v, init_p)
        r_a, t_a, _, ip_a = simulate_motor_trace(trace.time_s, trace.throttle, trace.vbat_v, fitted_p)
        before_sim = {"RPM": r_b, "Thrust": t_b, "Current": ip_b}
        after_sim = {"RPM": r_a, "Thrust": t_a, "Current": ip_a}
        verifier = "python:sim_model"

    active_mask = (trace.time_s >= seg.active_start_s) & (trace.time_s <= seg.phase3_window[1])
    rpm_rmse_b, rpm_r2_b = _metrics(trace.rpm, before_sim["RPM"], active_mask)
    rpm_rmse_a, rpm_r2_a = _metrics(trace.rpm, after_sim["RPM"], active_mask)
    t_rmse_b, t_r2_b = _metrics(trace.thrust_n, before_sim["Thrust"], active_mask)
    t_rmse_a, t_r2_a = _metrics(trace.thrust_n, after_sim["Thrust"], active_mask)
    i_rmse_b, i_r2_b = _metrics(trace.ibat_a, np.abs(before_sim["Current"]) * trace.throttle, active_mask)
    i_rmse_a, i_r2_a = _metrics(trace.ibat_a, np.abs(after_sim["Current"]) * trace.throttle, active_mask)

    t90_real, t10_real = _measure_step_times(trace.time_s, trace.rpm, seg)
    t90_before, t10_before = _measure_step_times(trace.time_s, before_sim["RPM"], seg)
    t90_after, t10_after = _measure_step_times(trace.time_s, after_sim["RPM"], seg)

    _plot_report(out_dir / "fit_report.png", trace, seg, before_sim, after_sim)

    summary = {
        "verifier": verifier,
        "bbl": str(Path(args.bbl).resolve()),
        "base_quad": str(bundle.quad_path),
        "measured_quad": str(measured_bundle.quad_path) if measured_bundle else None,
        "diagnostics": {
            "motor_poles": pole_diag,
            "kv_estimation": kv_diag,
            "current_scaling": curr_diag,
        },
        "parameters": {
            "motorKV": {"before": init_p.motor_kv, "after": motor_updates["motorKV"]},
            "motorR": {"before": init_p.motor_r, "after": motor_updates["motorR"]},
            "motorI0": {"before": init_p.motor_i0, "after": motor_updates["motorI0"]},
            "propDiameter": {"before": bundle.prop.get("propDiameter"), "after": prop_updates.get("propDiameter")},
            "propPitch": {"before": bundle.prop.get("propPitch"), "after": prop_updates.get("propPitch")},
            "propMaxRpm": {"before": init_p.prop_max_rpm, "after": prop_updates["propMaxRpm"]},
            "propAFactor": {"before": init_p.prop_a_factor, "after": prop_updates["propAFactor"]},
            "propThrustFactor_x": {"before": bundle.prop["propThrustFactor"]["x"], "after": prop_thrust_vec["x"]},
            "propThrustFactor_y": {"before": bundle.prop["propThrustFactor"]["y"], "after": prop_thrust_vec["y"]},
            "propThrustFactor_z": {"before": init_p.prop_thrust_z, "after": prop_thrust_vec["z"]},
            "propTorqueFactor": {"before": init_p.prop_torque_factor, "after": prop_updates["propTorqueFactor"]},
            "propInertia": {"before": init_p.prop_inertia, "after": prop_updates["propInertia"]},
            "propHarmonic1Amp": {"before": bundle.prop["propHarmonic1Amp"], "after": prop_updates.get("propHarmonic1Amp")},
            "propHarmonic2Amp": {"before": bundle.prop["propHarmonic2Amp"], "after": prop_updates.get("propHarmonic2Amp")},
            "batInternalR": {"before": bundle.battery.get("batInternalR", 0.020), "after": battery_updates["batInternalR"]},
            "estimated_4m_full_sag_V": round(max_sag, 3),
        },
        "metrics": {
            "rpm_rmse": {"before": round(rpm_rmse_b, 1), "after": round(rpm_rmse_a, 1)},
            "rpm_r2": {"before": round(rpm_r2_b, 4), "after": round(rpm_r2_a, 4)},
            "thrust_rmse_N": {"before": round(t_rmse_b, 4), "after": round(t_rmse_a, 4)},
            "thrust_r2": {"before": round(t_r2_b, 4), "after": round(t_r2_a, 4)},
            "ibat_rmse_A": {"before": round(i_rmse_b, 3), "after": round(i_rmse_a, 3)},
            "ibat_r2": {"before": round(i_r2_b, 4), "after": round(i_r2_a, 4)},
            "step_T90_ms": {"real": round(t90_real, 1), "before": round(t90_before, 1), "after": round(t90_after, 1)},
            "step_T10_ms": {"real": round(t10_real, 1), "before": round(t10_before, 1), "after": round(t10_after, 1)},
        },
    }
    (out_dir / "fit_summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")

    print("\n=== DIAGNOSTICS ===")
    print(json.dumps(summary["diagnostics"], indent=2))
    print("\n=== FIT SUMMARY ===")
    print(json.dumps(summary["parameters"], indent=2))
    print("\n=== VERIFICATION METRICS ===")
    print(json.dumps(summary["metrics"], indent=2))
    print(f"\nReport saved to: {out_dir / 'fit_report.png'}")


if __name__ == "__main__":
    main()
