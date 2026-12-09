#!/usr/bin/env python3
"""Generate a standalone interactive HTML Quadcopter Diagnostics Dashboard.

Single source of truth: every physics metric, throttle curve, hover point,
spool-up/spool-down transient, voltage sag, top forward speed, cornering
H-force, windmill-brake drop drag, wake obscuration split, and optional
.bbl SYS_ID replay is computed exclusively by the compiled C++ SimITL engine
(`libSimITL` + `simitl-replicator`). No Python physics fallback is used.

Usage:
  python tools/replicator/quad_dashboard.py
  python tools/replicator/quad_dashboard.py --config-dir /path/to/pr0drone/config --out output/quad_dashboard.html
  python tools/replicator/quad_dashboard.py --config-dir /path/to/pr0drone/config --bbl path/to/sys_id.bbl
"""

from __future__ import annotations

import argparse
import ctypes
import json
import math
import os
import pathlib
import platform
import re
import shutil
import subprocess
import sys
import tempfile
import time
from datetime import datetime, timezone
from typing import Any, Dict, List, Optional, Tuple

from config_io import QuadConfigBundle, load_quad_bundle
from test_rotor_aero import (
    StateInit,
    StateInput,
    StateOutput,
    Vec3F,
    default_repo_root,
    load_simitl,
    make_input,
    quat_to_mat3,
    step_free,
)


DEFAULT_CONFIG_DIR = pathlib.Path("/home/aj/.config/unity3d/sigsegowl/pr0p/config")


# ---------------------------------------------------------------------------
# Binary & Config Discovery
# ---------------------------------------------------------------------------


def find_simitl_lib(repo: pathlib.Path, override: Optional[pathlib.Path]) -> pathlib.Path:
    if override is not None:
        if not override.exists():
            raise FileNotFoundError(f"libSimITL not found at {override}")
        return override
    is_win = platform.system() == "Windows"
    candidates = (
        [
            repo / "build" / "win" / "install" / "bin" / "libSimITL.dll",
            repo / "build" / "win" / "install" / "lib" / "simitl" / "libSimITL.dll",
        ]
        if is_win
        else [
            repo / "build" / "linux" / "install" / "bin" / "libSimITL.so",
            repo / "build" / "linux" / "install" / "lib" / "simitl" / "libSimITL.so",
        ]
    )
    for c in candidates:
        if c.exists():
            return c
    raise FileNotFoundError(
        "Compiled C++ libSimITL shared library not found. "
        "Build it first from the repo root with `./setup.sh && ./build.sh` "
        "or pass `--lib <path>`."
    )


def find_replicator_exe(repo: pathlib.Path, override: Optional[pathlib.Path]) -> Optional[pathlib.Path]:
    if override is not None:
        if not override.exists():
            raise FileNotFoundError(f"simitl-replicator binary not found at {override}")
        return override
    is_win = platform.system() == "Windows"
    candidates = (
        [repo / "build" / "win" / "install" / "bin" / "simitl-replicator.exe"]
        if is_win
        else [repo / "build" / "linux" / "install" / "bin" / "simitl-replicator"]
    )
    for c in candidates:
        if c.exists():
            return c
    return None


def find_seed_eeprom(repo: pathlib.Path, config_dir: pathlib.Path, override: Optional[pathlib.Path]) -> pathlib.Path:
    if override is not None:
        if not override.exists():
            raise FileNotFoundError(f"Seed EEPROM not found at {override}")
        return override
    # Prefer any .bin in config_dir/quad, then repo's tools/simitl-playback/config/quad
    for search_dir in (config_dir / "quad", repo / "tools" / "simitl-playback" / "config" / "quad"):
        if search_dir.is_dir():
            bins = sorted(search_dir.glob("*.bin"))
            if bins:
                return bins[0]
    raise FileNotFoundError(
        "No Betaflight seed EEPROM (.bin) found in config directory or tools/simitl-playback/config/quad. "
        "Pass `--eeprom <path>`."
    )


def _vec3(d: Dict[str, Any], key: str, default: Tuple[float, float, float]) -> Vec3F:
    v = d.get(key)
    if isinstance(v, dict):
        return Vec3F(
            float(v.get("x", default[0])),
            float(v.get("y", default[1])),
            float(v.get("z", default[2])),
        )
    return Vec3F(*default)


def bundle_to_state_init(
    bundle: QuadConfigBundle,
    eeprom_path: bytes,
    apply_variance: bool = False,
) -> StateInit:
    """Exact mirror of tools/replicator/config.h QuadConfig::applyTo()."""
    q, m, p, b = bundle.quad, bundle.motor, bundle.prop, bundle.battery

    s = StateInit()
    s.frameDragArea = _vec3(q, "frameDragArea", (0.008, 0.0077, 0.008))
    s.frameDragConstant = float(q.get("frameDragConstant", 1.2))

    frame_mass = float(q.get("mass", 0.10))
    motor_mass = float(m.get("mass", 0.019))
    prop_mass = float(p.get("mass", 0.0028))
    bat_mass = float(b.get("mass", 0.11))
    s.quadMass = frame_mass + 4.0 * motor_mass + 4.0 * prop_mass + bat_mass

    inv_i = _vec3(q, "invInertia", (900.0, 480.0, 900.0))
    # Exact mirror of config.h: SimITL uses left-handed yaw inertia sign (-y)
    s.quadInvInertia = Vec3F(abs(inv_i.x), -abs(inv_i.y), abs(inv_i.z))

    s.minPropWashSpeed = float(q.get("minPropWashSpeed", 1.0))
    s.maxPropWashSpeed = float(q.get("maxPropWashSpeed", 18.0))
    s.propWashAngleOfAttack = float(q.get("propWashAngleOfAttack", 0.5))
    s.propWashFactor = float(q.get("propWashFactor", 1.0))

    default_pos = [
        (0.067, 0.005, -0.0555),
        (0.067, 0.005, 0.0555),
        (-0.067, 0.005, -0.0555),
        (-0.067, 0.005, 0.0555),
    ]
    default_dir = [-1.0, 1.0, 1.0, -1.0]
    for i in range(4):
        s.quadMotorPos[i] = _vec3(q, f"motor{i + 1}Pos", default_pos[i])
        s.quadMotorDir[i] = float(q.get(f"motor{i + 1}Dir", default_dir[i]))

    s.ambientTemp = float(q.get("ambientTemp", 25.0))

    mv = q.get("motorVariance", {"x": 1.0, "y": 1.0, "z": 1.0, "w": 1.0})
    var_vals = [
        float(mv.get("x", 1.0)),
        float(mv.get("y", 1.0)),
        float(mv.get("z", 1.0)),
        float(mv.get("w", 1.0)),
    ]
    kv = float(m.get("motorKV", 3300.0))
    r = float(m.get("motorR", 0.135))
    i0 = float(m.get("motorI0", 0.8))
    for i in range(4):
        s.motorKV[i] = kv * var_vals[i] if apply_variance else kv
        s.motorR[i] = r
        s.motorI0[i] = i0

    s.motorRth = float(m.get("motorRth", 12.0))
    s.motorCth = float(m.get("motorCth", 9.5))
    s.motorMaxT = float(m.get("motorMaxT", 128.0))

    s.propBladeCount = int(p.get("bladeCount", 3))
    s.propDiameter = float(p.get("propDiameter", 5.0))
    s.propMaxRpm = float(p.get("propMaxRpm", 36000.0))
    s.propAFactor = float(p.get("propAFactor", 6.25e-9))
    s.propTorqueFactor = float(p.get("propTorqueFactor", 0.009))
    s.propInertia = float(p.get("propInertia", 2.45e-6))
    s.propThrustFactor = _vec3(p, "propThrustFactor", (-1.11e-5, -0.14, 9.55))
    s.propHarmonic1Amp = float(p.get("propHarmonic1Amp", 0.1))
    s.propHarmonic2Amp = float(p.get("propHarmonic2Amp", 0.3))

    s.batInternalR = float(b.get("batInternalR", 0.020))
    s.quadBatCellCount = int(b.get("batCellCount", 4))
    s.quadBatCapacityCharged = float(b.get("batCapacityCharged", b.get("batCapacity", 850.0)))
    s.quadBatCapacity = float(b.get("batCapacity", 850.0))

    for idx, ch in enumerate(eeprom_path[:511]):
        s.eepromName[idx] = ch
    return s


def make_quad_input(bundle: QuadConfigBundle, dt: float = 0.001) -> StateInput:
    inp = make_input(dt=dt)
    q, m, b = bundle.quad, bundle.motor, bundle.battery
    inp.gyroBaseNoiseAmp = float(q.get("gyroBaseNoiseAmp", 0.015))
    inp.gyrobaseNoiseFreq = float(q.get("gyrobaseNoiseFreq", 333.0))
    inp.frameHarmonic1Amp = float(q.get("frameHarmonic1Amp", 0.0))
    inp.frameHarmonic1Freq = float(q.get("frameHarmonic1Freq", 0.0))
    inp.frameHarmonic2Amp = float(q.get("frameHarmonic2Amp", 0.0))
    inp.frameHarmonic2Freq = float(q.get("frameHarmonic2Freq", 0.0))
    imb = _vec3(m, "motorImbalance", (13.0, 7.0, 5.0))
    for i in range(4):
        inp.motorImbalance[i] = imb
    inp.vbat = float(int(b.get("batCellCount", 4))) * 4.2
    return inp


def pitch_matrix_rad(theta_rad: float) -> Tuple[Vec3F, Vec3F, Vec3F]:
    """Rotation matrix tilting upAxis=(0,1,0) forward (+Z) by theta_rad: upAxis=(0, cos, sin)."""
    c = math.cos(theta_rad)
    s = math.sin(theta_rad)
    return (
        Vec3F(1.0, 0.0, 0.0),
        Vec3F(0.0, c, -s),
        Vec3F(0.0, s, c),
    )


def hold_state_pitched(
    lib: ctypes.CDLL,
    inp: StateInput,
    vx: float,
    vy: float,
    vz: float,
    pitch_deg: float,
    n_steps: int,
) -> StateOutput:
    inp.contact = 1
    inp.linearVelocity = Vec3F(vx, vy, vz)
    inp.angularVelocity = Vec3F(0.0, 0.0, 0.0)
    r0, r1, r2 = pitch_matrix_rad(math.radians(pitch_deg))
    inp.rotation[0], inp.rotation[1], inp.rotation[2] = r0, r1, r2
    for _ in range(n_steps):
        lib.simitl_update(ctypes.byref(inp))
    return lib.simitl_get_state()


# ---------------------------------------------------------------------------
# C++ Simulation Evaluation Suite (Single Source of Truth)
# ---------------------------------------------------------------------------


def _open_loop_steady(
    lib: ctypes.CDLL,
    init: StateInit,
    inp: StateInput,
    throttle: float,
    settle_ms: int = 320,
    reset_physics: bool = True,
) -> StateOutput:
    if reset_physics:
        lib.simitl_reinit_physics(ctypes.byref(init))
    inp.openLoop = 1
    inp.contact = 0
    inp.delta = 0.001
    for i in range(4):
        inp.motorPwm[i] = throttle
    # Prime battery voltage
    lib.simitl_update(ctypes.byref(inp))
    for _ in range(settle_ms):
        lib.simitl_update(ctypes.byref(inp))
    return lib.simitl_get_state()


def _dc_battery_current(out: StateOutput, throttle: float) -> float:
    duty = max(0.0, min(1.0, throttle))
    return sum(abs(out.motorCurrent[i]) * duty for i in range(4))


def _measure_step_time_ms(t_ms: List[float], y: List[float], start_idx: int, end_idx: int, rising: bool) -> float:
    y0 = y[start_idx]
    y1 = y[end_idx]
    span = y1 - y0
    if abs(span) < 1e-6:
        return 0.0
    if rising:
        lo_v = y0 + 0.10 * span
        hi_v = y0 + 0.90 * span
        t_lo = next((t_ms[i] for i in range(start_idx, end_idx + 1) if y[i] >= lo_v), t_ms[start_idx])
        t_hi = next((t_ms[i] for i in range(start_idx, end_idx + 1) if y[i] >= hi_v), t_ms[end_idx])
    else:
        hi_v = y0 + 0.10 * span  # 90% of initial above final
        lo_v = y0 + 0.90 * span  # 10% of initial above final
        t_lo = next((t_ms[i] for i in range(start_idx, end_idx + 1) if y[i] <= hi_v), t_ms[start_idx])
        t_hi = next((t_ms[i] for i in range(start_idx, end_idx + 1) if y[i] <= lo_v), t_ms[end_idx])
    return max(0.0, t_hi - t_lo)


def _run_replicator_trace(
    replicator_exe: pathlib.Path,
    quad_path: pathlib.Path,
    trace_rows: List[Tuple[float, float]],
    single_motor: bool = False,
) -> List[Tuple[float, ...]]:
    """Run a (time_s, throttle) trace through the compiled C++ simitl-replicator binary.

    Returns parsed CSV rows: (Time, Throttle, RPM, MotorTorque, PropTorque,
    NetTorque, Thrust, Current, Temp, BatteryV) where BatteryV is the exact C++
    batVoltageSag (ohmic + 1-RC polarization sag).
    """
    with tempfile.TemporaryDirectory(prefix="simitl_rep_") as tmp:
        trace_csv = pathlib.Path(tmp) / "trace.csv"
        out_csv = pathlib.Path(tmp) / "out.csv"
        lines = ["time_s,throttle"] + [f"{t:.6f},{u:.6f}" for t, u in trace_rows]
        trace_csv.write_text("\n".join(lines) + "\n", encoding="utf-8")

        cmd = [
            str(replicator_exe),
            "--config", str(quad_path),
            "--trace", str(trace_csv),
            "--no-variance",
            "--out", str(out_csv),
        ]
        if single_motor:
            cmd.append("--single-motor")
        res = subprocess.run(cmd, capture_output=True, text=True)
        if res.returncode != 0:
            raise RuntimeError(f"simitl-replicator failed for {quad_path.name}: {res.stderr or res.stdout}")

        rows: List[Tuple[float, ...]] = []
        with out_csv.open("r", encoding="utf-8") as f:
            next(f)  # header
            for line in f:
                parts = line.strip().split(",")
                if len(parts) >= 10:
                    rows.append(tuple(float(x) for x in parts[:10]))
        return rows


def evaluate_quad_cpp(
    lib: ctypes.CDLL,
    replicator_exe: pathlib.Path,
    bundle: QuadConfigBundle,
    eeprom_bytes: bytes,
) -> Dict[str, Any]:
    """Run all static, dynamic, thermal, top-speed, and cornering aero tests in C++ SimITL."""
    init = bundle_to_state_init(bundle, eeprom_bytes, apply_variance=False)
    inp = make_quad_input(bundle, dt=0.001)

    mass_kg = float(init.quadMass)
    weight_n = mass_kg * 9.81
    cells = int(init.quadBatCellCount)
    cap_mah = float(init.quadBatCapacity)
    prop_diam_in = float(init.propDiameter)
    prop_diam_m = prop_diam_in * 0.0254
    disk_area = math.pi * (prop_diam_m * 0.5) ** 2

    # ------------------------------------------------------------------
    # 1. Open-Loop Throttle Sweep (0..100% in 21 steps) via C++ simitl-replicator
    #    (gives exact C++ batVoltageSag with ohmic + 1-RC polarization)
    # ------------------------------------------------------------------
    sweep_trace: List[Tuple[float, float]] = []
    dwell_ms = 220
    t_idx = 0
    for k in range(21):
        u = k * 0.05
        for _ in range(dwell_ms):
            sweep_trace.append((t_idx * 0.001, u))
            t_idx += 1
    sweep_rows = _run_replicator_trace(replicator_exe, bundle.quad_path, sweep_trace, single_motor=False)

    sweep_thr: List[float] = []
    sweep_rpm: List[float] = []
    sweep_thrust_n: List[float] = []
    sweep_ibat_a: List[float] = []
    sweep_vbat_v: List[float] = []
    sweep_power_w: List[float] = []

    for k in range(21):
        u = k * 0.05
        row = sweep_rows[(k + 1) * dwell_ms - 1]
        rpm = row[2]
        thrust_total = row[6] * 4.0  # all 4 motors driven identically (--no-variance)
        ibat_total = abs(row[7]) * u * 4.0
        vbat = row[9]  # exact C++ batVoltageSag
        sweep_thr.append(round(u * 100.0, 1))
        sweep_rpm.append(round(rpm, 1))
        sweep_thrust_n.append(round(thrust_total, 3))
        sweep_ibat_a.append(round(ibat_total, 2))
        sweep_vbat_v.append(round(vbat, 3))
        sweep_power_w.append(round(vbat * ibat_total, 1))

    v_rest = sweep_vbat_v[0]
    v_full = sweep_vbat_v[-1]
    v_sag_total = max(0.0, v_rest - v_full)
    v_sag_per_cell = v_sag_total / max(cells, 1)
    v_cell_min = v_full / max(cells, 1)

    max_thrust_total_n = sweep_thrust_n[-1]
    max_thrust_1m_n = max_thrust_total_n / 4.0
    twr = max_thrust_total_n / max(weight_n, 1e-3)
    peak_rpm = sweep_rpm[-1]
    peak_ibat_a = sweep_ibat_a[-1]
    peak_power_w = sweep_power_w[-1]

    # Electrical Figure of Merit at full throttle (single motor ideal momentum power / electrical power)
    p_ideal_1m = (max_thrust_1m_n ** 1.5) / math.sqrt(2.0 * 1.225 * max(disk_area, 1e-6))
    p_elec_1m = max(peak_power_w / 4.0, 1e-3)
    figure_of_merit = p_ideal_1m / p_elec_1m

    # ------------------------------------------------------------------
    # 2. Exact Hover Point via C++ Bisection (sum(thrust) == weight_n)
    # ------------------------------------------------------------------
    can_hover = max_thrust_total_n >= weight_n
    if can_hover:
        lo, hi = 0.02, 1.0
        hover_out = None
        for _ in range(14):
            mid = 0.5 * (lo + hi)
            out_m = _open_loop_steady(lib, init, inp, mid, settle_ms=260, reset_physics=True)
            t_m = sum(out_m.thrust[i] for i in range(4))
            hover_out = out_m
            if t_m < weight_n:
                lo = mid
            else:
                hi = mid
        hover_thr = 0.5 * (lo + hi)
        assert hover_out is not None
        hover_rpm = sum(hover_out.motorRpm[i] for i in range(4)) / 4.0
        hover_ibat_a = _dc_battery_current(hover_out, hover_thr)
        hover_vbat_v = float(hover_out.batteryVoltage)
        hover_power_w = hover_vbat_v * hover_ibat_a
        hover_g_per_w = (mass_kg * 1000.0) / max(hover_power_w, 1e-3)
        # Usable 80% of pack capacity + ~12W avionics baseline
        hover_total_a = hover_ibat_a + (12.0 / max(hover_vbat_v, 1.0))
        hover_time_min = (cap_mah * 0.80 / 1000.0) / max(hover_total_a, 0.1) * 60.0
    else:
        hover_thr = 1.0
        hover_rpm = peak_rpm
        hover_ibat_a = peak_ibat_a
        hover_vbat_v = v_full
        hover_power_w = peak_power_w
        hover_g_per_w = 0.0
        hover_time_min = 0.0

    # ------------------------------------------------------------------
    # 3. Spool-Up / Spool-Down Step Test (15% -> 100% -> 15%) via C++ simitl-replicator
    # ------------------------------------------------------------------
    spool_in = [(ms * 0.001, 0.15 if ms < 200 else (1.00 if ms < 550 else 0.15)) for ms in range(1000)]
    spool_rows = _run_replicator_trace(replicator_exe, bundle.quad_path, spool_in, single_motor=False)

    spool_t_ms: List[float] = []
    spool_u: List[float] = []
    spool_rpm: List[float] = []
    spool_thrust: List[float] = []
    spool_ibat: List[float] = []
    spool_vbat: List[float] = []

    for ms in range(150, len(spool_rows)):
        row = spool_rows[ms]
        u = row[1]
        spool_t_ms.append(float(ms - 150))
        spool_u.append(round(u * 100.0, 1))
        spool_rpm.append(round(row[2], 1))
        spool_thrust.append(round(row[6] * 4.0, 3))
        spool_ibat.append(round(abs(row[7]) * u * 4.0, 2))
        spool_vbat.append(round(row[9], 3))

    # Indices relative to recorded slice (step up at idx 50, step down at idx 400)
    idx_up_start = 50
    idx_up_end = 399
    idx_dn_start = 400
    idx_dn_end = len(spool_t_ms) - 1

    spool_up_rpm_ms = _measure_step_time_ms(spool_t_ms, spool_rpm, idx_up_start, idx_up_end, rising=True)
    spool_dn_rpm_ms = _measure_step_time_ms(spool_t_ms, spool_rpm, idx_dn_start, idx_dn_end, rising=False)
    spool_up_thrust_ms = _measure_step_time_ms(spool_t_ms, spool_thrust, idx_up_start, idx_up_end, rising=True)
    spool_dn_thrust_ms = _measure_step_time_ms(spool_t_ms, spool_thrust, idx_dn_start, idx_dn_end, rising=False)
    peak_inrush_a = max(spool_ibat[idx_up_start : idx_up_start + 80])

    # Downsample spool waveform (every 4 ms -> ~213 pts) for lightweight HTML
    step_ds = 4
    spool_trace = {
        "t_ms": spool_t_ms[::step_ds],
        "throttle": spool_u[::step_ds],
        "rpm": spool_rpm[::step_ds],
        "thrust_n": spool_thrust[::step_ds],
        "ibat_a": spool_ibat[::step_ds],
        "vbat_v": spool_vbat[::step_ds],
    }

    # ------------------------------------------------------------------
    # 4. Thermal Stress Test (5 s sustained 100% throttle, open-loop)
    # ------------------------------------------------------------------
    lib.simitl_reinit_physics(ctypes.byref(init))
    inp.openLoop = 1
    inp.contact = 0
    inp.delta = 0.010  # 10 ms per call -> 500 calls = 5.0 s
    for i in range(4):
        inp.motorPwm[i] = 1.0
    for _ in range(500):
        lib.simitl_update(ctypes.byref(inp))
    out_th = lib.simitl_get_state()
    temp_5s_c = sum(out_th.motorT[i] for i in range(4)) / 4.0
    temp_rise_5s_c = temp_5s_c - float(init.ambientTemp)
    temp_margin_c = float(init.motorMaxT) - temp_5s_c

    # ------------------------------------------------------------------
    # 5. Closed-Loop 6-DOF Flight Aero Tests (libSimITL + Betaflight PID)
    # ------------------------------------------------------------------
    lib.simitl_reinit_physics(ctypes.byref(init))
    inp = make_quad_input(bundle, dt=0.001)
    inp.openLoop = 0
    inp.rcData[4] = 1.0  # armed
    inp.rcData[2] = -1.0
    hold_state_pitched(lib, inp, 0.0, 0.0, 0.0, 0.0, 150)

    # 5a. Horizontal Prop Drag (Rotor H-Force) in 20 m/s Lateral Slide (+X)
    f_lat: Dict[str, float] = {}
    lat_rpm: Dict[str, float] = {}
    for label, thr_rc in (("idle", -1.0), ("mid", 0.0), ("high", 0.5)):
        inp.rcData[4] = 1.0
        inp.rcData[2] = thr_rc
        out0 = hold_state_pitched(lib, inp, 20.0, 0.0, 0.0, 0.0, 180)
        vx0 = out0.linearVelocity.x
        lat_rpm[label] = sum(out0.motorRpm[i] for i in range(4)) / 4.0
        out1 = step_free(lib, inp, 50)
        ax = (vx0 - out1.linearVelocity.x) / 0.050
        f_lat[label] = max(0.0, mass_kg * ax)

    cornering_bite_ratio = f_lat["high"] / max(f_lat["idle"], 0.05)
    cornering_grip_g = f_lat["high"] / max(weight_n, 0.05)
    idle_float_g = f_lat["idle"] / max(weight_n, 0.05)

    # 5b. Negative-Inflow Windmill Brake Drag in -15 m/s Vertical Drop
    f_wm: Dict[str, float] = {}
    for label, arm_rc, thr_rc in (("disarmed", -1.0, -1.0), ("idle", 1.0, -1.0), ("low", 1.0, -0.5)):
        inp.rcData[4] = arm_rc
        inp.rcData[2] = thr_rc
        out0 = hold_state_pitched(lib, inp, 0.0, -15.0, 0.0, 0.0, 200)
        vy0 = out0.linearVelocity.y
        sum_t = sum(out0.thrust[i] for i in range(4))
        out1 = step_free(lib, inp, 50)
        ay = (out1.linearVelocity.y - vy0) / 0.050
        f_up = mass_kg * (ay + 9.81)
        f_wm[label] = max(0.0, f_up - sum_t)
    windmill_gain_n = f_wm["idle"] - f_wm["disarmed"]

    # 5c. Trailing-Motor Wake Obscuration (20 m/s forward slide +Z, closed-loop PID)
    inp.rcData[4] = 1.0
    inp.rcData[2] = 0.0
    hold_state_pitched(lib, inp, 0.0, 0.0, 20.0, 0.0, 200)
    out_wake = step_free(lib, inp, 120)
    front_rpm = 0.5 * (out_wake.motorRpm[1] + out_wake.motorRpm[3])
    rear_rpm = 0.5 * (out_wake.motorRpm[0] + out_wake.motorRpm[2])
    wake_split_rpm = rear_rpm - front_rpm
    wake_split_pct = (rear_rpm / max(front_rpm, 1.0) - 1.0) * 100.0

    # 5d. Top Level-Flight Forward Speed (C++ 6-DOF equilibrium at full throttle)
    # For a given forward speed v (m/s), find pitch angle theta where vertical accel ay == 0,
    # then inspect forward accel az. Top speed is the max v where az >= 0 while holding ay >= 0.
    def eval_level_forward(speed_ms: float) -> Tuple[float, float, float, float]:
        """Return (az_at_level, level_pitch_deg, avg_rpm, ibat_a) at full throttle."""
        # Refresh battery so top speed is measured on a fresh pack
        lib.simitl_reinit_physics(ctypes.byref(init))
        inp.openLoop = 0
        inp.rcData[4] = 1.0
        inp.rcData[2] = 1.0  # full throttle

        # Bisect pitch angle in [5.0, 89.5] deg so vertical accel ay == 0 (strictly horizontal flight)
        # Higher pitch -> less vertical thrust -> lower ay. High-TWR racers need 84-88 deg to stay level.
        p_lo, p_hi = 5.0, 89.5
        best_az = -999.0
        best_ay = 0.0
        best_pitch = 45.0
        best_rpm = 0.0
        best_ibat = 0.0
        for _ in range(8):
            p_mid = 0.5 * (p_lo + p_hi)
            out0 = hold_state_pitched(lib, inp, 0.0, 0.0, speed_ms, p_mid, 220)
            vy0, vz0 = out0.linearVelocity.y, out0.linearVelocity.z
            out1 = step_free(lib, inp, 40)
            ay = (out1.linearVelocity.y - vy0) / 0.040
            az = (out1.linearVelocity.z - vz0) / 0.040
            best_az = az
            best_ay = ay
            best_pitch = p_mid
            best_rpm = sum(out1.motorRpm[i] for i in range(4)) / 4.0
            best_ibat = sum(abs(out1.motorCurrent[i]) * max(0.0, out1.motorOutput[i]) for i in range(4))
            if ay > 0.0:
                p_lo = p_mid
            else:
                p_hi = p_mid
        return best_az, best_pitch, best_rpm, best_ibat

    # Sample speed curve & bracket top speed (up to 130 m/s = 468 km/h)
    speed_curve_kmh: List[float] = []
    speed_curve_az: List[float] = []
    speed_curve_pitch: List[float] = []
    v_lo, v_hi = 5.0, 130.0
    found_hi = False
    for v_test in (15.0, 30.0, 45.0, 60.0, 75.0, 90.0):
        az_t, pitch_t, _, _ = eval_level_forward(v_test)
        speed_curve_kmh.append(round(v_test * 3.6, 1))
        speed_curve_az.append(round(az_t, 2))
        speed_curve_pitch.append(round(pitch_t, 1))
        if az_t >= 0.0:
            v_lo = v_test
        elif not found_hi:
            v_hi = v_test
            found_hi = True

    # Refine top speed via 7-step bisection in C++ (~0.15 m/s = ~0.5 km/h precision)
    top_pitch_deg = 55.0
    top_rpm = peak_rpm
    top_ibat_a = peak_ibat_a
    if not found_hi:
        v_lo = 90.0
        v_hi = 135.0
    for _ in range(7):
        v_mid = 0.5 * (v_lo + v_hi)
        az_m, p_m, rpm_m, ib_m = eval_level_forward(v_mid)
        top_pitch_deg = p_m
        top_rpm = rpm_m
        top_ibat_a = ib_m
        if az_m >= 0.0:
            v_lo = v_mid
        else:
            v_hi = v_mid
    top_speed_ms = 0.5 * (v_lo + v_hi)
    top_speed_kmh = top_speed_ms * 3.6

    # ------------------------------------------------------------------
    # 6. Angular Authority (from C++ motor positions, invInertia & max thrust)
    # ------------------------------------------------------------------
    arm_x = sum(abs(init.quadMotorPos[i].x) for i in range(4)) / 4.0
    arm_z = sum(abs(init.quadMotorPos[i].z) for i in range(4)) / 4.0
    # Max differential roll/pitch torque (2 motors full vs 2 motors idle)
    max_roll_torque = 2.0 * max_thrust_1m_n * arm_x
    max_pitch_torque = 2.0 * max_thrust_1m_n * arm_z
    max_roll_accel_deg_s2 = math.degrees(max_roll_torque * float(init.quadInvInertia.z))
    max_pitch_accel_deg_s2 = math.degrees(max_pitch_torque * float(init.quadInvInertia.x))

    metrics = {
        "mass_g": round(mass_kg * 1000.0, 1),
        "prop_diameter_in": round(prop_diam_in, 2),
        "cell_count": cells,
        "capacity_mah": round(cap_mah, 0),
        "can_hover": can_hover,
        "hover_throttle_pct": round(hover_thr * 100.0, 2),
        "hover_rpm": round(hover_rpm, 0),
        "hover_current_a": round(hover_ibat_a, 2),
        "hover_power_w": round(hover_power_w, 1),
        "hover_vbat_v": round(hover_vbat_v, 2),
        "hover_g_per_w": round(hover_g_per_w, 2),
        "hover_time_min": round(hover_time_min, 1),
        "max_thrust_total_n": round(max_thrust_total_n, 2),
        "max_thrust_total_kgf": round(max_thrust_total_n / 9.80665, 2),
        "max_thrust_1m_n": round(max_thrust_1m_n, 2),
        "twr": round(twr, 2),
        "peak_rpm": round(peak_rpm, 0),
        "peak_current_a": round(peak_ibat_a, 1),
        "peak_power_w": round(peak_power_w, 0),
        "figure_of_merit": round(figure_of_merit, 3),
        "v_rest_v": round(v_rest, 2),
        "v_full_v": round(v_full, 2),
        "v_sag_total_v": round(v_sag_total, 2),
        "v_sag_per_cell_v": round(v_sag_per_cell, 3),
        "v_cell_min_v": round(v_cell_min, 2),
        "spool_up_rpm_ms": round(spool_up_rpm_ms, 1),
        "spool_dn_rpm_ms": round(spool_dn_rpm_ms, 1),
        "spool_up_thrust_ms": round(spool_up_thrust_ms, 1),
        "spool_dn_thrust_ms": round(spool_dn_thrust_ms, 1),
        "peak_inrush_a": round(peak_inrush_a, 1),
        "temp_5s_c": round(temp_5s_c, 1),
        "temp_rise_5s_c": round(temp_rise_5s_c, 1),
        "temp_margin_c": round(temp_margin_c, 1),
        "top_speed_kmh": round(top_speed_kmh, 1),
        "top_speed_ms": round(top_speed_ms, 1),
        "top_speed_pitch_deg": round(top_pitch_deg, 1),
        "top_speed_rpm": round(top_rpm, 0),
        "top_speed_current_a": round(top_ibat_a, 1),
        "hforce_idle_n": round(f_lat["idle"], 2),
        "hforce_mid_n": round(f_lat["mid"], 2),
        "hforce_high_n": round(f_lat["high"], 2),
        "hforce_rpm_idle": round(lat_rpm["idle"], 0),
        "hforce_rpm_mid": round(lat_rpm["mid"], 0),
        "hforce_rpm_high": round(lat_rpm["high"], 0),
        "cornering_bite_ratio": round(cornering_bite_ratio, 2),
        "cornering_grip_g": round(cornering_grip_g, 2),
        "idle_float_g": round(idle_float_g, 2),
        "windmill_disarmed_n": round(f_wm["disarmed"], 2),
        "windmill_idle_n": round(f_wm["idle"], 2),
        "windmill_low_n": round(f_wm["low"], 2),
        "windmill_gain_n": round(windmill_gain_n, 2),
        "wake_front_rpm": round(front_rpm, 0),
        "wake_rear_rpm": round(rear_rpm, 0),
        "wake_split_rpm": round(wake_split_rpm, 0),
        "wake_split_pct": round(wake_split_pct, 2),
        "max_roll_accel_deg_s2": round(max_roll_accel_deg_s2, 0),
        "max_pitch_accel_deg_s2": round(max_pitch_accel_deg_s2, 0),
    }

    curves = {
        "throttle_sweep": {
            "throttle": sweep_thr,
            "rpm": sweep_rpm,
            "thrust_n": sweep_thrust_n,
            "ibat_a": sweep_ibat_a,
            "vbat_v": sweep_vbat_v,
            "power_w": sweep_power_w,
        },
        "spool_step": spool_trace,
        "speed_envelope": {
            "speed_kmh": speed_curve_kmh,
            "accel_z": speed_curve_az,
            "pitch_deg": speed_curve_pitch,
        },
    }

    params = {
        "quad": {
            "name": bundle.quad.get("name", bundle.quad_path.stem),
            "fileName": bundle.quad_path.name,
            "buildIn": bool(bundle.quad.get("buildIn", False)),
            "description": bundle.quad.get("description", ""),
            "frameMass_g": round(float(bundle.quad.get("mass", 0.0)) * 1000.0, 1),
            "frameDragConstant": round(float(bundle.quad.get("frameDragConstant", 1.2)), 3),
            "frameDragArea": bundle.quad.get("frameDragArea", {}),
            "invInertia": bundle.quad.get("invInertia", {}),
            "propWashFactor": bundle.quad.get("propWashFactor", 1.0),
        },
        "motor": {
            "name": bundle.motor.get("name", ""),
            "motorKV": bundle.motor.get("motorKV"),
            "motorR": bundle.motor.get("motorR"),
            "motorI0": bundle.motor.get("motorI0"),
            "motorRth": bundle.motor.get("motorRth"),
            "motorCth": bundle.motor.get("motorCth"),
            "motorMaxT": bundle.motor.get("motorMaxT"),
            "mass_g": round(float(bundle.motor.get("mass", 0.0)) * 1000.0, 1),
        },
        "propeller": {
            "name": bundle.prop.get("name", ""),
            "bladeCount": bundle.prop.get("bladeCount"),
            "propDiameter": bundle.prop.get("propDiameter"),
            "propPitch": bundle.prop.get("propPitch"),
            "propMaxRpm": bundle.prop.get("propMaxRpm"),
            "propAFactor": bundle.prop.get("propAFactor"),
            "propTorqueFactor": bundle.prop.get("propTorqueFactor"),
            "propInertia": bundle.prop.get("propInertia"),
            "propThrustFactor": bundle.prop.get("propThrustFactor", {}),
            "propHarmonic1Amp": bundle.prop.get("propHarmonic1Amp"),
            "propHarmonic2Amp": bundle.prop.get("propHarmonic2Amp"),
            "mass_g": round(float(bundle.prop.get("mass", 0.0)) * 1000.0, 2),
        },
        "battery": {
            "name": bundle.battery.get("name", ""),
            "batCellCount": bundle.battery.get("batCellCount"),
            "batCapacity": bundle.battery.get("batCapacity"),
            "batInternalR": bundle.battery.get("batInternalR"),
            "mass_g": round(float(bundle.battery.get("mass", 0.0)) * 1000.0, 1),
        },
    }

    return {"metrics": metrics, "curves": curves, "params": params}


# ---------------------------------------------------------------------------
# Optional .bbl SYS_ID Replay via C++ simitl-replicator
# ---------------------------------------------------------------------------


def _r2_score(y_true: Any, y_pred: Any) -> float:
    import numpy as np
    ss_res = float(np.sum((y_true - y_pred) ** 2))
    ss_tot = float(np.sum((y_true - np.mean(y_true)) ** 2))
    return 1.0 - ss_res / max(ss_tot, 1e-12)


def _rmse(y_true: Any, y_pred: Any) -> float:
    import numpy as np
    return float(np.sqrt(np.mean((y_true - y_pred) ** 2)))


def evaluate_bbl_match_cpp(
    replicator_exe: pathlib.Path,
    quad_path: pathlib.Path,
    bbl_path: pathlib.Path,
    current_scale: float = 1.0,
) -> Dict[str, Any]:
    """Replay a real Betaflight .bbl trace through the C++ simitl-replicator binary."""
    import numpy as np
    from bbl_decoder import decode_bbl, extract_thrust_stand_trace, segment_sysid_trace

    bbl = decode_bbl(bbl_path)
    trace = extract_thrust_stand_trace(bbl)
    seg = segment_sysid_trace(trace)

    ibat_real = trace.ibat_a * current_scale

    with tempfile.TemporaryDirectory(prefix="simitl_bbl_eval_") as tmp:
        trace_csv = pathlib.Path(tmp) / "trace.csv"
        out_csv = pathlib.Path(tmp) / "replay.csv"

        lines = ["time_s,throttle,vbat"]
        for t_i, u_i, v_i in zip(trace.time_s, trace.throttle, trace.vbat_v):
            lines.append(f"{t_i:.6f},{u_i:.6f},{v_i:.4f}")
        trace_csv.write_text("\n".join(lines) + "\n", encoding="utf-8")

        cmd = [
            str(replicator_exe),
            "--config", str(quad_path),
            "--trace", str(trace_csv),
            "--single-motor",
            "--no-variance",
            "--out", str(out_csv),
        ]
        res = subprocess.run(cmd, capture_output=True, text=True)
        if res.returncode != 0:
            raise RuntimeError(f"simitl-replicator failed for {quad_path.name}: {res.stderr or res.stdout}")

        raw = np.loadtxt(out_csv, delimiter=",", skiprows=1)

    sim_rpm = raw[:, 2]
    sim_thrust = raw[:, 6]
    sim_curr_phase = raw[:, 7]
    sim_ibat = np.abs(sim_curr_phase) * trace.throttle

    active = trace.throttle > 0.05
    rpm_rmse = _rmse(trace.rpm[active], sim_rpm[active])
    rpm_r2 = _r2_score(trace.rpm[active], sim_rpm[active])
    thrust_rmse = _rmse(trace.thrust_n[active], sim_thrust[active])
    thrust_r2 = _r2_score(trace.thrust_n[active], sim_thrust[active])
    ibat_rmse = _rmse(ibat_real[active], sim_ibat[active])
    ibat_r2 = _r2_score(ibat_real[active], sim_ibat[active])

    # Downsample to ~350 points for crisp SVG overlay
    n = len(trace.time_s)
    stride = max(1, n // 350)
    return {
        "bbl_file": bbl_path.name,
        "duration_s": round(float(trace.time_s[-1]), 2),
        "rpm_rmse": round(rpm_rmse, 1),
        "rpm_r2": round(rpm_r2, 4),
        "thrust_rmse_n": round(thrust_rmse, 3),
        "thrust_r2": round(thrust_r2, 4),
        "ibat_rmse_a": round(ibat_rmse, 2),
        "ibat_r2": round(ibat_r2, 4),
        "waveform": {
            "t_s": [round(float(x), 3) for x in trace.time_s[::stride]],
            "throttle": [round(float(x * 100.0), 1) for x in trace.throttle[::stride]],
            "real_rpm": [round(float(x), 0) for x in trace.rpm[::stride]],
            "sim_rpm": [round(float(x), 0) for x in sim_rpm[::stride]],
            "real_thrust": [round(float(x), 3) for x in trace.thrust_n[::stride]],
            "sim_thrust": [round(float(x), 3) for x in sim_thrust[::stride]],
            "real_ibat": [round(float(x), 2) for x in ibat_real[::stride]],
            "sim_ibat": [round(float(x), 2) for x in sim_ibat[::stride]],
        },
    }


# ---------------------------------------------------------------------------
# Class-Aware Reality & Sanity Checks Engine
# ---------------------------------------------------------------------------


def classify_quad(metrics: Dict[str, Any]) -> Tuple[str, str]:
    d = metrics["prop_diameter_in"]
    if d <= 3.6:
        return "micro", '3" Micro / Sub-250g'
    if d <= 4.5:
        return "4inch", '4" Freestyle / LR'
    if d <= 5.5:
        return "5inch", '5" Freestyle / Race'
    return "large", '6"–7"+ Long-Range'


def _check_range(
    check_id: str,
    category: str,
    label: str,
    value: float,
    unit: str,
    ok_lo: float,
    ok_hi: float,
    warn_lo: float,
    warn_hi: float,
    viz_min: float,
    viz_max: float,
    msg_ok: str,
    msg_low: str,
    msg_high: str,
) -> Dict[str, Any]:
    if ok_lo <= value <= ok_hi:
        status = "pass"
        note = msg_ok
    elif warn_lo <= value <= warn_hi:
        status = "warn"
        note = msg_low if value < ok_lo else msg_high
    else:
        status = "fail"
        note = msg_low if value < ok_lo else msg_high
    return {
        "id": check_id,
        "category": category,
        "label": label,
        "value": value,
        "unit": unit,
        "status": status,
        "ok_range": [ok_lo, ok_hi],
        "warn_range": [warn_lo, warn_hi],
        "viz_range": [viz_min, viz_max],
        "note": note,
    }


def run_sanity_checks(metrics: Dict[str, Any], bbl_match: Optional[Dict[str, Any]]) -> Dict[str, Any]:
    qclass, class_label = classify_quad(metrics)

    # Class-specific realistic envelopes
    if qclass == "micro":
        twr_ok, twr_warn = (4.0, 10.5), (2.8, 13.5)
        spd_ok, spd_warn = (75.0, 145.0), (55.0, 175.0)
        t90_ok, t90_warn = (15.0, 50.0), (10.0, 75.0)
        t10_ok, t10_warn = (25.0, 95.0), (15.0, 140.0)
        wm_ok, wm_warn = (0.35, 3.0), (0.15, 4.5)
    elif qclass == "4inch":
        twr_ok, twr_warn = (4.5, 11.5), (3.2, 14.5)
        spd_ok, spd_warn = (90.0, 165.0), (65.0, 195.0)
        t90_ok, t90_warn = (20.0, 60.0), (12.0, 90.0)
        t10_ok, t10_warn = (30.0, 110.0), (18.0, 160.0)
        wm_ok, wm_warn = (0.6, 3.5), (0.3, 5.0)
    elif qclass == "5inch":
        twr_ok, twr_warn = (6.5, 14.5), (4.5, 17.5)
        spd_ok, spd_warn = (115.0, 210.0), (85.0, 240.0)
        t90_ok, t90_warn = (25.0, 75.0), (15.0, 105.0)
        t10_ok, t10_warn = (35.0, 130.0), (20.0, 190.0)
        wm_ok, wm_warn = (1.0, 4.5), (0.5, 6.0)
    else:  # 6-7"+
        twr_ok, twr_warn = (3.5, 10.0), (2.5, 13.0)
        spd_ok, spd_warn = (95.0, 180.0), (70.0, 210.0)
        t90_ok, t90_warn = (35.0, 100.0), (20.0, 140.0)
        t10_ok, t10_warn = (50.0, 170.0), (28.0, 230.0)
        wm_ok, wm_warn = (1.2, 6.0), (0.6, 8.0)

    checks: List[Dict[str, Any]] = [
        _check_range(
            "hover_throttle", "Hover & Power", "Hover Throttle",
            metrics["hover_throttle_pct"], "%",
            16.0, 36.0, 12.0, 46.0, 0.0, 70.0,
            "Comfortable real-world hover point with good stick resolution.",
            "Too low — overpowered / twitchy low-end throttle control.",
            "Too high — heavy or underpowered; poor punch-out reserve.",
        ),
        _check_range(
            "twr", "Hover & Power", "Thrust-to-Weight Ratio",
            metrics["twr"], ":1",
            twr_ok[0], twr_ok[1], twr_warn[0], twr_warn[1], 0.0, 20.0,
            f"Realistic thrust-to-weight ratio for {class_label}.",
            "Underpowered — sluggish climb and weak recovery from dives.",
            "Over-the-top TWR — feels arcade-like; check propThrustFactor.z or mass.",
        ),
        _check_range(
            "figure_of_merit", "Hover & Power", "Electrical Figure of Merit",
            metrics["figure_of_merit"], "",
            0.34, 0.64, 0.25, 0.74, 0.0, 1.0,
            "Physically sound prop/motor electrical efficiency.",
            "Too inefficient — excessive amp draw or propTorqueFactor too high.",
            "Exceeds realistic momentum-theory efficiency — 'free thrust' (check propTorqueFactor).",
        ),
        _check_range(
            "top_speed", "Speed & Aero", "Top Level-Flight Speed",
            metrics["top_speed_kmh"], "km/h",
            spd_ok[0], spd_ok[1], spd_warn[0], spd_warn[1], 0.0, 280.0,
            f"Believable full-throttle level speed for {class_label}.",
            "Slow top speed — frameDragArea/Constant too high or thrust drops off too early.",
            "Unrealistically fast — frame drag too low or forward-flight thrust dropoff (x, y) missing.",
        ),
        _check_range(
            "cornering_bite", "Cornering & Aero", "Cornering H-Force Bite (High/Idle)",
            metrics["cornering_bite_ratio"], "×",
            1.8, 4.2, 1.35, 5.5, 0.5, 6.0,
            "Clean throttle-dependent cornering grip while preserving idle float.",
            "Weak cornering bite — quad will slide/wash out in high-speed turns.",
            "Excessive H-force scaling — feels like flying on rails.",
        ),
        _check_range(
            "cornering_grip", "Cornering & Aero", "Lateral Cornering Grip @ 20 m/s",
            metrics["cornering_grip_g"], "g",
            1.3, 3.4, 0.9, 4.5, 0.0, 5.5,
            "Crisp, realistic lateral grip when loading the props in a turn.",
            "Slippery / drifty lateral feel — low prop disk loading or H-force.",
            "Overly sticky lateral drag — decelerates too abruptly in slides.",
        ),
        _check_range(
            "windmill_gain", "Cornering & Aero", "Windmill-Brake Drop Gain",
            metrics["windmill_gain_n"], "N",
            wm_ok[0], wm_ok[1], wm_warn[0], wm_warn[1], 0.0, 7.0,
            "Spinning props add realistic windmill-brake drag in vertical drops.",
            "Minimal windmill-brake effect — drops almost like stopped props.",
            "Excessive windmill drag — feels overly parachute-like when descending.",
        ),
        _check_range(
            "wake_split", "Cornering & Aero", "Rear-Motor Wake Split",
            metrics["wake_split_pct"], "%",
            4.5, 16.5, 2.0, 22.0, -5.0, 30.0,
            "Rear motors work harder in forward flight due to front-rotor wake.",
            "Weak wake obscuration — front and rear motors load almost identically.",
            "Very large rear-vs-front RPM split — check CG / propwash / wake settings.",
        ),
        _check_range(
            "spool_up", "Spool Dynamics", "Spool-Up T90 (15→100%)",
            metrics["spool_up_rpm_ms"], "ms",
            t90_ok[0], t90_ok[1], t90_warn[0], t90_warn[1], 0.0, 160.0,
            "Realistic motor/prop acceleration response on punch-outs.",
            "Unnaturally snappy — propInertia or motorR is likely too low.",
            "Sluggish spool-up — propInertia too high or motor torque too weak.",
        ),
        _check_range(
            "spool_dn", "Spool Dynamics", "Spool-Down T10 (100→15%)",
            metrics["spool_dn_rpm_ms"], "ms",
            t10_ok[0], t10_ok[1], t10_warn[0], t10_warn[1], 0.0, 240.0,
            "Natural active-braking / coast-down feel on throttle cuts.",
            "Instant braking — propInertia too small or excessive braking torque.",
            "Floaty / slow spool-down — prop takes too long to shed RPM.",
        ),
        _check_range(
            "voltage_sag", "Battery & Thermal", "Full-Throttle Voltage Sag",
            metrics["v_sag_per_cell_v"], "V/cell",
            0.22, 0.70, 0.12, 0.90, 0.0, 1.2,
            "Realistic LiPo voltage sag under full 4-motor punch-out.",
            "Almost zero sag — batInternalR is unrealistically low (magic battery).",
            "Heavy voltage sag — batInternalR too high or pack undersized for current draw.",
        ),
        _check_range(
            "temp_margin", "Battery & Thermal", "5s Full-Throttle Thermal Margin",
            metrics["temp_margin_c"], "°C",
            25.0, 120.0, 5.0, 150.0, -20.0, 140.0,
            "Healthy thermal headroom during sustained punch-outs.",
            "Motors overheat quickly — check motorR, motorRth, or motorMaxT.",
            "Virtually no heating — check motorRth / motorCth thermal params.",
        ),
    ]

    if bbl_match is not None:
        checks.extend([
            _check_range(
                "bbl_rpm_r2", "SYS_ID Match (.bbl)", "Thrust-Stand RPM Fit (R²)",
                bbl_match["rpm_r2"], "",
                0.96, 1.0, 0.90, 1.0, 0.70, 1.0,
                "C++ simulation closely tracks real thrust-stand RPM.",
                "RPM mismatch vs. .bbl log — motorKV, motorR, or propTorqueFactor off.",
                "Exact match.",
            ),
            _check_range(
                "bbl_thrust_r2", "SYS_ID Match (.bbl)", "Thrust-Stand Thrust Fit (R²)",
                bbl_match["thrust_r2"], "",
                0.95, 1.0, 0.88, 1.0, 0.70, 1.0,
                "C++ thrust matches real load-cell recording.",
                "Thrust mismatch vs. .bbl log — check propAFactor / propThrustFactor.z.",
                "Exact match.",
            ),
            _check_range(
                "bbl_ibat_r2", "SYS_ID Match (.bbl)", "Thrust-Stand Current Fit (R²)",
                bbl_match["ibat_r2"], "",
                0.88, 1.0, 0.75, 1.0, 0.50, 1.0,
                "C++ current draw tracks the real thrust-stand current.",
                "Current mismatch vs. .bbl log — check propTorqueFactor, motorR, or --current-scale.",
                "Exact match.",
            ),
        ])

    n_pass = sum(1 for c in checks if c["status"] == "pass")
    n_warn = sum(1 for c in checks if c["status"] == "warn")
    n_fail = sum(1 for c in checks if c["status"] == "fail")
    score = round(100.0 * (n_pass + 0.5 * n_warn) / max(len(checks), 1))

    return {
        "quad_class": qclass,
        "class_label": class_label,
        "score": score,
        "pass": n_pass,
        "warn": n_warn,
        "fail": n_fail,
        "checks": checks,
    }


# ---------------------------------------------------------------------------
# HTML Report Assembly
# ---------------------------------------------------------------------------


def render_html_report(report_data: Dict[str, Any], template_path: pathlib.Path, out_path: pathlib.Path) -> None:
    tpl = template_path.read_text(encoding="utf-8")
    payload = json.dumps(report_data, separators=(",", ":"))
    # Escape </script> just in case a quad description contains it
    payload = payload.replace("</", "<\\/")
    html = tpl.replace("__DASHBOARD_DATA__", payload)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(html, encoding="utf-8")


# ---------------------------------------------------------------------------
# CLI Entry Point
# ---------------------------------------------------------------------------


def main() -> None:
    repo = default_repo_root()
    default_cfg = DEFAULT_CONFIG_DIR if DEFAULT_CONFIG_DIR.is_dir() else (repo / "tools" / "simitl-playback" / "config")

    parser = argparse.ArgumentParser(
        description="Generate a standalone interactive HTML Quadcopter Diagnostics Dashboard using C++ SimITL."
    )
    parser.add_argument(
        "--config-dir",
        type=pathlib.Path,
        default=default_cfg,
        help=f"Pr0Drone config root containing quad/, motor/, propeller/, battery/ (default: {default_cfg})",
    )
    parser.add_argument(
        "--quads",
        nargs="+",
        type=pathlib.Path,
        default=None,
        help="Optional specific quad JSON files to evaluate (default: all quad/*.json in --config-dir)",
    )
    parser.add_argument(
        "--bbl",
        type=pathlib.Path,
        default=None,
        help="Optional Betaflight SYS_ID .bbl thrust-stand log to replay & overlay against C++ simitl-replicator",
    )
    parser.add_argument(
        "--current-scale",
        type=float,
        default=1.0,
        help="Current sensor scale multiplier for --bbl overlay (default: 1.0)",
    )
    parser.add_argument(
        "--lib",
        type=pathlib.Path,
        default=None,
        help="Override path to compiled libSimITL.so / libSimITL.dll",
    )
    parser.add_argument(
        "--sim-exe",
        type=pathlib.Path,
        default=None,
        help="Override path to compiled simitl-replicator executable (used when --bbl is supplied)",
    )
    parser.add_argument(
        "--eeprom",
        type=pathlib.Path,
        default=None,
        help="Override seed Betaflight EEPROM .bin for closed-loop SITL aero checks",
    )
    parser.add_argument(
        "--out",
        type=pathlib.Path,
        default=pathlib.Path("output/quad_dashboard.html"),
        help="Output standalone HTML file path (default: output/quad_dashboard.html)",
    )
    args = parser.parse_args()

    config_dir = args.config_dir.resolve()
    if args.quads:
        quad_paths = [p.resolve() for p in args.quads]
    else:
        quad_dir = config_dir / "quad"
        if not quad_dir.is_dir():
            raise FileNotFoundError(f"Quad config directory not found: {quad_dir}")
        quad_paths = sorted(quad_dir.glob("*.json"))

    if not quad_paths:
        raise FileNotFoundError(f"No quad JSON configs found in {config_dir}")

    lib_path = find_simitl_lib(repo, args.lib)
    eeprom_src = find_seed_eeprom(repo, config_dir, args.eeprom)
    replicator_exe = find_replicator_exe(repo, args.sim_exe)
    if replicator_exe is None:
        raise FileNotFoundError(
            "Compiled C++ `simitl-replicator` binary not found. "
            "Build it with `./build.sh` or pass `--sim-exe <path>`."
        )

    print(f"SimITL C++ library : {lib_path}")
    print(f"Config directory   : {config_dir} ({len(quad_paths)} quad(s))")
    if args.bbl:
        print(f"SYS_ID .bbl log    : {args.bbl}")

    lib = load_simitl(lib_path)

    # Load all quad bundles first so any broken JSON is reported cleanly
    bundles: List[QuadConfigBundle] = []
    skipped: List[Tuple[str, str]] = []
    for qp in quad_paths:
        try:
            bundles.append(load_quad_bundle(qp))
        except Exception as exc:
            skipped.append((qp.name, str(exc)))
            print(f"  [SKIP] {qp.name}: {exc}")

    if not bundles:
        raise RuntimeError("No valid quad configs could be loaded.")

    quad_results: List[Dict[str, Any]] = []
    t_start = time.perf_counter()

    with tempfile.TemporaryDirectory(prefix="simitl_dash_", ignore_cleanup_errors=True) as tmpdir:
        eeprom_copy = pathlib.Path(tmpdir) / "seed_eeprom.bin"
        shutil.copyfile(eeprom_src, eeprom_copy)
        eeprom_bytes = str(eeprom_copy).encode("ascii")

        # Boot Betaflight SITL once (using first quad)
        print("Booting C++ Betaflight SITL once...")
        first_init = bundle_to_state_init(bundles[0], eeprom_bytes, apply_variance=False)
        lib.simitl_init(ctypes.byref(first_init))
        boot_inp = make_quad_input(bundles[0], dt=0.001)
        hold_state_pitched(lib, boot_inp, 0.0, 0.0, 0.0, 0.0, 8000)

        for idx, bundle in enumerate(bundles, 1):
            t_q = time.perf_counter()
            qname = bundle.quad.get("name", bundle.quad_path.stem)
            print(f"[{idx}/{len(bundles)}] Evaluating {qname} ({bundle.quad_path.name})...")
            ev = evaluate_quad_cpp(lib, replicator_exe, bundle, eeprom_bytes)

            bbl_match = None
            if args.bbl is not None and replicator_exe is not None:
                bbl_match = evaluate_bbl_match_cpp(
                    replicator_exe, bundle.quad_path, args.bbl.resolve(), current_scale=args.current_scale
                )

            sanity = run_sanity_checks(ev["metrics"], bbl_match)
            m = ev["metrics"]
            dt_q = time.perf_counter() - t_q
            print(
                f"    Score={sanity['score']:3d}/100 ({sanity['pass']}P/{sanity['warn']}W/{sanity['fail']}F) | "
                f"Hover={m['hover_throttle_pct']:4.1f}% | TWR={m['twr']:4.1f} | "
                f"Top={m['top_speed_kmh']:5.1f} km/h | T90/T10={m['spool_up_rpm_ms']:4.1f}/{m['spool_dn_rpm_ms']:4.1f}ms | "
                f"Sag={m['v_sag_per_cell_v']:.2f}V/c | Grip={m['cornering_grip_g']:.2f}g ({dt_q:.2f}s)"
            )

            quad_results.append({
                "id": bundle.quad_path.stem,
                "name": qname,
                "file": bundle.quad_path.name,
                "metrics": ev["metrics"],
                "curves": ev["curves"],
                "params": ev["params"],
                "sanity": sanity,
                "bbl_match": bbl_match,
            })

    elapsed = time.perf_counter() - t_start
    report = {
        "meta": {
            "generated_at": datetime.now(timezone.utc).strftime("%Y-%m-%d %H:%M UTC"),
            "config_dir": str(config_dir),
            "simitl_lib": lib_path.name,
            "bbl_file": args.bbl.name if args.bbl else None,
            "quad_count": len(quad_results),
            "eval_seconds": round(elapsed, 2),
        },
        "quads": quad_results,
    }

    template_path = pathlib.Path(__file__).resolve().parent / "dashboard_template.html"
    out_path = args.out.resolve()
    render_html_report(report, template_path, out_path)
    print(f"\nDashboard written to: {out_path} ({out_path.stat().st_size / 1024:.1f} KB, {elapsed:.1f}s total)")

    sys.stdout.flush()
    if platform.system() == "Windows":
        k32 = ctypes.windll.kernel32
        k32.GetCurrentProcess.restype = ctypes.c_void_p
        k32.TerminateProcess.argtypes = [ctypes.c_void_p, ctypes.c_uint]
        k32.TerminateProcess(k32.GetCurrentProcess(), 0)
    os._exit(0)


if __name__ == "__main__":
    main()
