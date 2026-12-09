#!/usr/bin/env python3
"""Generate a standalone interactive HTML Quadcopter Diagnostics Dashboard.

Single source of truth: every physics metric, throttle curve, hover point,
spool-up/spool-down transient, voltage sag, full-to-empty SoC & thermal
endurance, Blackbox-style RPM vs. gyro noise spectrogram, closed-loop Betaflight
PID step response & high-throttle stability, propwash descent catch, top forward
speed & motor headroom, cornering H-force, multi-regime top-down 180-deg
cornering flight path, windmill-brake drop drag, wake obscuration split, and
optional .bbl SYS_ID replay is computed exclusively by the compiled C++ SimITL
engine (`libSimITL` + `simitl-replicator`). No Python physics fallback is used.

Usage:
  python tools/replicator/quad_dashboard.py
  python tools/replicator/quad_dashboard.py --config-dir /path/to/pr0drone/config --out output/quad_dashboard.html
  python tools/replicator/quad_dashboard.py --config-dir /path/to/pr0drone/config --bbl path/to/sys_id.bbl
"""

from __future__ import annotations

import argparse
import cmath
import ctypes
import json
import math
import os
import pathlib
import platform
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


DEFAULT_CONFIG_DIR = (
    pathlib.Path.home() / "AppData" / "LocalLow" / "SigSegOwl" / "pr0p" / "config"
    if platform.system() == "Windows"
    else pathlib.Path.home() / ".config" / "unity3d" / "sigsegowl" / "pr0p" / "config"
)


# ---------------------------------------------------------------------------
# Pure-Python Signal & Geometry Helpers (zero external dependencies)
# ---------------------------------------------------------------------------


def _fft_radix2(x: List[complex]) -> List[complex]:
    """Iterative Cooley-Tukey radix-2 FFT (len(x) must be a power of 2)."""
    n = len(x)
    a = list(x)
    j = 0
    for i in range(1, n):
        bit = n >> 1
        while j & bit:
            j ^= bit
            bit >>= 1
        j ^= bit
        if i < j:
            a[i], a[j] = a[j], a[i]
    length = 2
    while length <= n:
        ang = -2.0 * math.pi / length
        wlen = cmath.exp(1j * ang)
        half = length // 2
        for i in range(0, n, length):
            w = 1.0 + 0.0j
            for k in range(half):
                u = a[i + k]
                v = a[i + k + half] * w
                a[i + k] = u + v
                a[i + k + half] = u - v
                w *= wlen
        length <<= 1
    return a


def _rfft_mag_hann(samples: List[float]) -> List[float]:
    """Single-sided amplitude spectrum (Hann-windowed, DC-removed) for power-of-2 length."""
    n = len(samples)
    if n < 4 or (n & (n - 1)) != 0:
        return []
    mean_v = sum(samples) / n
    win_sum = 0.0
    buf: List[complex] = []
    for i, s in enumerate(samples):
        w = 0.5 * (1.0 - math.cos(2.0 * math.pi * i / (n - 1)))
        win_sum += w
        buf.append(complex((s - mean_v) * w, 0.0))
    spec = _fft_radix2(buf)
    scale = 2.0 / max(win_sum, 1e-9)
    half = n // 2 + 1
    mags = [abs(spec[k]) * scale for k in range(half)]
    mags[0] *= 0.5
    if half > 1:
        mags[-1] *= 0.5
    return mags


def _fit_circle_2d(xs: List[float], zs: List[float]) -> Optional[Dict[str, float]]:
    """Algebraic least-squares circle fit: x^2 + z^2 = D*x + E*z + F -> (cx, cz, r)."""
    n = len(xs)
    if n < 5:
        return None
    s_xx = s_xz = s_x = 0.0
    s_zz = s_z = 0.0
    b0 = b1 = b2 = 0.0
    for x, z in zip(xs, zs):
        r2 = x * x + z * z
        s_xx += x * x
        s_xz += x * z
        s_x += x
        s_zz += z * z
        s_z += z
        b0 += x * r2
        b1 += z * r2
        b2 += r2
    a = [
        [s_xx, s_xz, s_x],
        [s_xz, s_zz, s_z],
        [s_x, s_z, float(n)],
    ]
    b = [b0, b1, b2]
    # Gaussian elimination with partial pivoting (3x3)
    for col in range(3):
        piv = max(range(col, 3), key=lambda r: abs(a[r][col]))
        if abs(a[piv][col]) < 1e-9:
            return None
        if piv != col:
            a[col], a[piv] = a[piv], a[col]
            b[col], b[piv] = b[piv], b[col]
        for row in range(col + 1, 3):
            fac = a[row][col] / a[col][col]
            for k in range(col, 3):
                a[row][k] -= fac * a[col][k]
            b[row] -= fac * b[col]
    sol = [0.0, 0.0, 0.0]
    for col in (2, 1, 0):
        s = b[col] - sum(a[col][k] * sol[k] for k in range(col + 1, 3))
        sol[col] = s / a[col][col]
    cx = 0.5 * sol[0]
    cz = 0.5 * sol[1]
    rad2 = sol[2] + cx * cx + cz * cz
    if rad2 <= 0.0:
        return None
    r = math.sqrt(rad2)
    if r > 500.0 or not math.isfinite(r):
        return None
    return {"cx": round(cx, 2), "cz": round(cz, 2), "r": round(r, 2)}


def _mat3_transpose_mul_vec(r0: Vec3F, r1: Vec3F, r2: Vec3F, v: Vec3F) -> Tuple[float, float, float]:
    """Compute R^T * v (world -> body frame). Matches SimITL xform_inv."""
    return (
        r0.x * v.x + r1.x * v.y + r2.x * v.z,
        r0.y * v.x + r1.y * v.y + r2.y * v.z,
        r0.z * v.x + r1.z * v.y + r2.z * v.z,
    )


def _clamp(val: float, lo: float, hi: float) -> float:
    return lo if val < lo else (hi if val > hi else val)


def _interp1(xs: List[float], ys: List[float], x_target: float) -> float:
    if not xs:
        return 0.0
    if x_target <= xs[0]:
        return ys[0]
    if x_target >= xs[-1]:
        return ys[-1]
    for i in range(len(xs) - 1):
        if xs[i] <= x_target <= xs[i + 1]:
            span = xs[i + 1] - xs[i]
            t = (x_target - xs[i]) / span if abs(span) > 1e-12 else 0.0
            return ys[i] + t * (ys[i + 1] - ys[i])
    return ys[-1]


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
    for search_dir in (config_dir / "quad", repo / "tools" / "simitl-playback" / "config" / "quad"):
        if search_dir.is_dir():
            bins = sorted(search_dir.glob("*.bin"))
            if bins:
                return bins[0]
    raise FileNotFoundError(
        "No Betaflight seed EEPROM (.bin) found in config directory or tools/simitl-playback/config/quad. "
        "Pass `--eeprom <path>`."
    )


def resolve_quad_eeprom(
    quad_path: pathlib.Path,
    seed_eeprom: pathlib.Path,
    override: Optional[pathlib.Path],
) -> Tuple[pathlib.Path, bool]:
    """Return (eeprom_path, is_quad_specific). Prefers `<quad>.bin` alongside the quad JSON."""
    if override is not None:
        return override, False
    candidate = quad_path.with_suffix(".bin")
    if candidate.is_file():
        return candidate, True
    return seed_eeprom, False


def check_stale_binaries(
    repo: pathlib.Path, lib_path: pathlib.Path, replicator_exe: pathlib.Path
) -> Optional[str]:
    """Warn if C++ physics or replicator source files are newer than compiled binaries."""
    sim_srcs = [
        repo / "src" / "sim" / "physics.cpp",
        repo / "src" / "sim" / "physics.h",
        repo / "src" / "sim" / "bf.cpp",
        repo / "src" / "sim" / "sim.cpp",
        repo / "src" / "network" / "packets.h",
    ]
    rep_srcs = sim_srcs + [
        repo / "tools" / "replicator" / "main.cpp",
        repo / "tools" / "replicator" / "config.h",
    ]
    lib_mt = lib_path.stat().st_mtime
    rep_mt = replicator_exe.stat().st_mtime

    for p in sim_srcs:
        if p.is_file() and p.stat().st_mtime > lib_mt + 2.0:
            return (
                f"Compiled {lib_path.name} may be stale ({p.relative_to(repo)} is newer). "
                "Run `./build.sh` to rebuild."
            )
    for p in rep_srcs:
        if p.is_file() and p.stat().st_mtime > rep_mt + 2.0:
            return (
                f"Compiled {replicator_exe.name} may be stale ({p.relative_to(repo)} is newer). "
                "Run `./build.sh` to rebuild."
            )
    return None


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


def bank_left_matrix_rad(phi_rad: float) -> Tuple[Vec3F, Vec3F, Vec3F]:
    """Rotation matrix tilting upAxis=(0,1,0) left (-X) by phi_rad: upAxis=(-sin, cos, 0)."""
    c = math.cos(phi_rad)
    s = math.sin(phi_rad)
    return (
        Vec3F(c, -s, 0.0),
        Vec3F(s, c, 0.0),
        Vec3F(0.0, 0.0, 1.0),
    )


def hold_state_banked(
    lib: ctypes.CDLL,
    inp: StateInput,
    vx: float,
    vy: float,
    vz: float,
    bank_deg: float,
    n_steps: int,
) -> StateOutput:
    inp.contact = 1
    inp.linearVelocity = Vec3F(vx, vy, vz)
    inp.angularVelocity = Vec3F(0.0, 0.0, 0.0)
    r0, r1, r2 = bank_left_matrix_rad(math.radians(bank_deg))
    inp.rotation[0], inp.rotation[1], inp.rotation[2] = r0, r1, r2
    for _ in range(n_steps):
        lib.simitl_update(ctypes.byref(inp))
    return lib.simitl_get_state()


# ---------------------------------------------------------------------------
# Headless simitl-replicator Subprocess Runners (C++ Single Source of Truth)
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
    lib.simitl_update(ctypes.byref(inp))
    for _ in range(settle_ms):
        lib.simitl_update(ctypes.byref(inp))
    return lib.simitl_get_state()


def _dc_battery_current(out: StateOutput, throttle: float) -> float:
    duty = _clamp(throttle, 0.0, 1.0)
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
        hi_v = y0 + 0.10 * span
        lo_v = y0 + 0.90 * span
        t_lo = next((t_ms[i] for i in range(start_idx, end_idx + 1) if y[i] <= hi_v), t_ms[start_idx])
        t_hi = next((t_ms[i] for i in range(start_idx, end_idx + 1) if y[i] <= lo_v), t_ms[end_idx])
    return max(0.0, t_hi - t_lo)


def _run_replicator_trace(
    replicator_exe: pathlib.Path,
    quad_path: pathlib.Path,
    trace_rows: List[Tuple[float, float]],
    single_motor: bool = False,
) -> List[Tuple[float, ...]]:
    """Run a (time_s, throttle) trace through the compiled C++ simitl-replicator binary."""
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
            raise RuntimeError(
                f"simitl-replicator failed for {quad_path.name} (rc={res.returncode}): {res.stderr or res.stdout}"
            )

        rows: List[Tuple[float, ...]] = []
        with out_csv.open("r", encoding="utf-8") as f:
            next(f)
            for line in f:
                parts = line.strip().split(",")
                if len(parts) >= 10:
                    rows.append(tuple(float(x) for x in parts[:10]))
        return rows


def _run_replicator_noise_sweep(
    replicator_exe: pathlib.Path,
    quad_path: pathlib.Path,
) -> Dict[str, Any]:
    """Run C++ --noise-sweep (21 throttle plateaus x 256 samples @ 2000 Hz) and build 2D spectrogram."""
    with tempfile.TemporaryDirectory(prefix="simitl_noise_") as tmp:
        out_csv = pathlib.Path(tmp) / "noise.csv"
        cmd = [
            str(replicator_exe),
            "--config", str(quad_path),
            "--noise-sweep",
            "--out", str(out_csv),
        ]
        res = subprocess.run(cmd, capture_output=True, text=True)
        if res.returncode != 0:
            raise RuntimeError(
                f"simitl-replicator --noise-sweep failed (rc={res.returncode}): {res.stderr or res.stdout}"
            )

        bins_gx: Dict[int, List[float]] = {}
        bins_gy: Dict[int, List[float]] = {}
        bins_gz: Dict[int, List[float]] = {}
        bins_rpm: Dict[int, List[float]] = {}
        bins_thr: Dict[int, float] = {}

        with out_csv.open("r", encoding="utf-8") as f:
            next(f)
            for line in f:
                parts = line.strip().split(",")
                if len(parts) < 6:
                    continue
                b = int(parts[0])
                bins_thr[b] = float(parts[1]) * 100.0
                bins_rpm.setdefault(b, []).append(float(parts[2]))
                bins_gx.setdefault(b, []).append(float(parts[3]))
                bins_gy.setdefault(b, []).append(float(parts[4]))
                bins_gz.setdefault(b, []).append(float(parts[5]))

    fs = 2000.0
    n_fft = 256
    df = fs / n_fft  # 7.8125 Hz
    max_k = 65       # 0 .. 500 Hz (64 * 7.8125 = 500.0 Hz)
    freqs_hz = [round(k * df, 1) for k in range(max_k)]

    thr_list: List[float] = []
    rpm_list: List[float] = []
    rms_list: List[float] = []
    db_matrix: List[List[float]] = []

    peak_amp_overall = 0.0
    peak_hz_overall = 0.0

    for b in sorted(bins_gx.keys()):
        gx = bins_gx[b][:n_fft]
        gy = bins_gy[b][:n_fft]
        gz = bins_gz[b][:n_fft]
        if len(gx) < n_fft:
            continue
        avg_rpm = sum(bins_rpm[b]) / max(len(bins_rpm[b]), 1)
        mx = sum(gx) / n_fft
        my = sum(gy) / n_fft
        mz = sum(gz) / n_fft
        rms_x = math.sqrt(sum((v - mx) ** 2 for v in gx) / n_fft)
        rms_y = math.sqrt(sum((v - my) ** 2 for v in gy) / n_fft)
        rms_z = math.sqrt(sum((v - mz) ** 2 for v in gz) / n_fft)
        rms_3d = math.sqrt(rms_x * rms_x + rms_y * rms_y + rms_z * rms_z)

        mag_x = _rfft_mag_hann(gx)
        mag_z = _rfft_mag_hann(gz)
        row_db: List[float] = []
        for k in range(max_k):
            amp = 0.5 * (mag_x[k] + mag_z[k])
            if b >= 4 and k >= 2 and amp > peak_amp_overall:
                peak_amp_overall = amp
                peak_hz_overall = k * df
            db = 20.0 * math.log10(max(amp, 1e-2))
            row_db.append(round(db, 1))

        thr_list.append(round(bins_thr[b], 1))
        rpm_list.append(round(avg_rpm, 0))
        rms_list.append(round(rms_3d, 2))
        db_matrix.append(row_db)

    return {
        "throttle_pct": thr_list,
        "rpm": rpm_list,
        "rms_dps": rms_list,
        "freqs_hz": freqs_hz,
        "db": db_matrix,
        "peak_hz": round(peak_hz_overall, 1),
        "peak_db": round(20.0 * math.log10(max(peak_amp_overall, 1e-2)), 1),
    }


def _run_replicator_discharge(
    replicator_exe: pathlib.Path,
    quad_path: pathlib.Path,
    throttle: float,
    airspeed: float,
    pitch_deg: float = 55.0,
    max_time: float = 600.0,
    cutoff_vcell: float = 2.75,
) -> Dict[str, Any]:
    """Run C++ --discharge full-to-empty battery & thermal simulation."""
    with tempfile.TemporaryDirectory(prefix="simitl_dis_") as tmp:
        out_csv = pathlib.Path(tmp) / "discharge.csv"
        cmd = [
            str(replicator_exe),
            "--config", str(quad_path),
            "--discharge",
            "--no-variance",
            "--throttle", f"{throttle:.4f}",
            "--airspeed", f"{airspeed:.3f}",
            "--pitch-deg", f"{pitch_deg:.2f}",
            "--max-time", f"{max_time:.1f}",
            "--cutoff-vcell", f"{cutoff_vcell:.3f}",
            "--out", str(out_csv),
        ]
        res = subprocess.run(cmd, capture_output=True, text=True)
        if res.returncode != 0:
            raise RuntimeError(
                f"simitl-replicator --discharge failed (rc={res.returncode}): {res.stderr or res.stdout}"
            )

        rows: List[Tuple[float, ...]] = []
        with out_csv.open("r", encoding="utf-8") as f:
            next(f)
            for line in f:
                parts = line.strip().split(",")
                if len(parts) >= 11:
                    rows.append(tuple(float(x) for x in parts[:11]))

    if not rows:
        return {
            "t_s": [], "soc_pct": [], "vcell_ocv": [], "vcell_sag": [],
            "temp_c": [], "current_a": [], "burnout_s": None, "time_33v_s": 0.0,
            "time_30v_s": 0.0, "end_s": 0.0, "peak_temp_c": 25.0,
            "vcell_80dod": 0.0, "sag_80dod": 0.0, "limiter": "Unknown",
        }

    cells_guess = max(1, round(rows[0][3] / 4.2))
    burnout_s: Optional[float] = None
    time_33v_s: Optional[float] = None
    time_30v_s: Optional[float] = None
    vcell_80dod: Optional[float] = None
    sag_80dod: Optional[float] = None
    peak_temp_c = 0.0

    for idx, r in enumerate(rows):
        t, _u, soc, v_ocv, _v_sag, v_cell, _curr, temp, _rpm, _thr, burned = r
        if temp > peak_temp_c:
            peak_temp_c = temp
        if burned >= 0.5 and burnout_s is None:
            burnout_s = t
        if idx >= 1 and time_33v_s is None and v_cell <= 3.30:
            time_33v_s = t
        if idx >= 1 and time_30v_s is None and v_cell <= 3.00:
            time_30v_s = t
        if vcell_80dod is None and soc <= 20.0:
            vcell_80dod = v_cell
            sag_80dod = max(0.0, (v_ocv / cells_guess) - v_cell)

    end_s = rows[-1][0]
    if time_33v_s is None:
        time_33v_s = end_s
    if time_30v_s is None:
        time_30v_s = end_s
    if vcell_80dod is None:
        # Take the lowest-SoC active point before burnout/end
        active = [r for r in rows if r[10] < 0.5]
        last = active[-1] if active else rows[-1]
        vcell_80dod = last[5]
        sag_80dod = max(0.0, (last[3] / cells_guess) - last[5])

    limiter = "Motor Burnout" if burnout_s is not None else "Battery Cutoff"

    # Downsample to <= 120 points while preserving first, last, and burnout point
    n = len(rows)
    stride = max(1, n // 110)
    keep = set(range(0, n, stride))
    keep.add(n - 1)
    if burnout_s is not None:
        for i, r in enumerate(rows):
            if r[10] >= 0.5:
                keep.add(i)
                if i > 0:
                    keep.add(i - 1)
                break
    sel = [rows[i] for i in sorted(keep)]

    return {
        "t_s": [round(r[0], 2) for r in sel],
        "soc_pct": [round(r[2], 1) for r in sel],
        "vcell_ocv": [round(r[3] / cells_guess, 3) for r in sel],
        "vcell_sag": [round(r[5], 3) for r in sel],
        "temp_c": [round(r[7], 1) for r in sel],
        "current_a": [round(r[6], 1) for r in sel],
        "burnout_s": round(burnout_s, 1) if burnout_s is not None else None,
        "time_33v_s": round(time_33v_s, 1),
        "time_30v_s": round(time_30v_s, 1),
        "end_s": round(burnout_s if burnout_s is not None else time_30v_s, 1),
        "peak_temp_c": round(peak_temp_c, 1),
        "vcell_80dod": round(vcell_80dod, 3),
        "sag_80dod": round(sag_80dod, 3),
        "limiter": limiter,
    }


# ---------------------------------------------------------------------------
# Closed-Loop Flight Controller & 6-DOF Maneuver Tests (libSimITL + Betaflight)
# ---------------------------------------------------------------------------


def _run_pid_step_axis(
    lib: ctypes.CDLL,
    init: StateInit,
    bundle: QuadConfigBundle,
    hover_rc_thr: float,
    axis: str,
) -> Dict[str, Any]:
    """Run a closed-loop Betaflight rate step test on roll/pitch/yaw."""
    lib.simitl_reinit_physics(ctypes.byref(init))
    inp = make_quad_input(bundle, dt=0.001)
    inp.openLoop = 0
    inp.rcData[4] = 1.0  # armed
    inp.rcData[2] = _clamp(hover_rc_thr, -0.75, 0.50)

    # Settle level at hover throttle with contact=1 so PID I-term & motors stabilize
    hold_state_pitched(lib, inp, 0.0, 0.0, 0.0, 0.0, 260)

    ch_map = {"roll": 0, "pitch": 1, "yaw": 3}
    ch = ch_map[axis]
    step_cmd = 0.50

    pre_ms = 40
    hold_ms = 300
    post_ms = 140
    total_ms = pre_ms + hold_ms + post_ms

    t_ms: List[float] = []
    rates_dps: List[float] = []
    max_motor_out = 0.0

    inp.contact = 0
    for step in range(total_ms):
        if pre_ms <= step < pre_ms + hold_ms:
            inp.rcData[ch] = step_cmd
        else:
            inp.rcData[ch] = 0.0
        lib.simitl_update(ctypes.byref(inp))
        out = lib.simitl_get_state()
        r0, r1, r2 = quat_to_mat3(out.orientation)
        inp.rotation[0], inp.rotation[1], inp.rotation[2] = r0, r1, r2

        bx, by, bz = _mat3_transpose_mul_vec(r0, r1, r2, out.angularVelocity)
        if axis == "roll":
            rate = -math.degrees(bz)
        elif axis == "pitch":
            rate = math.degrees(bx)
        else:
            rate = -math.degrees(by)

        t_ms.append(float(step - pre_ms))
        rates_dps.append(rate)
        m_hi = max(out.motorOutput[i] for i in range(4))
        if m_hi > max_motor_out:
            max_motor_out = m_hi

    # Analyze step-up window [pre_ms .. pre_ms + hold_ms)
    win = rates_dps[pre_ms : pre_ms + hold_ms]
    # Steady-state rate = mean of last 80 ms of the hold window
    ss_raw = sum(win[-80:]) / 80.0
    sign = 1.0 if ss_raw >= 0.0 else -1.0
    win_pos = [v * sign for v in win]
    ss = abs(ss_raw)

    if ss < 15.0:
        delay_ms = 0.0
        rise_ms = 0.0
        overshoot_pct = 0.0
        settle_ms = float(hold_ms)
    else:
        t10 = next((float(i) for i, v in enumerate(win_pos) if v >= 0.10 * ss), float(hold_ms))
        t90 = next((float(i) for i, v in enumerate(win_pos) if v >= 0.90 * ss), float(hold_ms))
        delay_ms = t10
        rise_ms = max(0.0, t90 - t10)
        peak_v = max(win_pos)
        overshoot_pct = max(0.0, (peak_v - ss) / ss * 100.0)
        # Settling time: last sample outside +/- 5% band after t90
        band = 0.05 * ss
        last_out = int(t90)
        for i in range(int(t90), len(win_pos)):
            if abs(win_pos[i] - ss) > band:
                last_out = i
        settle_ms = float(min(hold_ms, last_out))

    # Normalize sign to positive for clean plotting
    rates_plot = [round(v * sign, 1) for v in rates_dps[::4]]
    t_plot = t_ms[::4]
    return {
        "delay_ms": round(delay_ms, 1),
        "rise_ms": round(rise_ms, 1),
        "overshoot_pct": round(overshoot_pct, 1),
        "settle_ms": round(settle_ms, 1),
        "ss_dps": round(ss, 1),
        "max_motor_pct": round(max_motor_out * 100.0, 1),
        "t_ms": t_plot,
        "rate_dps": rates_plot,
    }


def _run_high_throttle_stability(
    lib: ctypes.CDLL,
    init: StateInit,
    bundle: QuadConfigBundle,
) -> Tuple[float, float]:
    """Closed-loop 85% throttle stability check with a brief 20 ms roll pulse to excite oscillations."""
    lib.simitl_reinit_physics(ctypes.byref(init))
    inp = make_quad_input(bundle, dt=0.001)
    inp.openLoop = 0
    inp.rcData[4] = 1.0
    inp.rcData[2] = 0.70  # 85% throttle
    hold_state_pitched(lib, inp, 0.0, 0.0, 0.0, 0.0, 220)

    rp_rates: List[Tuple[float, float]] = []
    motor_spreads: List[float] = []
    inp.contact = 0
    for step in range(360):
        # 20 ms small roll impulse at t=40ms to test high-throttle damping & phase margin
        inp.rcData[0] = 0.18 if 40 <= step < 60 else 0.0
        lib.simitl_update(ctypes.byref(inp))
        out = lib.simitl_get_state()
        r0, r1, r2 = quat_to_mat3(out.orientation)
        inp.rotation[0], inp.rotation[1], inp.rotation[2] = r0, r1, r2
        if step >= 110:
            bx, _by, bz = _mat3_transpose_mul_vec(r0, r1, r2, out.angularVelocity)
            rp_rates.append((math.degrees(bx), -math.degrees(bz)))
            m_vals = [out.motorOutput[i] * 100.0 for i in range(4)]
            motor_spreads.append(max(m_vals) - min(m_vals))

    n = max(len(rp_rates), 1)
    mx = sum(p[0] for p in rp_rates) / n
    mz = sum(p[1] for p in rp_rates) / n
    osc_rms = math.sqrt(sum((p[0] - mx) ** 2 + (p[1] - mz) ** 2 for p in rp_rates) / (2.0 * n))
    ripple_avg = sum(motor_spreads) / n
    return round(osc_rms, 2), round(ripple_avg, 2)


def _run_propwash_descent_test(
    lib: ctypes.CDLL,
    init: StateInit,
    bundle: QuadConfigBundle,
) -> Dict[str, float]:
    """Closed-loop dirty-air vertical descent (-10 m/s) + 65% throttle catch maneuver."""
    lib.simitl_reinit_physics(ctypes.byref(init))
    inp = make_quad_input(bundle, dt=0.001)
    inp.openLoop = 0
    inp.rcData[4] = 1.0
    inp.rcData[2] = -0.80  # low idle descent
    hold_state_pitched(lib, inp, 0.0, -10.0, 0.0, 0.0, 200)

    inp.contact = 0
    inp.rcData[2] = 0.30  # 65% throttle catch into own propwash

    rp_rates: List[Tuple[float, float]] = []
    thrusts: List[float] = []
    max_tilt_deg = 0.0

    for step in range(450):
        lib.simitl_update(ctypes.byref(inp))
        out = lib.simitl_get_state()
        r0, r1, r2 = quat_to_mat3(out.orientation)
        inp.rotation[0], inp.rotation[1], inp.rotation[2] = r0, r1, r2

        # Only score while actually descending into dirty air (vy < -1.0 m/s) and after initial 40 ms spool
        if step >= 40 and out.linearVelocity.y < -1.0:
            bx, _by, bz = _mat3_transpose_mul_vec(r0, r1, r2, out.angularVelocity)
            rp_rates.append((math.degrees(bx), -math.degrees(bz)))
            up_y = _clamp(r1.y, -1.0, 1.0)
            tilt = math.degrees(math.acos(up_y))
            if tilt > max_tilt_deg:
                max_tilt_deg = tilt
            thrusts.append(sum(out.thrust[i] for i in range(4)))

    if len(rp_rates) < 10:
        return {"osc_rms_dps": 0.0, "max_tilt_deg": 0.0, "thrust_ripple_pct": 0.0}

    n = len(rp_rates)
    mx = sum(p[0] for p in rp_rates) / n
    mz = sum(p[1] for p in rp_rates) / n
    osc_rms = math.sqrt(sum((p[0] - mx) ** 2 + (p[1] - mz) ** 2 for p in rp_rates) / (2.0 * n))

    mean_t = sum(thrusts) / max(len(thrusts), 1)
    std_t = math.sqrt(sum((t - mean_t) ** 2 for t in thrusts) / max(len(thrusts), 1))
    ripple_pct = (std_t / max(mean_t, 1e-3)) * 100.0
    return {
        "osc_rms_dps": round(osc_rms, 2),
        "max_tilt_deg": round(max_tilt_deg, 2),
        "thrust_ripple_pct": round(ripple_pct, 2),
    }


def _thrust_to_thr(thrust_req_n: float, sweep_thr: List[float], sweep_thrust_n: List[float]) -> float:
    """Invert the quad's measured C++ thrust curve: required total thrust (N) -> throttle fraction [0..1]."""
    if not sweep_thrust_n or not sweep_thr:
        return 0.5
    if thrust_req_n <= sweep_thrust_n[0]:
        return sweep_thr[0] / 100.0
    if thrust_req_n >= sweep_thrust_n[-1]:
        return 1.0
    for i in range(len(sweep_thrust_n) - 1):
        t0, t1 = sweep_thrust_n[i], sweep_thrust_n[i + 1]
        if t0 <= thrust_req_n <= t1:
            span = t1 - t0
            frac = (thrust_req_n - t0) / span if abs(span) > 1e-9 else 0.0
            return (sweep_thr[i] + frac * (sweep_thr[i + 1] - sweep_thr[i])) / 100.0
    return 1.0


def _run_steady_throttle_turn(
    lib: ctypes.CDLL,
    init: StateInit,
    bundle: QuadConfigBundle,
    throttle_frac: float,
    entry_speed_ms: float,
    entry_pitch_deg: float,
    thrust_at_thr_n: float,
    weight_n: float,
    label: str,
) -> Dict[str, Any]:
    """Option 1: Steady-Throttle 180-deg Turn (no throttle jump).

    Starts in the quad's own natural steady-state level flight at `throttle_frac`
    (`entry_speed_ms`, `entry_pitch_deg`) and never touches throttle while banking
    at max PID stick rate (+/-1.0) to hold level flight (y ~ 0) through 180 deg.
    """
    lib.simitl_reinit_physics(ctypes.byref(init))
    inp = make_quad_input(bundle, dt=0.001)
    inp.openLoop = 0
    inp.rcData[4] = 1.0
    rc_thr = _clamp(2.0 * throttle_frac - 1.0, -0.80, 1.0)
    inp.rcData[2] = rc_thr

    init_pitch = _clamp(entry_pitch_deg, 6.0, 82.0)
    out = hold_state_pitched(lib, inp, 0.0, 0.0, entry_speed_ms, init_pitch, 220)
    r0, r1, r2 = quat_to_mat3(out.orientation)
    inp.rotation[0], inp.rotation[1], inp.rotation[2] = r0, r1, r2

    mass_kg = weight_n / 9.81
    eff_thrust_n = max(thrust_at_thr_n, weight_n * 1.15)
    cos_min_cap = math.cos(math.radians(82.0))

    x_pos = y_pos = z_pos = 0.0
    max_alt_dev = 0.0
    x_hist: List[float] = [0.0]
    z_hist: List[float] = [0.0]
    spd_hist: List[float] = [round(entry_speed_ms, 1)]
    hdg_hist: List[float] = [0.0]

    prev_vx = out.linearVelocity.x
    prev_vz = out.linearVelocity.z
    prev_hdg = 0.0
    unwrapped_hdg = 0.0
    t_90: Optional[float] = None
    t_180: Optional[float] = None
    peak_lat_g = 0.0
    min_speed = entry_speed_ms

    dt = 0.001
    max_steps = 3400
    att_sat_rad = 0.14
    yaw_sat_rad = 0.16
    kd_att = 0.035
    kd_yaw = 0.035

    inp.contact = 0
    for step in range(1, max_steps + 1):
        vx, vy, vz = out.linearVelocity.x, out.linearVelocity.y, out.linearVelocity.z
        vh = math.hypot(vx, vz)
        fx, fz = (vx / vh, vz / vh) if vh > 0.5 else (0.0, 1.0)
        lx, lz = -fz, fx

        # Hold level flight (y ~ 0) purely via bank angle; throttle stays pinned at rc_thr
        ay_cmd = -16.0 * y_pos - 8.0 * vy
        fy_req = _clamp(mass_kg * (9.81 + ay_cmd), 0.15 * weight_n, 2.8 * weight_n)
        cos_bank = _clamp(fy_req / eff_thrust_n, cos_min_cap, 0.97)
        sin_bank = math.sqrt(max(0.0, 1.0 - cos_bank * cos_bank))

        ux_d, uy_d, uz_d = sin_bank * lx, cos_bank, sin_bank * lz
        rx, ry, rz = r0.x, r1.x, r2.x
        ux, uy, uz = r0.y, r1.y, r2.y

        ew_x = uy * uz_d - uz * uy_d
        ew_y = uz * ux_d - ux * uz_d
        ew_z = ux * uy_d - uy * ux_d
        eb_x, _eb_y, eb_z = _mat3_transpose_mul_vec(r0, r1, r2, Vec3F(ew_x, ew_y, ew_z))
        bx, by, bz = _mat3_transpose_mul_vec(r0, r1, r2, out.angularVelocity)

        inp.rcData[0] = _clamp(-(eb_z - kd_att * bz) / att_sat_rad, -1.0, 1.0)
        inp.rcData[1] = _clamp((eb_x - kd_att * bx) / att_sat_rad, -1.0, 1.0)
        yaw_err = rx * fx + rz * fz
        inp.rcData[3] = _clamp((yaw_err - kd_yaw * by) / yaw_sat_rad, -1.0, 1.0)
        inp.rcData[2] = rc_thr

        lib.simitl_update(ctypes.byref(inp))
        out = lib.simitl_get_state()
        r0, r1, r2 = quat_to_mat3(out.orientation)
        inp.rotation[0], inp.rotation[1], inp.rotation[2] = r0, r1, r2

        nvx, nvy, nvz = out.linearVelocity.x, out.linearVelocity.y, out.linearVelocity.z
        nvh = math.hypot(nvx, nvz)
        x_pos += 0.5 * (vx + nvx) * dt
        y_pos += 0.5 * (vy + nvy) * dt
        z_pos += 0.5 * (vz + nvz) * dt
        if abs(y_pos) > max_alt_dev:
            max_alt_dev = abs(y_pos)

        ax = (nvx - prev_vx) / dt
        az = (nvz - prev_vz) / dt
        lat_a = abs(ax * lx + az * lz)
        if step > 40:
            lat_g = lat_a / 9.81
            if lat_g > peak_lat_g:
                peak_lat_g = lat_g
            if nvh < min_speed:
                min_speed = nvh
        prev_vx, prev_vz = nvx, nvz

        if nvh > 0.8:
            hdg = math.atan2(-nvx, nvz)
            d_hdg = hdg - prev_hdg
            while d_hdg > math.pi:
                d_hdg -= 2.0 * math.pi
            while d_hdg < -math.pi:
                d_hdg += 2.0 * math.pi
            unwrapped_hdg += d_hdg
            prev_hdg = hdg

        if t_90 is None and unwrapped_hdg >= 0.5 * math.pi:
            t_90 = step * dt
        if t_180 is None and unwrapped_hdg >= math.pi:
            t_180 = step * dt

        if step % 20 == 0 or t_180 is not None or step == max_steps:
            x_hist.append(round(x_pos, 2))
            z_hist.append(round(z_pos, 2))
            spd_hist.append(round(nvh, 1))
            hdg_hist.append(round(math.degrees(unwrapped_hdg), 1))

        if t_180 is not None:
            break

    exit_speed = spd_hist[-1] if spd_hist else entry_speed_ms
    overshoot_m = max(z_hist) if z_hist else 0.0
    width_radius_m = abs(x_pos) * 0.5 if abs(x_pos) > 0.2 else overshoot_m

    arc_x = [x for x, h in zip(x_hist, hdg_hist) if 15.0 <= h <= 165.0]
    arc_z = [z for z, h in zip(z_hist, hdg_hist) if 15.0 <= h <= 165.0]
    circle = _fit_circle_2d(arc_x, arc_z)
    if circle is not None and 0.5 <= circle["r"] <= 160.0:
        eff_radius_m = circle["r"]
    else:
        eff_radius_m = round(width_radius_m, 2)
        circle = {"cx": round(-eff_radius_m, 2), "cz": round(max(0.0, overshoot_m - eff_radius_m), 2), "r": eff_radius_m}

    return {
        "label": label,
        "entry_speed_ms": round(entry_speed_ms, 1),
        "entry_speed_kmh": round(entry_speed_ms * 3.6, 0),
        "throttle_pct": round(throttle_frac * 100.0, 0),
        "x_m": x_hist,
        "z_m": z_hist,
        "speed_ms": spd_hist,
        "circle": circle,
        "radius_m": round(eff_radius_m, 2),
        "overshoot_m": round(overshoot_m, 2),
        "max_alt_dev_m": round(max_alt_dev, 2),
        "t90_s": round(t_90 if t_90 is not None else max_steps * dt, 2),
        "t180_s": round(t_180 if t_180 is not None else max_steps * dt, 2),
        "peak_g": round(peak_lat_g, 2),
        "exit_ms": round(exit_speed, 1),
        "min_ms": round(min_speed, 1),
    }


def _run_slingshot_reversal(
    lib: ctypes.CDLL,
    init: StateInit,
    bundle: QuadConfigBundle,
    entry_speed_ms: float,
    entry_pitch_deg: float,
    twr: float,
    sweep_thr: List[float],
    sweep_thrust_n: List[float],
    weight_n: float,
    label: str,
) -> Dict[str, Any]:
    """Option 2: 180-deg Hairpin / Slingshot Reversal (+V -> 0 -> -V along Z).

    Starts in steady level flight at +entry_speed_ms along +Z, snaps pitch back at
    max PID rate (rcData[1] = -1.0) to oppose forward drift while holding level
    altitude (y ~ 0), and punches 100% throttle until velocity reaches -entry_speed_ms.
    """
    lib.simitl_reinit_physics(ctypes.byref(init))
    inp = make_quad_input(bundle, dt=0.001)
    inp.openLoop = 0
    inp.rcData[4] = 1.0

    init_pitch = _clamp(entry_pitch_deg, 10.0, 68.0)
    init_thrust_req = weight_n / max(math.cos(math.radians(init_pitch)), 0.25)
    init_thr = _clamp(_thrust_to_thr(init_thrust_req, sweep_thr, sweep_thrust_n), 0.12, 1.0)
    inp.rcData[2] = _clamp(2.0 * init_thr - 1.0, -0.76, 1.0)
    out = hold_state_pitched(lib, inp, 0.0, 0.0, entry_speed_ms, init_pitch, 200)
    r0, r1, r2 = quat_to_mat3(out.orientation)
    inp.rotation[0], inp.rotation[1], inp.rotation[2] = r0, r1, r2

    mass_kg = weight_n / 9.81
    thrust_full_n = max(twr * weight_n, weight_n * 1.25)
    cos_min_cap = math.cos(math.radians(82.0))

    y_pos = z_pos = 0.0
    max_z = 0.0
    max_alt_dev = 0.0
    t_zero: Optional[float] = None
    t_rev: Optional[float] = None
    peak_brake_g = 0.0
    prev_vz = out.linearVelocity.z

    t_hist: List[float] = [0.0]
    z_hist: List[float] = [0.0]
    vz_hist: List[float] = [round(entry_speed_ms, 1)]

    dt = 0.001
    max_steps = 3000
    att_sat_rad = 0.14
    kd_att = 0.035

    inp.contact = 0
    for step in range(1, max_steps + 1):
        vy, vz = out.linearVelocity.y, out.linearVelocity.z
        ay_cmd = -16.0 * y_pos - 8.0 * vy
        fy_req = _clamp(mass_kg * (9.81 + ay_cmd), 0.15 * weight_n, 2.8 * weight_n)
        cos_rev = _clamp(fy_req / thrust_full_n, cos_min_cap, 0.95)
        sin_rev = math.sqrt(max(0.0, 1.0 - cos_rev * cos_rev))

        # Target thrust vector pointing backward (-Z) + upward (+Y)
        ux_d, uy_d, uz_d = 0.0, cos_rev, -sin_rev
        ux, uy, uz = r0.y, r1.y, r2.y

        ew_x = uy * uz_d - uz * uy_d
        ew_y = uz * ux_d - ux * uz_d
        ew_z = ux * uy_d - uy * ux_d
        eb_x, _eb_y, eb_z = _mat3_transpose_mul_vec(r0, r1, r2, Vec3F(ew_x, ew_y, ew_z))
        bx, by, bz = _mat3_transpose_mul_vec(r0, r1, r2, out.angularVelocity)

        inp.rcData[0] = _clamp(-(eb_z - kd_att * bz) / att_sat_rad, -1.0, 1.0)
        inp.rcData[1] = _clamp((eb_x - kd_att * bx) / att_sat_rad, -1.0, 1.0)
        inp.rcData[3] = _clamp(-0.08 * by, -0.5, 0.5)

        # Hold level vertical lift while pitching through vertical; full 100% punch once tilted back
        thrust_req_level = fy_req / max(uy, 0.14)
        thr_cmd = _clamp(_thrust_to_thr(thrust_req_level, sweep_thr, sweep_thrust_n), 0.05, 1.0)
        inp.rcData[2] = _clamp(2.0 * thr_cmd - 1.0, -0.90, 1.0)

        lib.simitl_update(ctypes.byref(inp))
        out = lib.simitl_get_state()
        r0, r1, r2 = quat_to_mat3(out.orientation)
        inp.rotation[0], inp.rotation[1], inp.rotation[2] = r0, r1, r2

        nvy, nvz = out.linearVelocity.y, out.linearVelocity.z
        y_pos += 0.5 * (vy + nvy) * dt
        z_pos += 0.5 * (vz + nvz) * dt
        if z_pos > max_z:
            max_z = z_pos
        if abs(y_pos) > max_alt_dev:
            max_alt_dev = abs(y_pos)

        az = (nvz - prev_vz) / dt
        if step > 25 and -az / 9.81 > peak_brake_g:
            peak_brake_g = -az / 9.81
        prev_vz = nvz

        if t_zero is None and nvz <= 0.0:
            t_zero = step * dt
        if t_rev is None and nvz <= -entry_speed_ms:
            t_rev = step * dt

        if step % 20 == 0 or t_rev is not None or step == max_steps:
            t_hist.append(round(step * dt, 3))
            z_hist.append(round(z_pos, 2))
            vz_hist.append(round(nvz, 1))

        if t_rev is not None:
            break

    return {
        "label": label,
        "entry_speed_ms": round(entry_speed_ms, 1),
        "t_s": t_hist,
        "z_m": z_hist,
        "vz_ms": vz_hist,
        "max_z_m": round(max_z, 2),
        "t_zero_s": round(t_zero if t_zero is not None else max_steps * dt, 2),
        "t_rev_s": round(t_rev if t_rev is not None else max_steps * dt, 2),
        "peak_brake_g": round(peak_brake_g, 2),
        "max_alt_dev_m": round(max_alt_dev, 2),
    }


def _run_turn_polar_cpp(
    lib: ctypes.CDLL,
    init: StateInit,
    bundle: QuadConfigBundle,
) -> Dict[str, Any]:
    """Option 3: Pure Physics Turn-Radius & Turn-Rate Polar vs. Speed (zero virtual pilot).

    At each forward speed v and throttle (60% & 100%), bisects bank angle in C++ SimITL
    until ay == 0 (exact level flight) and measures true steady-state lateral acceleration
    a_lat (thrust + H-force + drag) -> R(v) = v^2 / a_lat and turn rate = a_lat / v.
    """
    speeds_ms = [10.0, 15.0, 20.0, 25.0, 30.0, 35.0]
    inp = make_quad_input(bundle, dt=0.001)

    def eval_bank_at_speed(v_ms: float, thr_frac: float) -> Tuple[float, float, float, float]:
        lib.simitl_reinit_physics(ctypes.byref(init))
        inp.openLoop = 0
        inp.rcData[0] = 0.0
        inp.rcData[1] = 0.0
        inp.rcData[3] = 0.0
        inp.rcData[4] = 1.0
        inp.rcData[2] = _clamp(2.0 * thr_frac - 1.0, -0.80, 1.0)

        b_lo, b_hi = 5.0, 88.0
        best_alat = 0.5
        best_bank = 45.0
        for _ in range(8):
            b_mid = 0.5 * (b_lo + b_hi)
            out0 = hold_state_banked(lib, inp, 0.0, 0.0, v_ms, b_mid, 180)
            vx0, vy0 = out0.linearVelocity.x, out0.linearVelocity.y
            out1 = step_free(lib, inp, 35)
            ay = (out1.linearVelocity.y - vy0) / 0.035
            alat = -(out1.linearVelocity.x - vx0) / 0.035
            best_alat = max(0.2, alat)
            best_bank = b_mid
            if ay > 0.0:
                b_lo = b_mid
            else:
                b_hi = b_mid
        r_m = (v_ms * v_ms) / best_alat
        rate_dps = math.degrees(best_alat / max(v_ms, 0.5))
        return round(r_m, 2), round(rate_dps, 1), round(best_alat / 9.81, 2), round(best_bank, 1)

    speed_kmh: List[float] = []
    r_100: List[float] = []
    r_60: List[float] = []
    rate_100: List[float] = []
    rate_60: List[float] = []
    g_100: List[float] = []
    g_60: List[float] = []
    bank_100: List[float] = []
    bank_60: List[float] = []

    for v in speeds_ms:
        speed_kmh.append(round(v * 3.6, 0))
        r1, w1, g1, bk1 = eval_bank_at_speed(v, 1.00)
        r6, w6, g6, bk6 = eval_bank_at_speed(v, 0.60)
        r_100.append(r1)
        r_60.append(r6)
        rate_100.append(w1)
        rate_60.append(w6)
        g_100.append(g1)
        g_60.append(g6)
        bank_100.append(bk1)
        bank_60.append(bk6)

    return {
        "speed_kmh": speed_kmh,
        "r_100_m": r_100,
        "r_60_m": r_60,
        "rate_100_dps": rate_100,
        "rate_60_dps": rate_60,
        "g_100": g_100,
        "g_60": g_60,
        "bank_100_deg": bank_100,
        "bank_60_deg": bank_60,
        # Convenience 20 m/s (index 2) summary values
        "r_20_100_m": r_100[2],
        "r_20_60_m": r_60[2],
        "rate_20_100_dps": rate_100[2],
        "g_20_100": g_100[2],
    }


def _run_fixed_bank_60_turn(
    lib: ctypes.CDLL,
    init: StateInit,
    bundle: QuadConfigBundle,
    entry_speed_ms: float,
    entry_pitch_deg: float,
    sweep_thr: List[float],
    sweep_thrust_n: List[float],
    weight_n: float,
    label: str,
) -> Dict[str, Any]:
    """Option 4: Fixed-60-deg Bank 'Drift & Bite' 180-deg Turn.

    Every quad snaps at max PID rate to the exact same 60-deg bank angle and regulates
    throttle only to hold level flight (y ~ 0 -> T = 2*W -> 1.73g thrust centripetal accel).
    Differences in radius and drift come purely from PID snap, rotor H-force, and frame drag.
    """
    lib.simitl_reinit_physics(ctypes.byref(init))
    inp = make_quad_input(bundle, dt=0.001)
    inp.openLoop = 0
    inp.rcData[4] = 1.0

    init_pitch = _clamp(entry_pitch_deg, 10.0, 62.0)
    init_thrust_req = weight_n / max(math.cos(math.radians(init_pitch)), 0.25)
    init_thr = _clamp(_thrust_to_thr(init_thrust_req, sweep_thr, sweep_thrust_n), 0.12, 1.0)
    inp.rcData[2] = _clamp(2.0 * init_thr - 1.0, -0.76, 1.0)
    out = hold_state_pitched(lib, inp, 0.0, 0.0, entry_speed_ms, init_pitch, 200)
    r0, r1, r2 = quat_to_mat3(out.orientation)
    inp.rotation[0], inp.rotation[1], inp.rotation[2] = r0, r1, r2

    mass_kg = weight_n / 9.81
    cos_60 = 0.5
    sin_60 = math.sqrt(3.0) * 0.5

    x_pos = y_pos = z_pos = 0.0
    max_alt_dev = 0.0
    x_hist: List[float] = [0.0]
    z_hist: List[float] = [0.0]
    spd_hist: List[float] = [round(entry_speed_ms, 1)]
    hdg_hist: List[float] = [0.0]

    prev_vx = out.linearVelocity.x
    prev_vz = out.linearVelocity.z
    prev_hdg = 0.0
    unwrapped_hdg = 0.0
    t_90: Optional[float] = None
    t_180: Optional[float] = None
    peak_lat_g = 0.0
    min_speed = entry_speed_ms

    dt = 0.001
    max_steps = 4500
    att_sat_rad = 0.14
    yaw_sat_rad = 0.16
    kd_att = 0.035
    kd_yaw = 0.035

    inp.contact = 0
    for step in range(1, max_steps + 1):
        vx, vy, vz = out.linearVelocity.x, out.linearVelocity.y, out.linearVelocity.z
        vh = math.hypot(vx, vz)
        fx, fz = (vx / vh, vz / vh) if vh > 0.5 else (0.0, 1.0)
        lx, lz = -fz, fx

        # Fixed 60-deg bank target
        ux_d, uy_d, uz_d = sin_60 * lx, cos_60, sin_60 * lz
        rx, ry, rz = r0.x, r1.x, r2.x
        ux, uy, uz = r0.y, r1.y, r2.y

        ew_x = uy * uz_d - uz * uy_d
        ew_y = uz * ux_d - ux * uz_d
        ew_z = ux * uy_d - uy * ux_d
        eb_x, _eb_y, eb_z = _mat3_transpose_mul_vec(r0, r1, r2, Vec3F(ew_x, ew_y, ew_z))
        bx, by, bz = _mat3_transpose_mul_vec(r0, r1, r2, out.angularVelocity)

        inp.rcData[0] = _clamp(-(eb_z - kd_att * bz) / att_sat_rad, -1.0, 1.0)
        inp.rcData[1] = _clamp((eb_x - kd_att * bx) / att_sat_rad, -1.0, 1.0)
        yaw_err = rx * fx + rz * fz
        inp.rcData[3] = _clamp((yaw_err - kd_yaw * by) / yaw_sat_rad, -1.0, 1.0)

        # Regulate throttle strictly to hold level flight (y ~ 0) at 60-deg bank (T ~ 2*W)
        ay_cmd = -16.0 * y_pos - 8.0 * vy
        fy_req = _clamp(mass_kg * (9.81 + ay_cmd), 0.20 * weight_n, 2.8 * weight_n)
        thrust_req_level = fy_req / max(uy, 0.20)
        thr_cmd = _clamp(_thrust_to_thr(thrust_req_level, sweep_thr, sweep_thrust_n), 0.05, 1.0)
        inp.rcData[2] = _clamp(2.0 * thr_cmd - 1.0, -0.90, 1.0)

        lib.simitl_update(ctypes.byref(inp))
        out = lib.simitl_get_state()
        r0, r1, r2 = quat_to_mat3(out.orientation)
        inp.rotation[0], inp.rotation[1], inp.rotation[2] = r0, r1, r2

        nvx, nvy, nvz = out.linearVelocity.x, out.linearVelocity.y, out.linearVelocity.z
        nvh = math.hypot(nvx, nvz)
        x_pos += 0.5 * (vx + nvx) * dt
        y_pos += 0.5 * (vy + nvy) * dt
        z_pos += 0.5 * (vz + nvz) * dt
        if abs(y_pos) > max_alt_dev:
            max_alt_dev = abs(y_pos)

        ax = (nvx - prev_vx) / dt
        az = (nvz - prev_vz) / dt
        lat_a = abs(ax * lx + az * lz)
        if step > 40:
            lat_g = lat_a / 9.81
            if lat_g > peak_lat_g:
                peak_lat_g = lat_g
            if nvh < min_speed:
                min_speed = nvh
        prev_vx, prev_vz = nvx, nvz

        if nvh > 0.8:
            hdg = math.atan2(-nvx, nvz)
            d_hdg = hdg - prev_hdg
            while d_hdg > math.pi:
                d_hdg -= 2.0 * math.pi
            while d_hdg < -math.pi:
                d_hdg += 2.0 * math.pi
            unwrapped_hdg += d_hdg
            prev_hdg = hdg

        if t_90 is None and unwrapped_hdg >= 0.5 * math.pi:
            t_90 = step * dt
        if t_180 is None and unwrapped_hdg >= math.pi:
            t_180 = step * dt

        if step % 20 == 0 or t_180 is not None or step == max_steps:
            x_hist.append(round(x_pos, 2))
            z_hist.append(round(z_pos, 2))
            spd_hist.append(round(nvh, 1))
            hdg_hist.append(round(math.degrees(unwrapped_hdg), 1))

        if t_180 is not None:
            break

    exit_speed = spd_hist[-1] if spd_hist else entry_speed_ms
    overshoot_m = max(z_hist) if z_hist else 0.0
    width_radius_m = abs(x_pos) * 0.5 if abs(x_pos) > 0.2 else overshoot_m

    arc_x = [x for x, h in zip(x_hist, hdg_hist) if 15.0 <= h <= 165.0]
    arc_z = [z for z, h in zip(z_hist, hdg_hist) if 15.0 <= h <= 165.0]
    circle = _fit_circle_2d(arc_x, arc_z)
    if circle is not None and 0.5 <= circle["r"] <= 160.0:
        eff_radius_m = circle["r"]
    else:
        eff_radius_m = round(width_radius_m, 2)
        circle = {"cx": round(-eff_radius_m, 2), "cz": round(max(0.0, overshoot_m - eff_radius_m), 2), "r": eff_radius_m}

    return {
        "label": label,
        "entry_speed_ms": round(entry_speed_ms, 1),
        "bank_deg": 60.0,
        "x_m": x_hist,
        "z_m": z_hist,
        "speed_ms": spd_hist,
        "circle": circle,
        "radius_m": round(eff_radius_m, 2),
        "overshoot_m": round(overshoot_m, 2),
        "max_alt_dev_m": round(max_alt_dev, 2),
        "t90_s": round(t_90 if t_90 is not None else max_steps * dt, 2),
        "t180_s": round(t_180 if t_180 is not None else max_steps * dt, 2),
        "peak_g": round(peak_lat_g, 2),
        "exit_ms": round(exit_speed, 1),
        "min_ms": round(min_speed, 1),
    }


# ---------------------------------------------------------------------------
# Full C++ Simulation Evaluation Suite (Single Source of Truth)
# ---------------------------------------------------------------------------


def evaluate_quad_cpp(
    lib: ctypes.CDLL,
    replicator_exe: pathlib.Path,
    bundle: QuadConfigBundle,
    eeprom_bytes: bytes,
) -> Dict[str, Any]:
    """Run all static, dynamic, noise, discharge, thermal, PID, aero, and cornering tests in C++ SimITL."""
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
    sweep_pmech_w: List[float] = []

    for k in range(21):
        u = k * 0.05
        row = sweep_rows[(k + 1) * dwell_ms - 1]
        rpm = row[2]
        ptorque = row[4]
        thrust_total = row[6] * 4.0
        ibat_total = abs(row[7]) * u * 4.0
        vbat = row[9]
        p_elec = vbat * ibat_total
        p_mech = max(0.0, ptorque * (rpm * 2.0 * math.pi / 60.0) * 4.0)

        sweep_thr.append(round(u * 100.0, 1))
        sweep_rpm.append(round(rpm, 1))
        sweep_thrust_n.append(round(thrust_total, 3))
        sweep_ibat_a.append(round(ibat_total, 2))
        sweep_vbat_v.append(round(vbat, 3))
        sweep_power_w.append(round(p_elec, 1))
        sweep_pmech_w.append(p_mech)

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
    peak_ptorque_1m = sweep_rows[-1][4]
    elec_eff_full_pct = (sweep_pmech_w[-1] / max(peak_power_w, 1e-3)) * 100.0

    # Electrical Figure of Merit at full throttle
    p_ideal_1m = (max_thrust_1m_n ** 1.5) / math.sqrt(2.0 * 1.225 * max(disk_area, 1e-6))
    p_elec_1m = max(peak_power_w / 4.0, 1e-3)
    figure_of_merit = p_ideal_1m / p_elec_1m

    # Disk loading, RPM utilization, battery mass fraction, C-rate
    disk_loading_g_dm2 = (mass_kg * 1000.0) / max(4.0 * disk_area * 100.0, 1e-6)
    rpm_utilization_pct = (peak_rpm / max(float(init.propMaxRpm), 1.0)) * 100.0
    bat_mass_kg = float(bundle.battery.get("mass", 0.11))
    bat_mass_fraction_pct = (bat_mass_kg / max(mass_kg, 1e-4)) * 100.0
    cap_ah = max(cap_mah / 1000.0, 0.01)
    peak_c_rate = peak_ibat_a / cap_ah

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
        hover_total_a = hover_ibat_a + (12.0 / max(hover_vbat_v, 1.0))
        hover_time_min = (cap_mah * 0.80 / 1000.0) / max(hover_total_a, 0.1) * 60.0
        hover_pmech_w = sum(
            max(0.0, hover_out.propellerTorque[i] * hover_out.motorRpm[i] * 2.0 * math.pi / 60.0)
            for i in range(4)
        )
        elec_eff_hover_pct = (hover_pmech_w / max(hover_power_w, 1e-3)) * 100.0
    else:
        hover_thr = 1.0
        hover_rpm = peak_rpm
        hover_ibat_a = peak_ibat_a
        hover_vbat_v = v_full
        hover_power_w = peak_power_w
        hover_g_per_w = 0.0
        hover_time_min = 0.0
        elec_eff_hover_pct = elec_eff_full_pct

    # Hover throttle sensitivity: d(TWR) per +10% throttle around hover point
    t_h_lo = _interp1(sweep_thr, sweep_thrust_n, max(0.0, hover_thr * 100.0 - 5.0))
    t_h_hi = _interp1(sweep_thr, sweep_thrust_n, min(100.0, hover_thr * 100.0 + 5.0))
    hover_twr_per_10pct = (t_h_hi - t_h_lo) / max(weight_n, 1e-3)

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

    idx_up_start = 50
    idx_up_end = 399
    idx_dn_start = 400
    idx_dn_end = len(spool_t_ms) - 1

    spool_up_rpm_ms = _measure_step_time_ms(spool_t_ms, spool_rpm, idx_up_start, idx_up_end, rising=True)
    spool_dn_rpm_ms = _measure_step_time_ms(spool_t_ms, spool_rpm, idx_dn_start, idx_dn_end, rising=False)
    spool_up_thrust_ms = _measure_step_time_ms(spool_t_ms, spool_thrust, idx_up_start, idx_up_end, rising=True)
    spool_dn_thrust_ms = _measure_step_time_ms(spool_t_ms, spool_thrust, idx_dn_start, idx_dn_end, rising=False)
    peak_inrush_a = max(spool_ibat[idx_up_start : idx_up_start + 80])
    inrush_c_rate = peak_inrush_a / cap_ah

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
    # 4. Thermal 5s Static Check + Rotational / Yaw Transient Authority
    # ------------------------------------------------------------------
    lib.simitl_reinit_physics(ctypes.byref(init))
    inp.openLoop = 1
    inp.contact = 0
    inp.delta = 0.010
    for i in range(4):
        inp.motorPwm[i] = 1.0
    for _ in range(500):
        lib.simitl_update(ctypes.byref(inp))
    out_th = lib.simitl_get_state()
    temp_5s_c = sum(out_th.motorT[i] for i in range(4)) / 4.0
    temp_rise_5s_c = temp_5s_c - float(init.ambientTemp)
    temp_margin_c = float(init.motorMaxT) - temp_5s_c

    # Transient Yaw Authority (step diagonal CW vs CCW motor pairs 50% -> 100%/15% in C++ open-loop)
    lib.simitl_reinit_physics(ctypes.byref(init))
    inp.openLoop = 1
    inp.contact = 0
    inp.delta = 0.001
    for i in range(4):
        inp.motorPwm[i] = 0.50
    for _ in range(200):
        lib.simitl_update(ctypes.byref(inp))
    peak_yaw_torque = 0.0
    for i in range(4):
        inp.motorPwm[i] = 1.0 if init.quadMotorDir[i] > 0.0 else 0.15
    for _ in range(25):
        lib.simitl_update(ctypes.byref(inp))
        out_y = lib.simitl_get_state()
        tau_y = abs(sum(float(init.quadMotorDir[i]) * float(out_y.motorTorque[i]) for i in range(4)))
        if tau_y > peak_yaw_torque:
            peak_yaw_torque = tau_y

    # ------------------------------------------------------------------
    # 4b. Static RPM vs. Gyro Noise Spectrogram (C++ simitl-replicator)
    # ------------------------------------------------------------------
    noise_spec = _run_replicator_noise_sweep(replicator_exe, bundle.quad_path)
    gyro_noise_hover_rms = _interp1(noise_spec["throttle_pct"], noise_spec["rms_dps"], hover_thr * 100.0)
    gyro_noise_full_rms = noise_spec["rms_dps"][-1] if noise_spec["rms_dps"] else 0.0

    # ------------------------------------------------------------------
    # 5. Closed-Loop 6-DOF Flight Aero Tests (libSimITL + Quad's Own Betaflight EEPROM)
    # ------------------------------------------------------------------
    lib.simitl_reinit_physics(ctypes.byref(init))
    inp = make_quad_input(bundle, dt=0.001)
    inp.openLoop = 0
    inp.rcData[4] = 1.0  # armed
    inp.rcData[2] = -1.0
    hold_state_pitched(lib, inp, 0.0, 0.0, 0.0, 0.0, 150)

    # 5a. Horizontal Prop Drag (Rotor H-Force) in 20 m/s Lateral Slide (+X)
    # Subtract any thrust tilt projection (sum(T) * upAxis.x) so f_lat is pure aero drag.
    f_lat: Dict[str, float] = {}
    lat_rpm: Dict[str, float] = {}
    for label, thr_rc in (("idle", -1.0), ("mid", 0.0), ("high", 0.5)):
        inp.rcData[4] = 1.0
        inp.rcData[2] = thr_rc
        out0 = hold_state_pitched(lib, inp, 20.0, 0.0, 0.0, 0.0, 180)
        vx0 = out0.linearVelocity.x
        lat_rpm[label] = sum(out0.motorRpm[i] for i in range(4)) / 4.0

        inp.contact = 0
        thrust_x_sum = 0.0
        n_free = 30
        out1 = out0
        for _ in range(n_free):
            lib.simitl_update(ctypes.byref(inp))
            out1 = lib.simitl_get_state()
            r0, r1, r2 = quat_to_mat3(out1.orientation)
            inp.rotation[0], inp.rotation[1], inp.rotation[2] = r0, r1, r2
            tot_t = sum(out1.thrust[i] for i in range(4))
            thrust_x_sum += tot_t * r0.y  # upAxis.x = R[0][1]
        ax_total = (vx0 - out1.linearVelocity.x) / (n_free * 0.001)
        f_thrust_x = thrust_x_sum / n_free
        # Positive ax_total is deceleration in -X; positive f_thrust_x pushes in +X (reduces decel)
        f_lat[label] = max(0.0, mass_kg * ax_total + f_thrust_x)

    cornering_bite_ratio = f_lat["high"] / max(f_lat["idle"], 0.05)
    cornering_grip_g = f_lat["high"] / max(weight_n, 0.05)
    idle_float_g = f_lat["idle"] / max(weight_n, 0.05)

    f_frame_lat_20 = 0.5 * 1.225 * 400.0 * float(init.frameDragConstant) * float(init.frameDragArea.x)
    f_hforce_only_20 = max(0.0, f_lat["high"] - f_frame_lat_20)
    dxm_total_20 = (f_lat["high"] / max(mass_kg, 1e-3)) / 20.0
    dxm_frame_20 = (f_frame_lat_20 / max(mass_kg, 1e-3)) / 20.0
    dxm_hforce_20 = (f_hforce_only_20 / max(mass_kg, 1e-3)) / 20.0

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
    v_term_idle_ms = 15.0 * math.sqrt(weight_n / max(f_wm["idle"], 0.05))

    # 5b2. 3D Corner Passive Drag at 30 m/s diagonal
    inp.rcData[4] = -1.0
    inp.rcData[2] = -1.0
    v30_c = 30.0 / math.sqrt(3.0)
    out_3d0 = hold_state_pitched(lib, inp, v30_c, -v30_c, v30_c, 0.0, 180)
    vx30, vy30, vz30 = out_3d0.linearVelocity.x, out_3d0.linearVelocity.y, out_3d0.linearVelocity.z
    out_3d1 = step_free(lib, inp, 20)
    ax30 = (out_3d1.linearVelocity.x - vx30) / 0.020
    ay30 = (out_3d1.linearVelocity.y - vy30) / 0.020 + 9.81
    az30 = (out_3d1.linearVelocity.z - vz30) / 0.020
    corner_3d_drag_g = math.sqrt(ax30 * ax30 + ay30 * ay30 + az30 * az30) / 9.81

    # Re-arm cleanly
    inp.rcData[4] = 1.0
    inp.rcData[2] = -1.0
    hold_state_pitched(lib, inp, 0.0, 0.0, 0.0, 0.0, 150)

    # Propeller pitch ratio & zero-thrust unloading pitch speed
    prop_pitch_in = float(bundle.prop.get("propPitch", 0.0))
    prop_pitch_ratio = prop_pitch_in / max(prop_diam_in, 0.1)
    ptf_x = float(init.propThrustFactor.x)
    ptf_y = float(init.propThrustFactor.y)
    ptf_z = float(init.propThrustFactor.z)
    disc_ptf = ptf_y * ptf_y - 4.0 * ptf_x * ptf_z
    if abs(ptf_x) > 1e-12 and disc_ptf >= 0.0:
        prop_v_zero_ms = (-ptf_y - math.sqrt(disc_ptf)) / (2.0 * ptf_x)
    elif ptf_y < -1e-6:
        prop_v_zero_ms = -ptf_z / ptf_y
    else:
        prop_v_zero_ms = 0.0
    prop_v_zero_kmh = max(0.0, prop_v_zero_ms * 3.6)

    # Dynamic thrust retention at 20 m/s & 30 m/s axial inflow
    t_static_z = max(ptf_z, 1e-3)
    t_ret_20 = max(0.0, ptf_x * 400.0 + ptf_y * 20.0 + ptf_z) / t_static_z * 100.0
    t_ret_30 = max(0.0, ptf_x * 900.0 + ptf_y * 30.0 + ptf_z) / t_static_z * 100.0

    # 5c. Trailing-Motor Wake Obscuration (20 m/s forward slide +Z, closed-loop PID)
    inp.rcData[4] = 1.0
    inp.rcData[2] = 0.0
    hold_state_pitched(lib, inp, 0.0, 0.0, 20.0, 0.0, 200)
    out_wake = step_free(lib, inp, 120)
    front_rpm = 0.5 * (out_wake.motorRpm[1] + out_wake.motorRpm[3])
    rear_rpm = 0.5 * (out_wake.motorRpm[0] + out_wake.motorRpm[2])
    wake_split_rpm = rear_rpm - front_rpm
    wake_split_pct = (rear_rpm / max(front_rpm, 1.0) - 1.0) * 100.0

    # 5d. Top Level-Flight Forward Speed + Motor Headroom & Aero Pitching Moment
    def eval_level_forward(speed_ms: float, rc_thr: float = 1.0) -> Tuple[float, float, float, float, float, float]:
        """Return (az_at_level, level_pitch_deg, avg_rpm, ibat_a, headroom_pct, rear_front_pwm_diff_pct)."""
        lib.simitl_reinit_physics(ctypes.byref(init))
        inp.openLoop = 0
        inp.rcData[4] = 1.0
        inp.rcData[2] = _clamp(rc_thr, -0.80, 1.0)

        p_lo, p_hi = 5.0, 89.5
        best_az = -999.0
        best_pitch = 45.0
        best_rpm = 0.0
        best_ibat = 0.0
        best_headroom = 0.0
        best_rf_diff = 0.0
        for _ in range(8):
            p_mid = 0.5 * (p_lo + p_hi)
            out0 = hold_state_pitched(lib, inp, 0.0, 0.0, speed_ms, p_mid, 220)
            vy0, vz0 = out0.linearVelocity.y, out0.linearVelocity.z
            out1 = step_free(lib, inp, 40)
            ay = (out1.linearVelocity.y - vy0) / 0.040
            az = (out1.linearVelocity.z - vz0) / 0.040
            best_az = az
            best_pitch = p_mid
            best_rpm = sum(out1.motorRpm[i] for i in range(4)) / 4.0
            best_ibat = sum(abs(out1.motorCurrent[i]) * max(0.0, out1.motorOutput[i]) for i in range(4))
            m_pcts = [max(0.0, out1.motorOutput[i]) * 100.0 for i in range(4)]
            front_p = 0.5 * (m_pcts[1] + m_pcts[3])
            rear_p = 0.5 * (m_pcts[0] + m_pcts[2])
            best_headroom = max(0.0, 100.0 - max(m_pcts))
            best_rf_diff = rear_p - front_p
            if ay > 0.0:
                p_lo = p_mid
            else:
                p_hi = p_mid
        return best_az, best_pitch, best_rpm, best_ibat, best_headroom, best_rf_diff

    speed_curve_kmh: List[float] = []
    speed_curve_az: List[float] = []
    speed_curve_pitch: List[float] = []
    v_lo, v_hi = 5.0, 130.0
    found_hi = False
    for v_test in (15.0, 30.0, 45.0, 60.0, 75.0, 90.0):
        az_t, pitch_t, _, _, _, _ = eval_level_forward(v_test)
        speed_curve_kmh.append(round(v_test * 3.6, 1))
        speed_curve_az.append(round(az_t, 2))
        speed_curve_pitch.append(round(pitch_t, 1))
        if az_t >= 0.0:
            v_lo = v_test
        elif not found_hi:
            v_hi = v_test
            found_hi = True

    top_pitch_deg = 55.0
    top_rpm = peak_rpm
    top_ibat_a = peak_ibat_a
    top_headroom_pct = 0.0
    top_rf_diff_pct = 0.0
    if not found_hi:
        v_lo = 90.0
        v_hi = 135.0
    for _ in range(7):
        v_mid = 0.5 * (v_lo + v_hi)
        az_m, p_m, rpm_m, ib_m, hr_m, rf_m = eval_level_forward(v_mid)
        top_pitch_deg = p_m
        top_rpm = rpm_m
        top_ibat_a = ib_m
        top_headroom_pct = hr_m
        top_rf_diff_pct = rf_m
        if az_m >= 0.0:
            v_lo = v_mid
        else:
            v_hi = v_mid
    top_speed_ms = 0.5 * (v_lo + v_hi)
    top_speed_kmh = top_speed_ms * 3.6

    # Measure high-speed motor headroom at cruise/race 25 m/s (or 80% of top speed if slower)
    v_hs_probe = min(25.0, top_speed_ms * 0.80)
    # At 25 m/s, find level cruise throttle (~65%..85% rc) headroom at full-throttle attack
    _, hs25_pitch_deg, _, _, hs25_headroom_pct, hs25_rf_diff_pct = eval_level_forward(v_hs_probe)

    # Exact C++ aero pitching moment (CoP offset 2 cm + Munk moment) at top_speed_ms & top_pitch_deg
    th_rad = math.radians(top_pitch_deg)
    local_vy = top_speed_ms * math.sin(th_rad)
    local_vz = top_speed_ms * math.cos(th_rad)
    local_dir_y = math.sin(th_rad)
    local_dir_z = math.cos(th_rad)
    area_top = float(init.frameDragArea.y) * (local_dir_y ** 2) + float(init.frameDragArea.z) * (local_dir_z ** 2)
    q_dyn_top = 0.5 * 1.225 * (top_speed_ms ** 2) * float(init.frameDragConstant)
    m0 = init.quadMotorPos[0]
    motor_dist = math.sqrt(m0.x * m0.x + m0.y * m0.y + m0.z * m0.z)
    munk_pitch = (
        local_vy * local_vz * (float(init.frameDragArea.z) - float(init.frameDragArea.y))
        * 0.5 * 1.225 * float(init.frameDragConstant) * motor_dist * (mass_kg * 0.1)
    )
    cop_pitch = -0.02 * (-q_dyn_top * area_top * local_dir_z)  # cross((0,0.02,0), (0, fy, fz)).x = 0.02 * fz
    cop_pitch = 0.02 * (-q_dyn_top * area_top * local_dir_z)
    aero_pitch_moment_nm = munk_pitch + cop_pitch

    # Propeller tip speed in m/s and Mach
    speed_of_sound_ms = math.sqrt(1.4 * 287.058 * max(float(init.ambientTemp) + 273.15, 200.0))
    tip_speed_static_ms = (peak_rpm / 60.0) * math.pi * prop_diam_m
    tip_mach_static = tip_speed_static_ms / speed_of_sound_ms
    v_perp_top_ms = top_speed_ms * math.cos(math.radians(top_pitch_deg))
    tip_speed_top_ms = (top_rpm / 60.0) * math.pi * prop_diam_m + v_perp_top_ms
    tip_mach_top = tip_speed_top_ms / speed_of_sound_ms

    # ------------------------------------------------------------------
    # 6. Full-to-Empty Battery & Thermal Endurance (Static WOT, In-Flight WOT, Cruise)
    # ------------------------------------------------------------------
    dis_static = _run_replicator_discharge(
        replicator_exe, bundle.quad_path, throttle=1.0, airspeed=0.0, pitch_deg=0.0, max_time=300.0
    )
    dis_inflight = _run_replicator_discharge(
        replicator_exe,
        bundle.quad_path,
        throttle=1.0,
        airspeed=max(15.0, top_speed_ms * 0.90),
        pitch_deg=top_pitch_deg,
        max_time=400.0,
    )
    dis_cruise = _run_replicator_discharge(
        replicator_exe, bundle.quad_path, throttle=0.50, airspeed=15.0, pitch_deg=35.0, max_time=900.0
    )

    # ------------------------------------------------------------------
    # 7. Closed-Loop PID Step Response, High-Throttle Stability & Propwash Catch
    # ------------------------------------------------------------------
    hover_rc_thr = _clamp(2.0 * hover_thr - 1.0, -0.75, 0.50)
    pid_roll = _run_pid_step_axis(lib, init, bundle, hover_rc_thr, "roll")
    pid_pitch = _run_pid_step_axis(lib, init, bundle, hover_rc_thr, "pitch")
    pid_yaw = _run_pid_step_axis(lib, init, bundle, hover_rc_thr, "yaw")
    pid_max_overshoot = max(pid_roll["overshoot_pct"], pid_pitch["overshoot_pct"], pid_yaw["overshoot_pct"])
    pid_osc_rms, pid_motor_ripple = _run_high_throttle_stability(lib, init, bundle)
    propwash_res = _run_propwash_descent_test(lib, init, bundle)

    # ------------------------------------------------------------------
    # 8. Four-Part Cornering & Agility Suite (100% C++ 6-DOF SimITL)
    # ------------------------------------------------------------------
    def find_steady_cruise_at_thr(thr_frac: float) -> Tuple[float, float]:
        """Bisect natural steady-state level forward speed (m/s) & pitch (deg) at fixed throttle."""
        rc_t = _clamp(2.0 * thr_frac - 1.0, -0.80, 1.0)
        lo_v, hi_v = 2.0, max(top_speed_ms, 20.0)
        best_p = 30.0
        for _ in range(7):
            mid_v = 0.5 * (lo_v + hi_v)
            az_m, p_m, _, _, _, _ = eval_level_forward(mid_v, rc_thr=rc_t)
            best_p = p_m
            if az_m >= 0.0:
                lo_v = mid_v
            else:
                hi_v = mid_v
        return max(4.0, 0.5 * (lo_v + hi_v)), best_p

    pitch_20 = _interp1(speed_curve_kmh, speed_curve_pitch, 72.0)

    # Option 1: Steady-Throttle 180-deg Turn (no throttle jump: 50% cruise & 80% race)
    v_thr50, p_thr50 = find_steady_cruise_at_thr(0.50)
    v_thr80, p_thr80 = find_steady_cruise_at_thr(0.80)
    t_at_50 = _interp1(sweep_thr, sweep_thrust_n, 50.0)
    t_at_80 = _interp1(sweep_thr, sweep_thrust_n, 80.0)
    steady_50 = _run_steady_throttle_turn(
        lib, init, bundle, 0.50, v_thr50, p_thr50, t_at_50, weight_n,
        f"50% Throttle ({v_thr50:.0f} m/s)"
    )
    steady_80 = _run_steady_throttle_turn(
        lib, init, bundle, 0.80, v_thr80, p_thr80, t_at_80, weight_n,
        f"80% Throttle ({v_thr80:.0f} m/s)"
    )

    # Option 2: 180-deg Hairpin / Slingshot Reversal (+V -> 0 -> -V along Z)
    v_70pct = max(12.0, top_speed_ms * 0.70)
    pitch_70pct = _interp1(speed_curve_kmh, speed_curve_pitch, v_70pct * 3.6)
    slingshot_20 = _run_slingshot_reversal(
        lib, init, bundle, 20.0, min(pitch_20, 58.0), twr, sweep_thr, sweep_thrust_n, weight_n,
        "20 m/s · 100% Punch"
    )
    slingshot_70top = _run_slingshot_reversal(
        lib, init, bundle, v_70pct, min(pitch_70pct, 65.0), twr, sweep_thr, sweep_thrust_n, weight_n,
        f"70% Top ({v_70pct:.0f} m/s)"
    )

    # Option 3: Pure Physics Turn-Radius & Turn-Rate Polar vs. Speed (zero virtual pilot)
    turn_polar = _run_turn_polar_cpp(lib, init, bundle)

    # Option 4: Fixed-60-deg Bank "Drift & Bite" 180-deg Turn (20 m/s, isolates H-force & drag)
    fixed_bank_60 = _run_fixed_bank_60_turn(
        lib, init, bundle, 20.0, min(pitch_20, 55.0), sweep_thr, sweep_thrust_n, weight_n,
        "60° Fixed Bank · 20 m/s"
    )

    # ------------------------------------------------------------------
    # 9. Rotational Authority & Inertia Sanity
    # ------------------------------------------------------------------
    arm_x = sum(abs(init.quadMotorPos[i].x) for i in range(4)) / 4.0
    arm_z = sum(abs(init.quadMotorPos[i].z) for i in range(4)) / 4.0
    arm_r = math.hypot(arm_x, arm_z)
    wheelbase_mm = 2.0 * arm_r * 1000.0

    inv_ix = abs(float(init.quadInvInertia.x))
    inv_iy = abs(float(init.quadInvInertia.y))
    inv_iz = abs(float(init.quadInvInertia.z))
    ix = 1.0 / max(inv_ix, 1e-3)
    iy = 1.0 / max(inv_iy, 1e-3)
    iz = 1.0 / max(inv_iz, 1e-3)
    ixz_mean = 0.5 * (ix + iz)
    inertia_iy_ixz_ratio = iy / max(ixz_mean, 1e-9)
    gyration_ratio = math.sqrt(ixz_mean / max(mass_kg, 1e-4)) / max(arm_r, 1e-3)

    max_roll_torque = 2.0 * max_thrust_1m_n * arm_x
    max_pitch_torque = 2.0 * max_thrust_1m_n * arm_z
    max_roll_accel_deg_s2 = math.degrees(max_roll_torque * inv_iz)
    max_pitch_accel_deg_s2 = math.degrees(max_pitch_torque * inv_ix)
    roll_pitch_ratio = max_roll_accel_deg_s2 / max(max_pitch_accel_deg_s2, 1.0)

    yaw_accel_steady_deg_s2 = math.degrees((2.0 * peak_ptorque_1m) * inv_iy)
    yaw_accel_transient_deg_s2 = math.degrees(peak_yaw_torque * inv_iy)
    aero_pitch_load_pct = (abs(aero_pitch_moment_nm) / max(max_pitch_torque, 1e-4)) * 100.0

    metrics = {
        "mass_g": round(mass_kg * 1000.0, 1),
        "prop_diameter_in": round(prop_diam_in, 2),
        "cell_count": cells,
        "capacity_mah": round(cap_mah, 0),
        "wheelbase_mm": round(wheelbase_mm, 1),
        "can_hover": can_hover,
        "hover_throttle_pct": round(hover_thr * 100.0, 2),
        "hover_rpm": round(hover_rpm, 0),
        "hover_current_a": round(hover_ibat_a, 2),
        "hover_power_w": round(hover_power_w, 1),
        "hover_vbat_v": round(hover_vbat_v, 2),
        "hover_g_per_w": round(hover_g_per_w, 2),
        "hover_time_min": round(hover_time_min, 1),
        "hover_twr_per_10pct": round(hover_twr_per_10pct, 2),
        "max_thrust_total_n": round(max_thrust_total_n, 2),
        "max_thrust_total_kgf": round(max_thrust_total_n / 9.80665, 2),
        "max_thrust_1m_n": round(max_thrust_1m_n, 2),
        "twr": round(twr, 2),
        "peak_rpm": round(peak_rpm, 0),
        "peak_current_a": round(peak_ibat_a, 1),
        "peak_power_w": round(peak_power_w, 0),
        "figure_of_merit": round(figure_of_merit, 3),
        "disk_loading_g_dm2": round(disk_loading_g_dm2, 1),
        "rpm_utilization_pct": round(rpm_utilization_pct, 1),
        "elec_eff_hover_pct": round(elec_eff_hover_pct, 1),
        "elec_eff_full_pct": round(elec_eff_full_pct, 1),
        "thrust_ret_20ms_pct": round(t_ret_20, 1),
        "thrust_ret_30ms_pct": round(t_ret_30, 1),
        "v_rest_v": round(v_rest, 2),
        "v_full_v": round(v_full, 2),
        "v_sag_total_v": round(v_sag_total, 2),
        "v_sag_per_cell_v": round(v_sag_per_cell, 3),
        "v_cell_min_v": round(v_cell_min, 2),
        "peak_c_rate": round(peak_c_rate, 0),
        "inrush_c_rate": round(inrush_c_rate, 0),
        "bat_mass_fraction_pct": round(bat_mass_fraction_pct, 1),
        "wot_time_33v_s": dis_inflight["time_33v_s"],
        "wot_time_30v_s": dis_inflight["time_30v_s"],
        "sag_80dod_vcell": dis_inflight["sag_80dod"],
        "vcell_80dod_v": dis_inflight["vcell_80dod"],
        "cruise_time_33v_min": round(dis_cruise["time_33v_s"] / 60.0, 2),
        "cruise_steady_temp_c": dis_cruise["peak_temp_c"],
        "spool_up_rpm_ms": round(spool_up_rpm_ms, 1),
        "spool_dn_rpm_ms": round(spool_dn_rpm_ms, 1),
        "spool_up_thrust_ms": round(spool_up_thrust_ms, 1),
        "spool_dn_thrust_ms": round(spool_dn_thrust_ms, 1),
        "peak_inrush_a": round(peak_inrush_a, 1),
        "temp_5s_c": round(temp_5s_c, 1),
        "temp_rise_5s_c": round(temp_rise_5s_c, 1),
        "temp_margin_c": round(temp_margin_c, 1),
        "static_burnout_s": dis_static["burnout_s"],
        "static_wot_end_s": dis_static["end_s"],
        "static_wot_peak_temp_c": dis_static["peak_temp_c"],
        "static_limiter": dis_static["limiter"],
        "inflight_burnout_s": dis_inflight["burnout_s"],
        "inflight_wot_end_s": dis_inflight["end_s"],
        "inflight_wot_peak_temp_c": dis_inflight["peak_temp_c"],
        "inflight_limiter": dis_inflight["limiter"],
        "top_speed_kmh": round(top_speed_kmh, 1),
        "top_speed_ms": round(top_speed_ms, 1),
        "top_speed_pitch_deg": round(top_pitch_deg, 1),
        "top_speed_rpm": round(top_rpm, 0),
        "top_speed_current_a": round(top_ibat_a, 1),
        "hs25_headroom_pct": round(hs25_headroom_pct, 1),
        "hs25_rear_front_pwm_diff_pct": round(hs25_rf_diff_pct, 1),
        "top_headroom_pct": round(top_headroom_pct, 1),
        "top_rear_front_pwm_diff_pct": round(top_rf_diff_pct, 1),
        "aero_pitch_moment_nm": round(aero_pitch_moment_nm, 4),
        "aero_pitch_load_pct": round(aero_pitch_load_pct, 2),
        "tip_speed_static_ms": round(tip_speed_static_ms, 1),
        "tip_mach_static": round(tip_mach_static, 3),
        "tip_speed_top_ms": round(tip_speed_top_ms, 1),
        "tip_mach_top": round(tip_mach_top, 3),
        "hforce_idle_n": round(f_lat["idle"], 2),
        "hforce_mid_n": round(f_lat["mid"], 2),
        "hforce_high_n": round(f_lat["high"], 2),
        "hforce_rpm_idle": round(lat_rpm["idle"], 0),
        "hforce_rpm_mid": round(lat_rpm["mid"], 0),
        "hforce_rpm_high": round(lat_rpm["high"], 0),
        "cornering_bite_ratio": round(cornering_bite_ratio, 2),
        "cornering_grip_g": round(cornering_grip_g, 2),
        "idle_float_g": round(idle_float_g, 2),
        "dxm_total_20": round(dxm_total_20, 3),
        "dxm_frame_20": round(dxm_frame_20, 3),
        "dxm_hforce_20": round(dxm_hforce_20, 3),
        "corner_3d_drag_g": round(corner_3d_drag_g, 2),
        "v_term_idle_ms": round(v_term_idle_ms, 1),
        "prop_pitch_ratio": round(prop_pitch_ratio, 2),
        "prop_v_zero_kmh": round(prop_v_zero_kmh, 1),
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
        "roll_pitch_ratio": round(roll_pitch_ratio, 2),
        "yaw_accel_steady_deg_s2": round(yaw_accel_steady_deg_s2, 0),
        "yaw_accel_transient_deg_s2": round(yaw_accel_transient_deg_s2, 0),
        "inertia_iy_ixz_ratio": round(inertia_iy_ixz_ratio, 2),
        "gyration_ratio": round(gyration_ratio, 2),
        "pid_roll_delay_ms": pid_roll["delay_ms"],
        "pid_roll_rise_ms": pid_roll["rise_ms"],
        "pid_roll_overshoot_pct": pid_roll["overshoot_pct"],
        "pid_roll_settle_ms": pid_roll["settle_ms"],
        "pid_roll_ss_dps": pid_roll["ss_dps"],
        "pid_pitch_delay_ms": pid_pitch["delay_ms"],
        "pid_pitch_rise_ms": pid_pitch["rise_ms"],
        "pid_pitch_overshoot_pct": pid_pitch["overshoot_pct"],
        "pid_pitch_settle_ms": pid_pitch["settle_ms"],
        "pid_pitch_ss_dps": pid_pitch["ss_dps"],
        "pid_yaw_delay_ms": pid_yaw["delay_ms"],
        "pid_yaw_rise_ms": pid_yaw["rise_ms"],
        "pid_yaw_overshoot_pct": pid_yaw["overshoot_pct"],
        "pid_yaw_settle_ms": pid_yaw["settle_ms"],
        "pid_yaw_ss_dps": pid_yaw["ss_dps"],
        "pid_max_overshoot_pct": round(pid_max_overshoot, 1),
        "pid_high_thr_osc_rms_dps": pid_osc_rms,
        "pid_high_thr_motor_ripple_pct": pid_motor_ripple,
        "gyro_noise_hover_rms_dps": round(gyro_noise_hover_rms, 2),
        "gyro_noise_full_rms_dps": round(gyro_noise_full_rms, 2),
        "gyro_noise_peak_hz": noise_spec["peak_hz"],
        "gyro_noise_peak_db": noise_spec["peak_db"],
        "propwash_osc_rms_dps": propwash_res["osc_rms_dps"],
        "propwash_max_tilt_deg": propwash_res["max_tilt_deg"],
        "propwash_thrust_ripple_pct": propwash_res["thrust_ripple_pct"],
        # Cornering & Agility Suite (Options 1..4)
        "corner_20_full_radius_m": turn_polar["r_20_100_m"],
        "corner_20_mid_radius_m": turn_polar["r_20_60_m"],
        "corner_20_full_peak_g": turn_polar["g_20_100"],
        "corner_20_full_rate_dps": turn_polar["rate_20_100_dps"],
        "corner_20_full_overshoot_m": slingshot_20["max_z_m"],
        "corner_20_full_t180_s": steady_80["t180_s"],
        "steady50_speed_ms": steady_50["entry_speed_ms"],
        "steady50_radius_m": steady_50["radius_m"],
        "steady50_t180_s": steady_50["t180_s"],
        "steady80_speed_ms": steady_80["entry_speed_ms"],
        "steady80_radius_m": steady_80["radius_m"],
        "steady80_overshoot_m": steady_80["overshoot_m"],
        "steady80_t180_s": steady_80["t180_s"],
        "steady80_peak_g": steady_80["peak_g"],
        "slingshot20_drift_m": slingshot_20["max_z_m"],
        "slingshot20_t_zero_s": slingshot_20["t_zero_s"],
        "slingshot20_t_rev_s": slingshot_20["t_rev_s"],
        "slingshot20_peak_g": slingshot_20["peak_brake_g"],
        "fixed60_radius_m": fixed_bank_60["radius_m"],
        "fixed60_overshoot_m": fixed_bank_60["overshoot_m"],
        "fixed60_t180_s": fixed_bank_60["t180_s"],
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
        "pid_step": {
            "t_ms": pid_roll["t_ms"],
            "roll_dps": pid_roll["rate_dps"],
            "pitch_dps": pid_pitch["rate_dps"],
            "yaw_dps": pid_yaw["rate_dps"],
            "roll_target": pid_roll["ss_dps"],
            "pitch_target": pid_pitch["ss_dps"],
            "yaw_target": pid_yaw["ss_dps"],
        },
        "noise_spectrogram": {
            "throttle_pct": noise_spec["throttle_pct"],
            "rpm": noise_spec["rpm"],
            "rms_dps": noise_spec["rms_dps"],
            "freqs_hz": noise_spec["freqs_hz"],
            "db": noise_spec["db"],
        },
        "discharge_inflight": {
            "t_s": dis_inflight["t_s"],
            "soc_pct": dis_inflight["soc_pct"],
            "vcell_ocv": dis_inflight["vcell_ocv"],
            "vcell_sag": dis_inflight["vcell_sag"],
            "temp_c": dis_inflight["temp_c"],
            "current_a": dis_inflight["current_a"],
        },
        "discharge_static": {
            "t_s": dis_static["t_s"],
            "soc_pct": dis_static["soc_pct"],
            "vcell_sag": dis_static["vcell_sag"],
            "temp_c": dis_static["temp_c"],
        },
        "steady_turns": {
            "thr50": steady_50,
            "thr80": steady_80,
        },
        "slingshot_reversals": {
            "v20": slingshot_20,
            "v70top": slingshot_70top,
        },
        "turn_polar": turn_polar,
        "fixed_bank_60": fixed_bank_60,
    }

    params = {
        "quad": {
            "name": bundle.quad.get("name", bundle.quad_path.stem),
            "fileName": bundle.quad_path.name,
            "buildIn": bool(bundle.quad.get("buildIn", False)),
            "description": bundle.quad.get("description", ""),
            "frameMass_g": round(float(bundle.quad.get("mass", 0.0)) * 1000.0, 1),
            "wheelbase_mm": round(wheelbase_mm, 1),
            "frameDragConstant": round(float(bundle.quad.get("frameDragConstant", 1.2)), 3),
            "frameDragArea": bundle.quad.get("frameDragArea", {}),
            "invInertia": bundle.quad.get("invInertia", {}),
            "motorVariance": bundle.quad.get("motorVariance", {}),
            "propWashFactor": bundle.quad.get("propWashFactor", 1.0),
            "minPropWashSpeed": bundle.quad.get("minPropWashSpeed", 1.0),
            "maxPropWashSpeed": bundle.quad.get("maxPropWashSpeed", 18.0),
            "propWashAngleOfAttack": bundle.quad.get("propWashAngleOfAttack", 0.5),
            "maxGroundEffectDist": bundle.quad.get("maxGroundEffectDist"),
            "gyroBaseNoiseAmp": bundle.quad.get("gyroBaseNoiseAmp"),
            "frameHarmonic1": f"{bundle.quad.get('frameHarmonic1Amp', 0)} @ {bundle.quad.get('frameHarmonic1Freq', 0)} Hz",
            "frameHarmonic2": f"{bundle.quad.get('frameHarmonic2Amp', 0)} @ {bundle.quad.get('frameHarmonic2Freq', 0)} Hz",
        },
        "motor": {
            "name": bundle.motor.get("name", ""),
            "motorKV": bundle.motor.get("motorKV"),
            "motorR": bundle.motor.get("motorR"),
            "motorI0": bundle.motor.get("motorI0"),
            "motorRth": bundle.motor.get("motorRth"),
            "motorCth": bundle.motor.get("motorCth"),
            "motorMaxT": bundle.motor.get("motorMaxT"),
            "motorImbalance": bundle.motor.get("motorImbalance", {}),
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
    from bbl_decoder import decode_bbl, extract_thrust_stand_trace

    bbl = decode_bbl(bbl_path)
    trace = extract_thrust_stand_trace(bbl)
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
            raise RuntimeError(
                f"simitl-replicator failed for {quad_path.name} (rc={res.returncode}): {res.stderr or res.stdout}"
            )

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

    if qclass == "micro":
        twr_ok, twr_warn = (4.0, 11.5), (2.8, 14.0)
        spd_ok, spd_warn = (75.0, 155.0), (55.0, 180.0)
        t90_ok, t90_warn = (15.0, 55.0), (10.0, 75.0)
        t10_ok, t10_warn = (25.0, 95.0), (15.0, 140.0)
        wm_ok, wm_warn = (0.10, 1.2), (0.05, 1.8)
        bite_ok, bite_warn = (1.08, 2.2), (1.03, 2.8)
        vterm_ok, vterm_warn = (15.5, 25.0), (13.0, 30.0)
        vzero_ok, vzero_warn = (110.0, 225.0), (85.0, 260.0)
        disk_ok, disk_warn = (45.0, 165.0), (30.0, 200.0)
        rad_ok, rad_warn = (4.5, 16.5), (3.0, 22.0)
    elif qclass == "4inch":
        twr_ok, twr_warn = (4.5, 11.5), (3.2, 14.5)
        spd_ok, spd_warn = (90.0, 165.0), (65.0, 195.0)
        t90_ok, t90_warn = (20.0, 60.0), (12.0, 90.0)
        t10_ok, t10_warn = (30.0, 110.0), (18.0, 160.0)
        wm_ok, wm_warn = (0.18, 1.5), (0.08, 2.2)
        bite_ok, bite_warn = (1.12, 2.4), (1.05, 3.0)
        vterm_ok, vterm_warn = (17.5, 27.0), (15.0, 32.0)
        vzero_ok, vzero_warn = (120.0, 230.0), (95.0, 265.0)
        disk_ok, disk_warn = (50.0, 140.0), (35.0, 175.0)
        rad_ok, rad_warn = (4.0, 14.5), (2.8, 19.0)
    elif qclass == "5inch":
        twr_ok, twr_warn = (6.5, 14.5), (4.5, 17.5)
        spd_ok, spd_warn = (115.0, 210.0), (85.0, 240.0)
        t90_ok, t90_warn = (25.0, 75.0), (15.0, 105.0)
        t10_ok, t10_warn = (35.0, 130.0), (20.0, 190.0)
        wm_ok, wm_warn = (0.25, 1.8), (0.12, 2.5)
        bite_ok, bite_warn = (1.15, 2.6), (1.06, 3.4)
        vterm_ok, vterm_warn = (18.0, 29.0), (15.5, 34.0)
        vzero_ok, vzero_warn = (135.0, 250.0), (110.0, 290.0)
        disk_ok, disk_warn = (50.0, 135.0), (38.0, 165.0)
        rad_ok, rad_warn = (3.5, 13.0), (2.5, 17.5)
    else:
        twr_ok, twr_warn = (3.5, 10.0), (2.5, 13.0)
        spd_ok, spd_warn = (95.0, 180.0), (70.0, 210.0)
        t90_ok, t90_warn = (35.0, 100.0), (20.0, 140.0)
        t10_ok, t10_warn = (50.0, 170.0), (28.0, 230.0)
        wm_ok, wm_warn = (0.35, 2.5), (0.18, 3.5)
        bite_ok, bite_warn = (1.18, 2.8), (1.08, 3.6)
        vterm_ok, vterm_warn = (18.0, 29.0), (15.5, 35.0)
        vzero_ok, vzero_warn = (120.0, 235.0), (95.0, 275.0)
        disk_ok, disk_warn = (40.0, 120.0), (30.0, 150.0)
        rad_ok, rad_warn = (5.0, 18.0), (3.5, 24.0)

    inflight_margin = max(-20.0, float(metrics["temp_margin_c"]) + (float(metrics["temp_5s_c"]) - float(metrics["inflight_wot_peak_temp_c"])))

    checks: List[Dict[str, Any]] = [
        # --- Hover, Matching & Efficiency ---
        _check_range(
            "hover_throttle", "Hover, Matching & Efficiency", "Hover Throttle",
            metrics["hover_throttle_pct"], "%",
            16.0, 36.0, 12.0, 46.0, 0.0, 70.0,
            f"Comfortable hover point ({metrics['hover_g_per_w']:.1f} g/W, +{metrics['hover_twr_per_10pct']:.2f}g per 10% stick).",
            "Too low — overpowered / twitchy low-end throttle control.",
            "Too high — heavy or underpowered; poor punch-out reserve.",
        ),
        _check_range(
            "twr", "Hover, Matching & Efficiency", "Thrust-to-Weight Ratio",
            metrics["twr"], ":1",
            twr_ok[0], twr_ok[1], twr_warn[0], twr_warn[1], 0.0, 20.0,
            f"Realistic thrust-to-weight ratio for {class_label}.",
            "Underpowered — sluggish climb and weak recovery from dives.",
            "Over-the-top TWR — feels arcade-like; check propThrustFactor.z or mass.",
        ),
        _check_range(
            "disk_loading", "Hover, Matching & Efficiency", "Rotor Disk Loading",
            metrics["disk_loading_g_dm2"], " g/dm²",
            disk_ok[0], disk_ok[1], disk_warn[0], disk_warn[1], 20.0, 220.0,
            f"Realistic disk loading for {class_label} (Hover eff {metrics['hover_g_per_w']:.1f} g/W).",
            "Ultra-light disk loading — very floaty, susceptible to wind.",
            "Heavy disk loading — brick-like feel, higher hover power & propwash.",
        ),
        _check_range(
            "rpm_utilization", "Hover, Matching & Efficiency", "Prop RPM Utilization (Peak / propMaxRpm)",
            metrics["rpm_utilization_pct"], "%",
            65.0, 96.0, 52.0, 108.0, 30.0, 125.0,
            f"Motor KV & cell count cleanly match propMaxRpm ({metrics['peak_rpm']:.0f} RPM).",
            "Under-propped or low KV/cell count — prop operates well below modeled max RPM.",
            "Exceeds propMaxRpm — check KV, cell count, or propMaxRpm headroom.",
        ),
        _check_range(
            "figure_of_merit", "Hover, Matching & Efficiency", "Electrical Figure of Merit",
            metrics["figure_of_merit"], "",
            0.34, 0.64, 0.25, 0.74, 0.0, 1.0,
            f"Physically sound efficiency (Motor elec eff: hover {metrics['elec_eff_hover_pct']:.0f}%, full {metrics['elec_eff_full_pct']:.0f}%).",
            "Too inefficient — excessive amp draw or propTorqueFactor too high.",
            "Exceeds realistic momentum-theory efficiency — 'free thrust' (check propTorqueFactor).",
        ),
        _check_range(
            "hover_sensitivity", "Hover, Matching & Efficiency", "Hover Throttle Sensitivity",
            metrics["hover_twr_per_10pct"], " g/10%",
            0.25, 1.55, 0.15, 2.15, 0.0, 2.8,
            "Smooth low-end throttle resolution around hover.",
            "Very flat throttle response around hover.",
            "Twitchy hover throttle — steep thrust slope around hover point.",
        ),
        # --- Rotation Authority & Inertia Sanity ---
        _check_range(
            "inertia_ratio", "Rotation Authority & Inertia", "Planar Inertia Ratio (Iyy / Ixz)",
            metrics["inertia_iy_ixz_ratio"], "×",
            1.45, 2.00, 1.30, 2.12, 1.0, 2.4,
            f"Physically consistent X-frame inertia tensor (Roll/Pitch ratio {metrics['roll_pitch_ratio']:.2f}×).",
            "Low yaw inertia relative to roll/pitch — tall stack or invInertia.y too high.",
            "Exceeds rigid-body planar limit (~2.0) — invInertia.y is too small relative to x/z.",
        ),
        _check_range(
            "gyration_ratio", "Rotation Authority & Inertia", "Radius of Gyration (k / R_arm)",
            metrics["gyration_ratio"], "",
            0.38, 0.80, 0.28, 0.95, 0.15, 1.2,
            f"Plausible mass distribution for {metrics['wheelbase_mm']:.0f} mm wheelbase.",
            "Unrealistically tiny rotational inertia (invInertia too high) — hyper-twitchy flips.",
            "Unrealistically high rotational inertia (invInertia too low) — sluggish rotation.",
        ),
        _check_range(
            "yaw_authority", "Rotation Authority & Inertia", "Transient Yaw Angular Accel",
            metrics["yaw_accel_transient_deg_s2"], " °/s²",
            4500.0, 42000.0, 2200.0, 60000.0, 0.0, 70000.0,
            f"Crisp yaw authority (Steady aero {metrics['yaw_accel_steady_deg_s2']:.0f} °/s² · Roll {metrics['max_roll_accel_deg_s2']:.0f} °/s²).",
            "Weak yaw authority — prone to yaw washout; check propTorqueFactor or invInertia.y.",
            "Extreme yaw snap — check invInertia.y or motor torque.",
        ),
        # --- Closed-Loop FC Stability & Propwash ---
        _check_range(
            "pid_roll_rise", "FC Stability, Noise & Propwash", "Closed-Loop Roll Step Rise (10→90%)",
            metrics["pid_roll_rise_ms"], " ms",
            10.0, 65.0, 6.0, 95.0, 0.0, 130.0,
            f"Snappy Betaflight tracking (Delay {metrics['pid_roll_delay_ms']:.0f}ms, Settle {metrics['pid_roll_settle_ms']:.0f}ms, Pitch {metrics['pid_pitch_rise_ms']:.0f}ms).",
            "Ultra-fast rise — check if P/FF gains are overdriven.",
            "Sluggish PID rate response — low P/FF or heavy rotational inertia.",
        ),
        _check_range(
            "pid_overshoot", "FC Stability, Noise & Propwash", "Closed-Loop Max Step Overshoot",
            metrics["pid_max_overshoot_pct"], "%",
            0.0, 22.0, 0.0, 38.0, 0.0, 60.0,
            f"Well-damped PID step (R:{metrics['pid_roll_overshoot_pct']:.0f}% P:{metrics['pid_pitch_overshoot_pct']:.0f}% Y:{metrics['pid_yaw_overshoot_pct']:.0f}%).",
            "No overshoot.",
            "Noticeable PID bounce-back / overshoot — check D-gain or quad inertia vs. EEPROM tune.",
        ),
        _check_range(
            "pid_high_thr_osc", "FC Stability, Noise & Propwash", "High-Throttle (85%) Oscillation RMS",
            metrics["pid_high_thr_osc_rms_dps"], " °/s",
            0.0, 14.0, 0.0, 28.0, 0.0, 50.0,
            f"Clean full-power hold (Motor ripple {metrics['pid_high_thr_motor_ripple_pct']:.1f}%).",
            "Rock solid.",
            "High-throttle PID oscillation — excessive P/D gain, noise, or ESC phase lag.",
        ),
        _check_range(
            "gyro_noise_hover", "FC Stability, Noise & Propwash", "Gyro Noise RMS @ Hover",
            metrics["gyro_noise_hover_rms_dps"], " °/s",
            0.5, 24.0, 0.1, 45.0, 0.0, 65.0,
            f"Realistic gyro noise floor (Full thr {metrics['gyro_noise_full_rms_dps']:.1f} °/s · Peak @ {metrics['gyro_noise_peak_hz']:.0f} Hz).",
            "Unusually sterile gyro signal — check gyroBaseNoiseAmp / motorImbalance.",
            "Very noisy gyro — may trigger D-term heat or oscillation; check motorImbalance/harmonics.",
        ),
        _check_range(
            "propwash_osc", "FC Stability, Noise & Propwash", "Propwash Catch Oscillation (−10m/s)",
            metrics["propwash_osc_rms_dps"], " °/s",
            0.5, 45.0, 0.0, 85.0, 0.0, 120.0,
            f"Controllable dirty-air catch (Max tilt {metrics['propwash_max_tilt_deg']:.1f}°, thrust ripple {metrics['propwash_thrust_ripple_pct']:.1f}%).",
            "Virtually zero propwash disturbance — check propWashFactor.",
            "Severe propwash wobble on descent catch — check propWashFactor or PID D-term.",
        ),
        # --- Speed, Aero & High-Speed Headroom ---
        _check_range(
            "top_speed", "Speed & High-Speed Aero", "Top Level-Flight Speed",
            metrics["top_speed_kmh"], " km/h",
            spd_ok[0], spd_ok[1], spd_warn[0], spd_warn[1], 0.0, 280.0,
            f"Believable full-throttle level speed for {class_label} (@ {metrics['top_speed_pitch_deg']:.0f}° pitch).",
            "Slow top speed — frameDragArea/Constant too high or thrust drops off too early.",
            "Unrealistically fast — frame drag too low or forward-flight thrust dropoff (x, y) missing.",
        ),
        _check_range(
            "tip_mach", "Speed & High-Speed Aero", "Propeller Tip Speed (Advancing @ Top)",
            metrics["tip_mach_top"], " M",
            0.30, 0.78, 0.20, 0.88, 0.0, 1.15,
            f"Clean subsonic blade tips (static {metrics['tip_mach_static']:.2f} M → top {metrics['tip_mach_top']:.2f} M).",
            "Very low tip Mach — motor KV or cell count may be undersized for prop diameter.",
            f"Transonic/supersonic blade tips ({metrics['tip_mach_top']:.2f} M) — compressibility divergence unmodeled.",
        ),
        _check_range(
            "prop_unloading", "Speed & High-Speed Aero", "Prop Zero-Thrust Pitch Speed",
            metrics["prop_v_zero_kmh"], " km/h",
            vzero_ok[0], vzero_ok[1], vzero_warn[0], vzero_warn[1], 60.0, 340.0,
            f"Realistic unloading speed (P/D = {metrics['prop_pitch_ratio']:.2f}, retains {metrics['thrust_ret_20ms_pct']:.0f}% @ 20 m/s).",
            "Prop unloads very early — check propPitch or propThrustFactor (x, y).",
            f"Unusually high zero-thrust pitch speed (P/D = {metrics['prop_pitch_ratio']:.2f}) — high-pitch stall likely unmodeled.",
        ),
        _check_range(
            "aero_pitch_load", "Speed & High-Speed Aero", "High-Speed Aero Pitch Moment Load",
            metrics["aero_pitch_load_pct"], "%",
            0.0, 18.0, 0.0, 32.0, 0.0, 50.0,
            f"CoP + Munk pitch moment consumes {metrics['aero_pitch_load_pct']:.1f}% of pitch authority (Rear−Front PWM: {metrics['top_rear_front_pwm_diff_pct']:+.1f}%).",
            "Negligible aero pitch load.",
            "Heavy high-speed pitching moment — eats significant PID authority at top speed.",
        ),
        # --- Cornering & Rotor Aero ---
        _check_range(
            "corner_radius_20_full", "Cornering & Rotor Aero", "180° Hairpin Radius (20 m/s · 100%)",
            metrics["corner_20_full_radius_m"], " m",
            rad_ok[0], rad_ok[1], rad_warn[0], rad_warn[1], 1.5, 26.0,
            f"Crisp 180° race turn (Apex drift {metrics['corner_20_full_overshoot_m']:.1f}m, {metrics['corner_20_full_peak_g']:.1f}g, 60% thr R={metrics['corner_20_mid_radius_m']:.1f}m).",
            "Unrealistically tight turn radius — check TWR or H-force.",
            "Very wide / drifty cornering arc — low TWR, low H-force, or high mass.",
        ),
        _check_range(
            "cornering_bite", "Cornering & Rotor Aero", "Cornering H-Force Bite (High/Idle)",
            metrics["cornering_bite_ratio"], "×",
            bite_ok[0], bite_ok[1], bite_warn[0], bite_warn[1], 0.8, 3.5,
            "Clean throttle-dependent cornering grip while preserving idle float.",
            "Weak cornering bite — quad will slide/wash out in high-speed turns.",
            "Excessive H-force scaling — feels like flying on rails.",
        ),
        _check_range(
            "cornering_grip", "Cornering & Rotor Aero", "Lateral Cornering Grip @ 20 m/s",
            metrics["cornering_grip_g"], " g",
            0.35, 0.78, 0.25, 0.98, 0.0, 1.8,
            f"Realistic cornering drift/grip (Frame {metrics['dxm_frame_20']:.2f} + H-Force {metrics['dxm_hforce_20']:.2f} = {metrics['dxm_total_20']:.2f} s⁻¹).",
            "Very slippery lateral drag — frameDragArea/Cd or H-force may be too low.",
            f"Overly sticky / 'on-rails' cornering (d_x/m = {metrics['dxm_total_20']:.2f} s⁻¹).",
        ),
        _check_range(
            "horizontal_drag_dxm", "Cornering & Rotor Aero", "Total Horizontal Drag d_x/m @ 20 m/s",
            metrics["dxm_total_20"], " s⁻¹",
            0.15, 0.36, 0.10, 0.46, 0.0, 0.75,
            f"Matches real flight-ID horizontal drag (Frame {metrics['dxm_frame_20']:.2f} + H-Force {metrics['dxm_hforce_20']:.2f} s⁻¹).",
            "Lower than typical flight-ID drag — quad will carry lots of drift.",
            "Exceeds real-world flight-ID drag (0.15–0.32 s⁻¹) — check frameDragArea/Cd.",
        ),
        _check_range(
            "v_term_idle", "Cornering & Rotor Aero", "Idle Drop Terminal Speed",
            metrics["v_term_idle_ms"], " m/s",
            vterm_ok[0], vterm_ok[1], vterm_warn[0], vterm_warn[1], 8.0, 36.0,
            f"Crisp vertical drop feel (3D 30 m/s passive drag = {metrics['corner_3d_drag_g']:.2f} g).",
            "Floaty / parachute-like vertical drop — frameDragArea.y or Cd too high.",
            "Drops very fast — frameDragArea.y or Cd may be too small.",
        ),
        _check_range(
            "windmill_gain", "Cornering & Rotor Aero", "Windmill-Brake Drop Gain",
            metrics["windmill_gain_n"], " N",
            wm_ok[0], wm_ok[1], wm_warn[0], wm_warn[1], 0.0, 3.5,
            "Spinning props add realistic windmill-brake drag in vertical drops.",
            "Minimal windmill-brake effect — drops almost like stopped props.",
            "Excessive windmill drag — feels overly parachute-like when descending.",
        ),
        _check_range(
            "wake_split", "Cornering & Rotor Aero", "Rear-Motor Wake Split",
            metrics["wake_split_pct"], "%",
            4.5, 16.5, 2.0, 22.0, -5.0, 30.0,
            "Rear motors work harder in forward flight due to front-rotor wake.",
            "Weak wake obscuration — front and rear motors load almost identically.",
            "Very large rear-vs-front RPM split — check CG / propwash / wake settings.",
        ),
        # --- Spool Dynamics ---
        _check_range(
            "spool_up", "Spool Dynamics", "Spool-Up T90 (15→100%)",
            metrics["spool_up_rpm_ms"], " ms",
            t90_ok[0], t90_ok[1], t90_warn[0], t90_warn[1], 0.0, 160.0,
            f"Realistic punch-out acceleration (Thrust T90: {metrics['spool_up_thrust_ms']:.0f} ms).",
            "Unnaturally snappy — propInertia or motorR is likely too low.",
            "Sluggish spool-up — propInertia too high or motor torque too weak.",
        ),
        _check_range(
            "spool_dn", "Spool Dynamics", "Spool-Down T10 (100→15%)",
            metrics["spool_dn_rpm_ms"], " ms",
            t10_ok[0], t10_ok[1], t10_warn[0], t10_warn[1], 0.0, 240.0,
            f"Natural active-braking feel on throttle cuts (Thrust T10: {metrics['spool_dn_thrust_ms']:.0f} ms).",
            "Instant braking — propInertia too small or excessive braking torque.",
            "Floaty / slow spool-down — prop takes too long to shed RPM.",
        ),
        # --- Battery Endurance & Thermal ---
        _check_range(
            "voltage_sag", "Battery Endurance & Thermal", "Full-Throttle Voltage Sag (Fresh)",
            metrics["v_sag_per_cell_v"], " V/cell",
            0.30, 0.95, 0.18, 1.15, 0.0, 1.4,
            f"Realistic LiPo sag ({metrics['v_rest_v']:.1f}V → {metrics['v_full_v']:.1f}V, {metrics['peak_c_rate']:.0f}C steady).",
            "Too stiff — batInternalR is unrealistically low (magic battery).",
            "Heavy voltage sag — batInternalR too high or pack undersized for current draw.",
        ),
        _check_range(
            "peak_c_rate", "Battery Endurance & Thermal", "Peak Steady C-Rate",
            metrics["peak_c_rate"], " C",
            40.0, 160.0, 25.0, 210.0, 0.0, 260.0,
            f"Believable pack load ({metrics['inrush_c_rate']:.0f}C inrush · Bat mass {metrics['bat_mass_fraction_pct']:.0f}% AUW).",
            "Very light pack load — battery may be oversized for this drivetrain.",
            "Extreme C-rate — pack will sag/puff rapidly under real-world flying.",
        ),
        _check_range(
            "vcell_80dod", "Battery Endurance & Thermal", "Late-Pack WOT Cell Voltage (80% DoD)",
            metrics["vcell_80dod_v"], " V/cell",
            3.00, 3.70, 2.80, 3.90, 2.5, 4.1,
            f"Survives late-pack punch without brownout (80% DoD sag: {metrics['sag_80dod_vcell']:.2f} V/c, WOT→3.3V: {metrics['wot_time_33v_s']:.0f}s).",
            "Late-pack brownout risk (<3.0V/cell) — high batInternalR or undersized pack.",
            "Virtually no late-pack voltage drop — check batInternalR.",
        ),
        _check_range(
            "temp_margin", "Battery Endurance & Thermal", "5s Static Thermal Margin",
            metrics["temp_margin_c"], " °C",
            25.0, 120.0, 5.0, 150.0, -20.0, 140.0,
            f"5s static temp: {metrics['temp_5s_c']:.1f}°C · Static WOT limit: {metrics['static_limiter']} @ {metrics['static_wot_end_s']:.0f}s.",
            f"Heats quickly on static bench ({metrics['temp_5s_c']:.1f}°C in 5s; static burnout @ {metrics['static_burnout_s']}s).",
            "Virtually no heating — check motorRth / motorCth thermal params.",
        ),
        _check_range(
            "inflight_thermal", "Battery Endurance & Thermal", "In-Flight WOT Thermal Headroom",
            round(inflight_margin, 1), " °C",
            15.0, 110.0, 0.0, 130.0, -20.0, 130.0,
            f"Motors survive full-pack WOT flight (Peak {metrics['inflight_wot_peak_temp_c']:.0f}°C · Limiter: {metrics['inflight_limiter']} @ {metrics['inflight_wot_end_s']:.0f}s).",
            f"Motors overheat even with flight airflow (Peak {metrics['inflight_wot_peak_temp_c']:.0f}°C · Burnout @ {metrics['inflight_burnout_s']}s).",
            "Motors barely warm up in flight — check motorRth / motorCth.",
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
# Isolated Per-Quad Worker (boots Betaflight SITL cleanly with quad's own .bin)
# ---------------------------------------------------------------------------


def _run_worker_single_quad(
    quad_path: pathlib.Path,
    eeprom_src: pathlib.Path,
    eeprom_is_custom: bool,
    lib_path: pathlib.Path,
    replicator_exe: pathlib.Path,
    bbl_path: Optional[pathlib.Path],
    current_scale: float,
    out_json: pathlib.Path,
) -> None:
    bundle = load_quad_bundle(quad_path)
    lib = load_simitl(lib_path)

    with tempfile.TemporaryDirectory(prefix="simitl_worker_", ignore_cleanup_errors=True) as tmpdir:
        eeprom_copy = pathlib.Path(tmpdir) / eeprom_src.name
        shutil.copyfile(eeprom_src, eeprom_copy)
        eeprom_bytes = str(eeprom_copy).encode("ascii")

        first_init = bundle_to_state_init(bundle, eeprom_bytes, apply_variance=False)
        lib.simitl_init(ctypes.byref(first_init))
        boot_inp = make_quad_input(bundle, dt=0.001)
        hold_state_pitched(lib, boot_inp, 0.0, 0.0, 0.0, 0.0, 8000)

        # Verify Betaflight actually arms with AUX1=+1.0 and throttle LOW (catches unconfigured/reset EEPROMs)
        boot_inp.rcData[4] = 1.0
        boot_inp.rcData[2] = -1.0
        arm_out = step_free(lib, boot_inp, 220)
        if max(arm_out.motorOutput[i] for i in range(4)) < 0.01:
            out_json.write_text(
                json.dumps({"arm_failed": True, "eeprom_file": eeprom_src.name}),
                encoding="utf-8",
            )
            sys.stdout.flush()
            os._exit(0)
        # Disarm cleanly before evaluation
        boot_inp.rcData[4] = -1.0
        boot_inp.rcData[2] = -1.0
        hold_state_pitched(lib, boot_inp, 0.0, 0.0, 0.0, 0.0, 120)

        ev = evaluate_quad_cpp(lib, replicator_exe, bundle, eeprom_bytes)

        bbl_match = None
        if bbl_path is not None:
            bbl_match = evaluate_bbl_match_cpp(
                replicator_exe, bundle.quad_path, bbl_path, current_scale=current_scale
            )

        sanity = run_sanity_checks(ev["metrics"], bbl_match)
        result = {
            "id": bundle.quad_path.stem,
            "name": bundle.quad.get("name", bundle.quad_path.stem),
            "file": bundle.quad_path.name,
            "eeprom_file": eeprom_src.name,
            "eeprom_is_custom": eeprom_is_custom,
            "eeprom_warning": None,
            "metrics": ev["metrics"],
            "curves": ev["curves"],
            "params": ev["params"],
            "sanity": sanity,
            "bbl_match": bbl_match,
        }
        out_json.write_text(json.dumps(result), encoding="utf-8")

    sys.stdout.flush()
    if platform.system() == "Windows":
        k32 = ctypes.windll.kernel32
        k32.GetCurrentProcess.restype = ctypes.c_void_p
        k32.TerminateProcess.argtypes = [ctypes.c_void_p, ctypes.c_uint]
        k32.TerminateProcess(k32.GetCurrentProcess(), 0)
    os._exit(0)


# ---------------------------------------------------------------------------
# HTML Report Assembly
# ---------------------------------------------------------------------------


def render_html_report(report_data: Dict[str, Any], template_path: pathlib.Path, out_path: pathlib.Path) -> None:
    tpl = template_path.read_text(encoding="utf-8")
    payload = json.dumps(report_data, separators=(",", ":"))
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
        help="Override path to compiled simitl-replicator executable",
    )
    parser.add_argument(
        "--eeprom",
        type=pathlib.Path,
        default=None,
        help="Override Betaflight EEPROM .bin for all quads (default: use each quad's own <quad>.bin if present)",
    )
    parser.add_argument(
        "--out",
        type=pathlib.Path,
        default=pathlib.Path("output/quad_dashboard.html"),
        help="Output standalone HTML file path (default: output/quad_dashboard.html)",
    )
    # Internal per-quad worker flags (ensures clean Betaflight SITL EEPROM per quad)
    parser.add_argument("--_worker-quad", type=pathlib.Path, default=None, help=argparse.SUPPRESS)
    parser.add_argument("--_worker-eeprom", type=pathlib.Path, default=None, help=argparse.SUPPRESS)
    parser.add_argument("--_worker-eeprom-custom", action="store_true", help=argparse.SUPPRESS)
    parser.add_argument("--_worker-out", type=pathlib.Path, default=None, help=argparse.SUPPRESS)
    args = parser.parse_args()

    lib_path = find_simitl_lib(repo, args.lib)
    replicator_exe = find_replicator_exe(repo, args.sim_exe)
    if replicator_exe is None:
        raise FileNotFoundError(
            "Compiled C++ `simitl-replicator` binary not found. "
            "Build it with `./build.sh` or pass `--sim-exe <path>`."
        )

    # Internal single-quad worker entry point
    if args._worker_quad is not None:
        assert args._worker_eeprom is not None and args._worker_out is not None
        _run_worker_single_quad(
            quad_path=args._worker_quad.resolve(),
            eeprom_src=args._worker_eeprom.resolve(),
            eeprom_is_custom=bool(args._worker_eeprom_custom),
            lib_path=lib_path,
            replicator_exe=replicator_exe,
            bbl_path=args.bbl.resolve() if args.bbl else None,
            current_scale=args.current_scale,
            out_json=args._worker_out.resolve(),
        )
        return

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

    seed_eeprom = find_seed_eeprom(repo, config_dir, args.eeprom)
    stale_warn = check_stale_binaries(repo, lib_path, replicator_exe)

    print(f"SimITL C++ library : {lib_path}")
    print(f"Replicator binary  : {replicator_exe}")
    print(f"Config directory   : {config_dir} ({len(quad_paths)} quad(s))")
    if stale_warn:
        print(f"  [WARN] {stale_warn}")
    if args.bbl:
        print(f"SYS_ID .bbl log    : {args.bbl}")

    # Validate bundles upfront
    valid_paths: List[Tuple[pathlib.Path, str]] = []
    for qp in quad_paths:
        try:
            b = load_quad_bundle(qp)
            valid_paths.append((qp, b.quad.get("name", qp.stem)))
        except Exception as exc:
            print(f"  [SKIP] {qp.name}: {exc}")

    if not valid_paths:
        raise RuntimeError("No valid quad configs could be loaded.")

    quad_results: List[Dict[str, Any]] = []
    t_start = time.perf_counter()

    with tempfile.TemporaryDirectory(prefix="simitl_dash_", ignore_cleanup_errors=True) as tmpdir:
        def run_worker_cmd(qp_in: pathlib.Path, ep_in: pathlib.Path, custom_flag: bool, out_j: pathlib.Path) -> Dict[str, Any]:
            cmd = [
                sys.executable,
                str(pathlib.Path(__file__).resolve()),
                "--_worker-quad", str(qp_in),
                "--_worker-eeprom", str(ep_in),
                "--_worker-out", str(out_j),
                "--lib", str(lib_path),
                "--sim-exe", str(replicator_exe),
                "--current-scale", str(args.current_scale),
            ]
            if custom_flag:
                cmd.append("--_worker-eeprom-custom")
            if args.bbl is not None:
                cmd.extend(["--bbl", str(args.bbl.resolve())])
            res = subprocess.run(cmd, capture_output=True, text=True)
            if res.returncode != 0 or not out_j.is_file():
                raise RuntimeError(
                    f"Worker failed for {qp_in.name} (rc={res.returncode}):\n{res.stderr or res.stdout}"
                )
            return json.loads(out_j.read_text(encoding="utf-8"))

        for idx, (qp, qname) in enumerate(valid_paths, 1):
            t_q = time.perf_counter()
            eeprom_src, is_custom = resolve_quad_eeprom(qp, seed_eeprom, args.eeprom)
            tag = eeprom_src.name if is_custom else f"{eeprom_src.name} (seed)"
            print(f"[{idx}/{len(valid_paths)}] Evaluating {qname} ({qp.name}) [EEPROM: {tag}]...")

            out_json = pathlib.Path(tmpdir) / f"quad_{idx}.json"
            qres = run_worker_cmd(qp, eeprom_src, is_custom, out_json)
            if qres.get("arm_failed") and eeprom_src != seed_eeprom:
                warn_msg = (
                    f"{eeprom_src.name} failed to arm on AUX1 (check Betaflight ARM mode range); "
                    f"fell back to seed EEPROM {seed_eeprom.name}."
                )
                print(f"    [WARN] {warn_msg}")
                out_json_fb = pathlib.Path(tmpdir) / f"quad_{idx}_fb.json"
                qres = run_worker_cmd(qp, seed_eeprom, False, out_json_fb)
                qres["eeprom_warning"] = warn_msg
                qres["eeprom_file"] = f"{seed_eeprom.name} (fallback; {eeprom_src.name} failed arm)"
            elif qres.get("arm_failed"):
                raise RuntimeError(f"Seed EEPROM {eeprom_src} failed to arm on AUX1 for {qp.name}")
            sanity = qres["sanity"]
            m = qres["metrics"]
            dt_q = time.perf_counter() - t_q
            print(
                f"    Score={sanity['score']:3d}/100 ({sanity['pass']}P/{sanity['warn']}W/{sanity['fail']}F) | "
                f"Hover={m['hover_throttle_pct']:4.1f}% | TWR={m['twr']:4.1f} | "
                f"Top={m['top_speed_kmh']:5.1f} km/h | R180={m['corner_20_full_radius_m']:4.1f}m | "
                f"WOT={m['inflight_wot_end_s']:4.0f}s ({m['inflight_limiter']}) | "
                f"PID-OS={m['pid_max_overshoot_pct']:4.1f}% ({dt_q:.2f}s)"
            )
            quad_results.append(qres)

    elapsed = time.perf_counter() - t_start
    report = {
        "meta": {
            "generated_at": datetime.now(timezone.utc).strftime("%Y-%m-%d %H:%M UTC"),
            "config_dir": str(config_dir),
            "simitl_lib": lib_path.name,
            "bbl_file": args.bbl.name if args.bbl else None,
            "stale_binary_warning": stale_warn,
            "quad_count": len(quad_results),
            "eval_seconds": round(elapsed, 2),
        },
        "quads": quad_results,
    }

    template_path = pathlib.Path(__file__).resolve().parent / "dashboard_template.html"
    out_path = args.out.resolve()
    render_html_report(report, template_path, out_path)
    print(f"\nDashboard written to: {out_path} ({out_path.stat().st_size / 1024:.1f} KB, {elapsed:.1f}s total)")


if __name__ == "__main__":
    main()
