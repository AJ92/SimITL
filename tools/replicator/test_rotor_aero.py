#!/usr/bin/env python3
"""
Closed-loop rotor aerodynamics & performance regression test for libSimITL.

Loads the compiled SimITL shared library (libSimITL.dll on Windows,
libSimITL.so on Linux) via ctypes, boots full Betaflight SITL using a temporary
copy of an existing EEPROM, and verifies the three rotor aerodynamic effects in
src/sim/physics.cpp plus 8 kHz simulation throughput:

  1. Horizontal Prop Drag (Rotor H-Force):
       In a 20 m/s lateral slide, in-plane drag F_H = -C_H * rho * A * v_i_eff * v_perp
       (C_H = 0.05 with Glauert edgewise v_i rolloff, rotor d_x/m ~ 0.07-0.10 s^-1)
       scales with RPM while rolling off at high speed without double-counting frame drag.
       Idle throttle preserves freestyle float (~3.4 N), while mid/high throttle adds
       natural cornering bite (~4.0-4.4 N).
  2. Negative-Inflow Windmill Brake Drag:
       In a -15 m/s vertical drop (upward inflow through the rotor disk),
       stopped props add light blade planform drag (cd=0.03, ~4.7 N total with frame),
       whereas spinning/idling props enter the windmill-brake state (cd up to 0.15, ~5.2-5.4 N).
  3. Trailing-Motor Wake Obscuration:
       In a 20 m/s forward slide (+Z), rear motors ingest downwash wake from
       the leading rotors. Under Betaflight closed-loop attitude hold, the PID
       loop compensates by spinning rear motors ~8-12% faster than front motors
       (+1,400 to +1,800 RPM split), matching real FPV slide audio & logs.
  4. 8 kHz Real-Time Performance:
       80,000 physics + Betaflight PID steps (10.0 s of sim time) should run
       well above real-time (typically 35-50x real-time, ~2.5-3.5 us/step).

Usage:
  python tools/replicator/test_rotor_aero.py
  python tools/replicator/test_rotor_aero.py --lib path/to/libSimITL.dll

Note:
  Struct definitions (StateInit, StateInput, StateOutput) must stay in sync
  with src/network/packets.h. If StateInit changes, update the ctypes fields
  below accordingly.
"""

from __future__ import annotations

import argparse
import ctypes
import math
import os
import pathlib
import platform
import shutil
import sys
import tempfile
import time


# ---------------------------------------------------------------------------
# C ABI struct mirrors of src/network/packets.h
# ---------------------------------------------------------------------------


class Vec3F(ctypes.Structure):
    _fields_ = [("x", ctypes.c_float), ("y", ctypes.c_float), ("z", ctypes.c_float)]


class Vec4F(ctypes.Structure):
    _fields_ = [
        ("x", ctypes.c_float),
        ("y", ctypes.c_float),
        ("z", ctypes.c_float),
        ("w", ctypes.c_float),
    ]


class GpsData(ctypes.Structure):
    _fields_ = [("lat", ctypes.c_int32), ("lon", ctypes.c_int32), ("alt", ctypes.c_int32)]


class StateInit(ctypes.Structure):
    """Exact sequential layout mirror of SimITL StateInit (src/network/packets.h)."""

    _fields_ = [
        ("motorKV", ctypes.c_float * 4),
        ("motorR", ctypes.c_float * 4),
        ("motorI0", ctypes.c_float * 4),
        ("motorRth", ctypes.c_float),
        ("motorCth", ctypes.c_float),
        ("motorMaxT", ctypes.c_float),
        ("propBladeCount", ctypes.c_uint8),
        ("propDiameter", ctypes.c_float),
        ("propMaxRpm", ctypes.c_float),
        ("propAFactor", ctypes.c_float),
        ("propTorqueFactor", ctypes.c_float),
        ("propInertia", ctypes.c_float),
        ("propThrustFactor", Vec3F),
        ("propHarmonic1Amp", ctypes.c_float),
        ("propHarmonic2Amp", ctypes.c_float),
        ("frameDragArea", Vec3F),
        ("frameDragConstant", ctypes.c_float),
        ("quadMass", ctypes.c_float),
        ("quadInvInertia", Vec3F),
        ("batInternalR", ctypes.c_float),
        ("quadBatCellCount", ctypes.c_uint8),
        ("quadBatCapacityCharged", ctypes.c_float),
        ("quadBatCapacity", ctypes.c_float),
        ("quadMotorPos", Vec3F * 4),
        ("quadMotorDir", ctypes.c_float * 4),
        ("minPropWashSpeed", ctypes.c_float),
        ("maxPropWashSpeed", ctypes.c_float),
        ("propWashAngleOfAttack", ctypes.c_float),
        ("propWashFactor", ctypes.c_float),
        ("ambientTemp", ctypes.c_float),
        ("gps", GpsData),
        ("eepromName", ctypes.c_uint8 * 512),
    ]


class StateInput(ctypes.Structure):
    """Exact sequential layout mirror of SimITL StateInput (src/network/packets.h)."""

    _fields_ = [
        ("delta", ctypes.c_float),
        ("rcData", ctypes.c_float * 8),
        ("motorPwm", ctypes.c_float * 4),
        ("position", Vec3F),
        ("rotation", Vec3F * 3),
        ("angularVelocity", Vec3F),
        ("linearVelocity", Vec3F),
        ("motorImbalance", Vec3F * 4),
        ("gyroBaseNoiseAmp", ctypes.c_float),
        ("gyrobaseNoiseFreq", ctypes.c_float),
        ("frameHarmonic1Amp", ctypes.c_float),
        ("frameHarmonic1Freq", ctypes.c_float),
        ("frameHarmonic2Amp", ctypes.c_float),
        ("frameHarmonic2Freq", ctypes.c_float),
        ("propDamage", ctypes.c_float * 4),
        ("groundEffect", ctypes.c_float * 4),
        ("vbat", ctypes.c_float),
        ("contact", ctypes.c_uint8),
        ("openLoop", ctypes.c_uint8),
    ]


class StateOutput(ctypes.Structure):
    """Exact sequential layout mirror of SimITL StateOutput (src/network/packets.h)."""

    _fields_ = [
        ("orientation", Vec4F),
        ("angularVelocity", Vec3F),
        ("linearVelocity", Vec3F),
        ("motorOutput", ctypes.c_float * 4),
        ("motorRpm", ctypes.c_float * 4),
        ("motorTorque", ctypes.c_float * 4),
        ("propellerTorque", ctypes.c_float * 4),
        ("netTorque", ctypes.c_float * 4),
        ("thrust", ctypes.c_float * 4),
        ("motorCurrent", ctypes.c_float * 4),
        ("motorT", ctypes.c_float * 4),
        ("motorStatus", ctypes.c_int32 * 4),
        ("batteryVoltage", ctypes.c_float),
        ("beep", ctypes.c_uint8),
        ("osd", ctypes.c_uint8 * (16 * 30)),
    ]


# ---------------------------------------------------------------------------
# Library loading & simulation helpers
# ---------------------------------------------------------------------------


def default_repo_root() -> pathlib.Path:
    # tools/replicator/test_rotor_aero.py -> repo root is 2 parents up
    return pathlib.Path(__file__).resolve().parents[2]


def load_simitl(lib_path: pathlib.Path) -> ctypes.CDLL:
    if not lib_path.exists():
        raise FileNotFoundError(
            f"SimITL library not found at {lib_path}. Build first via WSL ./build.sh."
        )
    if platform.system() == "Windows":
        os.add_dll_directory(str(lib_path.parent))
        for extra in (r"C:\msys64\mingw64\bin", r"C:\msys64\ucrt64\bin"):
            if os.path.isdir(extra):
                os.add_dll_directory(extra)

    lib = ctypes.CDLL(str(lib_path))
    lib.simitl_init.argtypes = [ctypes.POINTER(StateInit)]
    lib.simitl_reinit_physics.argtypes = [ctypes.POINTER(StateInit)]
    lib.simitl_update.argtypes = [ctypes.POINTER(StateInput)]
    lib.simitl_get_state.restype = StateOutput
    lib.simitl_command.argtypes = [ctypes.c_int32]
    return lib


def make_5inch_init(eeprom_path: bytes) -> StateInit:
    """Representative 5" 6S freestyle/racer quad (620 g AUW, 5.1x3.7x3 props)."""
    s = StateInit()
    for i in range(4):
        s.motorKV[i] = 1950.0
        s.motorR[i] = 0.085
        s.motorI0[i] = 0.85
    s.motorRth = 0.25
    s.motorCth = 30.0
    s.motorMaxT = 128.0
    s.propBladeCount = 3
    s.propDiameter = 5.1
    s.propMaxRpm = 34900.0
    s.propAFactor = 1.98e-8
    s.propTorqueFactor = 0.0085
    s.propInertia = 3.8e-6
    s.propThrustFactor = Vec3F(-0.003321, -0.2485, 27.661)
    s.propHarmonic1Amp = 0.1
    s.propHarmonic2Amp = 0.3
    s.frameDragArea = Vec3F(0.012, 0.028, 0.012)
    s.frameDragConstant = 1.15
    s.quadMass = 0.620
    s.quadInvInertia = Vec3F(450.0, 300.0, 450.0)
    s.batInternalR = 0.018
    s.quadBatCellCount = 6
    s.quadBatCapacityCharged = 1300.0
    s.quadBatCapacity = 1300.0
    # Betaflight Quad-X motor positions in meters: M0=RR, M1=FR, M2=RL, M3=FL
    s.quadMotorPos[0] = Vec3F(0.0672, 0.005, -0.0672)
    s.quadMotorPos[1] = Vec3F(0.0672, 0.005, 0.0672)
    s.quadMotorPos[2] = Vec3F(-0.0672, 0.005, -0.0672)
    s.quadMotorPos[3] = Vec3F(-0.0672, 0.005, 0.0672)
    s.quadMotorDir[0] = -1.0
    s.quadMotorDir[1] = 1.0
    s.quadMotorDir[2] = 1.0
    s.quadMotorDir[3] = -1.0
    s.minPropWashSpeed = 1.0
    s.maxPropWashSpeed = 14.0
    s.propWashAngleOfAttack = 0.5
    s.propWashFactor = 0.5
    s.ambientTemp = 25.0
    for i, b in enumerate(eeprom_path[:511]):
        s.eepromName[i] = b
    return s


def make_input(dt: float = 0.001) -> StateInput:
    """Create a 1 kHz step input packet (matches simitl-playback step cadence)."""
    inp = StateInput()
    inp.delta = dt
    inp.rcData[0] = 0.0   # roll centered
    inp.rcData[1] = 0.0   # pitch centered
    inp.rcData[2] = -1.0  # throttle low
    inp.rcData[3] = 0.0   # yaw centered
    inp.rcData[4] = -1.0  # AUX1 disarmed
    inp.rcData[5] = -1.0
    inp.rcData[6] = -1.0
    inp.rcData[7] = -1.0
    inp.rotation[0] = Vec3F(1.0, 0.0, 0.0)
    inp.rotation[1] = Vec3F(0.0, 1.0, 0.0)
    inp.rotation[2] = Vec3F(0.0, 0.0, 1.0)
    inp.vbat = 25.2
    inp.contact = 0
    inp.openLoop = 0
    return inp


def quat_to_mat3(q: Vec4F) -> tuple[Vec3F, Vec3F, Vec3F]:
    x, y, z, w = q.x, q.y, q.z, q.w
    return (
        Vec3F(1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
        Vec3F(2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
        Vec3F(2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)),
    )


def step_free(lib: ctypes.CDLL, inp: StateInput, n_steps: int) -> StateOutput:
    """Advance n_steps in free flight (contact=0), feeding orientation back each step."""
    inp.contact = 0
    out = None
    for _ in range(n_steps):
        lib.simitl_update(ctypes.byref(inp))
        out = lib.simitl_get_state()
        m = quat_to_mat3(out.orientation)
        inp.rotation[0], inp.rotation[1], inp.rotation[2] = m[0], m[1], m[2]
    assert out is not None
    return out


def hold_state(
    lib: ctypes.CDLL,
    inp: StateInput,
    vx: float,
    vy: float,
    vz: float,
    n_steps: int,
) -> StateOutput:
    """Use contact=1 velocity/attitude blending to establish a clean test initial condition."""
    inp.contact = 1
    inp.linearVelocity = Vec3F(vx, vy, vz)
    inp.angularVelocity = Vec3F(0.0, 0.0, 0.0)
    inp.rotation[0] = Vec3F(1.0, 0.0, 0.0)
    inp.rotation[1] = Vec3F(0.0, 1.0, 0.0)
    inp.rotation[2] = Vec3F(0.0, 0.0, 1.0)
    for _ in range(n_steps):
        lib.simitl_update(ctypes.byref(inp))
    return lib.simitl_get_state()


# ---------------------------------------------------------------------------
# Test suite
# ---------------------------------------------------------------------------


def run_tests(lib: ctypes.CDLL, eeprom_src: pathlib.Path) -> bool:
    failures: list[str] = []

    def check(cond: bool, msg: str) -> None:
        status = "PASS" if cond else "FAIL"
        print(f"  [{status}] {msg}")
        if not cond:
            failures.append(msg)

    # Betaflight SITL keeps the EEPROM file handle open until process exit on Windows,
    # so ignore_cleanup_errors=True avoids a WinError 32 on temp-dir teardown.
    with tempfile.TemporaryDirectory(prefix="simitl_aero_test_", ignore_cleanup_errors=True) as tmpdir:
        eeprom_copy = pathlib.Path(tmpdir) / "test_eeprom.bin"
        shutil.copyfile(eeprom_src, eeprom_copy)

        init = make_5inch_init(str(eeprom_copy).encode("ascii"))
        lib.simitl_init(ctypes.byref(init))

        inp = make_input(dt=0.001)
        # Allow Betaflight SITL 8.0 s of sim time to boot and calibrate gyro
        hold_state(lib, inp, 0.0, 0.0, 0.0, 8000)

        # Arm via AUX1 = +1.0 with throttle low
        inp.rcData[4] = 1.0
        inp.rcData[2] = -1.0
        out_arm = step_free(lib, inp, 200)
        arm_rpm = sum(out_arm.motorRpm[i] for i in range(4)) / 4.0
        print(f"Armed check: avgRPM={arm_rpm:.0f}, Vbat={out_arm.batteryVoltage:.2f}V")
        check(arm_rpm > 1000.0, f"Betaflight armed and idling (avgRPM={arm_rpm:.0f} > 1000)")

        # ------------------------------------------------------------------
        # TEST 1: Horizontal Prop Drag (H-Force) — 20 m/s Lateral Slide (+X)
        # Expected for 5.1" 620 g quad (Glauert C_H = 0.05, frame drag alone ~3.5 N):
        #   Idle (~2k RPM):    F_lat ~ 3.3-4.1 N  (preserves freestyle float)
        #   Mid  (~17.7k RPM): F_lat ~ 4.0-4.8 N  (> 1.12x idle)
        #   High (~24.8k RPM): F_lat ~ 4.4-5.5 N  (> 1.08x mid)
        # ------------------------------------------------------------------
        print("\n=== TEST 1: Horizontal Prop Drag (H-Force) in 20 m/s Lateral Slide ===")
        f_lat_by_thr: dict[str, float] = {}
        for label, thr in [("idle", -1.0), ("mid", 0.0), ("high", 0.5)]:
            inp.rcData[4] = 1.0
            inp.rcData[2] = thr
            out0 = hold_state(lib, inp, 20.0, 0.0, 0.0, 200)
            vx0 = out0.linearVelocity.x
            avg_rpm = sum(out0.motorRpm[i] for i in range(4)) / 4.0

            # 50 ms free window: short enough that attitude stays nearly level
            out1 = step_free(lib, inp, 50)
            vx1 = out1.linearVelocity.x
            ax = (vx0 - vx1) / 0.050
            f_lat = init.quadMass * ax
            f_lat_by_thr[label] = f_lat
            print(
                f"  {label:5s} (thr={thr:+.1f}) | avgRPM={avg_rpm:7.0f} | "
                f"vx: {vx0:5.2f} -> {vx1:5.2f} m/s | decel={ax:5.2f} m/s^2 | F_lat={f_lat:5.2f} N"
            )

        check(
            3.2 <= f_lat_by_thr["idle"] <= 4.1,
            f"Idle lateral drag preserves float (F_lat={f_lat_by_thr['idle']:.2f} N in [3.2, 4.1])",
        )
        check(
            f_lat_by_thr["mid"] > f_lat_by_thr["idle"] * 1.12,
            f"Mid-throttle H-force > 1.12x idle ({f_lat_by_thr['mid']:.2f} N vs {f_lat_by_thr['idle']:.2f} N)",
        )
        check(
            f_lat_by_thr["high"] > f_lat_by_thr["mid"] * 1.08,
            f"High-throttle H-force scales above mid ({f_lat_by_thr['high']:.2f} N vs {f_lat_by_thr['mid']:.2f} N)",
        )

        # ------------------------------------------------------------------
        # TEST 2: Negative-Inflow Windmill Drag — -15 m/s Vertical Drop
        # Expected for 5.1" 620 g quad (frame bottom drag alone = 4.44 N, cdDisk = 0.03..0.15):
        #   Disarmed (0 RPM):      F_drag ~ 4.5-5.1 N (frame + light stopped blade planform)
        #   Armed Idle (~2k RPM):  F_drag ~ 4.9-5.6 N (+0.4-0.6 N windmill-brake drag)
        #   Armed Low (~9.5k RPM): F_drag ~ 5.1-5.8 N (approaching windmill-brake plateau)
        # ------------------------------------------------------------------
        print("\n=== TEST 2: Negative-Inflow Windmill Drag in -15 m/s Vertical Drop ===")
        f_drag_by_state: dict[str, float] = {}
        for label, arm, thr in [
            ("disarmed", -1.0, -1.0),
            ("idle", 1.0, -1.0),
            ("low", 1.0, -0.5),
        ]:
            inp.rcData[4] = arm
            inp.rcData[2] = thr
            out0 = hold_state(lib, inp, 0.0, -15.0, 0.0, 250)
            vy0 = out0.linearVelocity.y
            avg_rpm = sum(out0.motorRpm[i] for i in range(4)) / 4.0

            # Average prop thrust across the free window to avoid single-sample propwash noise bias,
            # and normalize drag to -15 m/s because low-throttle lift slows descent during the window.
            inp.contact = 0
            thrust_sum = 0.0
            out1 = out0
            for _ in range(50):
                lib.simitl_update(ctypes.byref(inp))
                out1 = lib.simitl_get_state()
                thrust_sum += sum(out1.thrust[i] for i in range(4))
            avg_thrust = thrust_sum / 50.0
            vy1 = out1.linearVelocity.y
            ay = (vy1 - vy0) / 0.050
            f_up_total = init.quadMass * (ay + 9.81)
            v_avg = max(abs(0.5 * (vy0 + vy1)), 1.0)
            f_drag_only = (f_up_total - avg_thrust) * ((15.0 / v_avg) ** 2)
            f_drag_by_state[label] = f_drag_only
            print(
                f"  {label:8s} | avgRPM={avg_rpm:6.0f} | vy: {vy0:6.2f} -> {vy1:6.2f} | "
                f"propThrust={avg_thrust:5.2f} N | F_drag@15m/s={f_drag_only:5.2f} N"
            )

        check(
            4.4 <= f_drag_by_state["disarmed"] <= 5.2,
            f"Stopped-prop drop drag in [4.4, 5.2] N (got {f_drag_by_state['disarmed']:.2f} N)",
        )
        check(
            f_drag_by_state["idle"] > f_drag_by_state["disarmed"] + 0.3,
            f"Armed idle windmill brake adds > 0.3 N over stopped ({f_drag_by_state['idle']:.2f} vs {f_drag_by_state['disarmed']:.2f} N)",
        )
        check(
            f_drag_by_state["low"] > f_drag_by_state["idle"],
            f"Higher-RPM windmill drag increases further ({f_drag_by_state['low']:.2f} > {f_drag_by_state['idle']:.2f} N)",
        )

        # ------------------------------------------------------------------
        # TEST 3: Rear-Motor Wake Obscuration — 20 m/s Forward Slide (+Z)
        # Expected under Betaflight closed-loop PID attitude hold:
        #   Rear motors (M0, M2) spin ~8-13% faster than Front motors (M1, M3)
        #   (+1,400 to +2,100 RPM split at mid throttle).
        # ------------------------------------------------------------------
        print("\n=== TEST 3: Rear-Motor Wake Obscuration in 20 m/s Forward Slide (+Z) ===")
        inp.rcData[4] = 1.0
        inp.rcData[2] = 0.0  # mid throttle (~18k RPM)
        hold_state(lib, inp, 0.0, 0.0, 20.0, 250)
        out_pid = step_free(lib, inp, 150)

        front_rpm = 0.5 * (out_pid.motorRpm[1] + out_pid.motorRpm[3])
        rear_rpm = 0.5 * (out_pid.motorRpm[0] + out_pid.motorRpm[2])
        split_rpm = rear_rpm - front_rpm
        split_pct = (rear_rpm / max(front_rpm, 1.0) - 1.0) * 100.0
        print(f"  Front motors (M1,M3): {front_rpm:7.0f} RPM")
        print(f"  Rear  motors (M0,M2): {rear_rpm:7.0f} RPM")
        print(f"  Rear - Front RPM split: {split_rpm:+.0f} RPM ({split_pct:+.2f}%)")

        check(
            5.0 <= split_pct <= 16.0,
            f"Closed-loop rear-vs-front RPM split in [+5%, +16%] (got {split_pct:+.2f}%)",
        )

        # ------------------------------------------------------------------
        # TEST 4: Smooth Quadratic (L2^2) 3D Diagonal Frame Drag (No L1 Bulge)
        # Disarmed at 20 m/s along (+1, +1, +1)/sqrt(3): signedInflow > 0 so
        # windmill drag = 0 and H-force = 0 (0 RPM).
        # L2^2 area = (Ax + Ay + Az)/3 = (0.012 + 0.026 + 0.012)/3 = 0.01667 m^2
        # => expected F_drag = 0.5 * 1.225 * 400 * 1.2 * 0.01667 = 4.90 N
        # (old L1 brick gave 0.577 * 0.050 -> 8.49 N, +73% higher!).
        # ------------------------------------------------------------------
        print("\n=== TEST 4: 3D Diagonal Frame Drag (L2^2 Smooth Projection, Disarmed) ===")
        inp.rcData[4] = -1.0  # disarmed (0 RPM -> pure frame drag)
        inp.rcData[2] = -1.0
        v_comp = 20.0 / math.sqrt(3.0)
        out_d0 = hold_state(lib, inp, v_comp, v_comp, v_comp, 250)
        vx0, vy0, vz0 = out_d0.linearVelocity.x, out_d0.linearVelocity.y, out_d0.linearVelocity.z
        out_d1 = step_free(lib, inp, 20)
        ax_d = (out_d1.linearVelocity.x - vx0) / 0.020
        ay_d = (out_d1.linearVelocity.y - vy0) / 0.020 + 9.81
        az_d = (out_d1.linearVelocity.z - vz0) / 0.020
        f_diag = init.quadMass * math.sqrt(ax_d * ax_d + ay_d * ay_d + az_d * az_d)
        v_mag = math.sqrt(vx0 * vx0 + vy0 * vy0 + vz0 * vz0)
        area_l2 = (init.frameDragArea.x + init.frameDragArea.y + init.frameDragArea.z) / 3.0
        f_diag_expected = 0.5 * 1.225 * v_mag * v_mag * init.frameDragConstant * area_l2
        print(f"  3D diag (v={v_mag:.2f} m/s): measured F_drag={f_diag:.2f} N, expected L2^2={f_diag_expected:.2f} N")
        check(
            abs(f_diag - f_diag_expected) < 0.45,
            f"3D diagonal drag matches smooth L2^2 without L1 bulge ({f_diag:.2f} N vs {f_diag_expected:.2f} N)",
        )

        # ------------------------------------------------------------------
        # TEST 5: 8 kHz Real-Time Performance Benchmark (80,000 steps = 10 s)
        # Expected: > 15x real-time (typically 35-50x, ~2.5-3.5 us/step)
        # ------------------------------------------------------------------
        print("\n=== TEST 5: Performance Benchmark (80,000 8kHz steps = 10s sim) ===")
        inp.rcData[4] = 1.0
        inp.rcData[2] = 0.0
        inp.delta = 0.010  # 80 physics steps per update call
        inp.contact = 0
        t0 = time.perf_counter()
        for _ in range(1000):
            lib.simitl_update(ctypes.byref(inp))
        elapsed = time.perf_counter() - t0
        rt_factor = 10.0 / max(elapsed, 1e-9)
        us_per_step = (elapsed / 80000.0) * 1e6
        print(f"  10.0 s of 8 kHz sim in {elapsed*1000:.1f} ms ({rt_factor:.1f}x real-time, {us_per_step:.2f} us/step)")
        check(rt_factor > 15.0, f"Throughput > 15x real-time (got {rt_factor:.1f}x)")

    print("\n" + ("ALL CHECKS PASSED" if not failures else f"FAILED ({len(failures)} check(s))"))
    return len(failures) == 0


def main() -> None:
    repo = default_repo_root()
    is_win = platform.system() == "Windows"
    default_lib = (
        repo / "build" / "win" / "install" / "bin" / "libSimITL.dll"
        if is_win
        else repo / "build" / "linux" / "install" / "lib" / "simitl" / "libSimITL.so"
    )
    default_eeprom = repo / "tools" / "config" / "quad" / "vtx-slayer-one-4.bin"

    parser = argparse.ArgumentParser(description="Verify SimITL rotor aerodynamics & 8 kHz throughput.")
    parser.add_argument("--lib", type=pathlib.Path, default=default_lib, help="Path to libSimITL.dll / libSimITL.so")
    parser.add_argument("--eeprom", type=pathlib.Path, default=default_eeprom, help="Seed Betaflight EEPROM .bin")
    args = parser.parse_args()

    lib = load_simitl(args.lib)
    ok = run_tests(lib, args.eeprom)
    sys.stdout.flush()
    exit_code = 0 if ok else 1
    # SimITL spawns a joinable wsUpdateThread on a static singleton without joining/detaching
    # in ~Sim(). On Windows, even os._exit() runs DLL_PROCESS_DETACH and triggers std::terminate(),
    # so terminate the process directly with our test exit code.
    if platform.system() == "Windows":
        k32 = ctypes.windll.kernel32
        k32.GetCurrentProcess.restype = ctypes.c_void_p
        k32.TerminateProcess.argtypes = [ctypes.c_void_p, ctypes.c_uint]
        k32.TerminateProcess(k32.GetCurrentProcess(), exit_code)
    os._exit(exit_code)


if __name__ == "__main__":
    main()
