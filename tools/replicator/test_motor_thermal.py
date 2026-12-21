#!/usr/bin/env python3
"""Regression tests for temperature-dependent copper resistance and Km eddy core loss.

Loads the compiled SimITL shared library via ctypes and verifies:
1. Cold calibration parity between C++ Physics and Python sim_model at 20 C.
2. Hot copper resistance fade at 90 C reduces full-throttle thrust.
3. Hot copper resistance increases circuit resistance and reduces steady current.
4. Km-scaled eddy core loss opposes high-RPM rotation when motorI0 is zero.
5. CommandType::Repair resets motor temperature and restores cold thrust.

Each test function contains one assertion and runs independently.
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

import numpy as np

from config_io import load_quad_bundle
from quad_dashboard import bundle_to_state_init, find_seed_eeprom, find_simitl_lib
from sim_model import MotorPropParams, eddy_core_loss_torque, simulate_motor_trace
from test_rotor_aero import StateInit, StateInput, StateOutput, default_repo_root, load_simitl, make_input

COMMAND_REPAIR = 2
TORQUE_CONST_NUM = 8.3


def _make_4inch_init(repo: pathlib.Path, eeprom_bytes: bytes, ambient_c: float, cth_override: float | None = None) -> StateInit:
    quad_path = repo / "tools" / "config" / "quad" / "vtx-slayer-one-4.json"
    bundle = load_quad_bundle(quad_path)
    init = bundle_to_state_init(bundle, eeprom_bytes, apply_variance=False)
    init.ambientTemp = ambient_c
    if cth_override is not None:
        init.motorCth = cth_override
    return init


def _step_open_loop(lib: ctypes.CDLL, init: StateInit, throttle: float, steps: int, reinit: bool = True) -> StateOutput:
    if reinit:
        lib.simitl_reinit_physics(ctypes.byref(init))
    inp = make_input(dt=0.001)
    inp.openLoop = 1
    inp.contact = 0
    for i in range(4):
        inp.motorPwm[i] = throttle
    for _ in range(steps):
        lib.simitl_update(ctypes.byref(inp))
    return lib.simitl_get_state()


def test_cold_calibration_parity(lib: ctypes.CDLL, repo: pathlib.Path, eeprom_bytes: bytes) -> None:
    """Verify C++ steady RPM matches Python sim_model at 20 C reference temperature."""
    init = _make_4inch_init(repo, eeprom_bytes, ambient_c=20.0, cth_override=1.0e6)
    init.batInternalR = 0.0
    out = _step_open_loop(lib, init, throttle=1.0, steps=600)

    params = MotorPropParams(
        motor_kv=init.motorKV[0],
        motor_r=init.motorR[0],
        motor_i0=init.motorI0[0],
        prop_max_rpm=init.propMaxRpm,
        prop_a_factor=init.propAFactor,
        prop_thrust_z=init.propThrustFactor.z,
        prop_torque_factor=init.propTorqueFactor,
        prop_inertia=init.propInertia,
    )
    t = np.arange(0, 600, dtype=np.float64) * 0.001
    rpm_py, _, _, _ = simulate_motor_trace(
        t,
        np.ones_like(t),
        np.full_like(t, out.batteryVoltage),
        params,
        open_loop=True,
    )
    rel_err = abs(out.motorRpm[0] - float(rpm_py[-1])) / max(float(rpm_py[-1]), 1.0)
    assert rel_err < 0.005, f"Cold 20 C RPM mismatch: cpp={out.motorRpm[0]:.1f}, py={rpm_py[-1]:.1f}"


def test_hot_copper_reduces_full_throttle_thrust(lib: ctypes.CDLL, repo: pathlib.Path, eeprom_bytes: bytes) -> None:
    """Verify 90 C copper heating produces realistic thrust fade relative to 20 C."""
    init_cold = _make_4inch_init(repo, eeprom_bytes, ambient_c=20.0, cth_override=1.0e6)
    init_hot = _make_4inch_init(repo, eeprom_bytes, ambient_c=90.0, cth_override=1.0e6)
    out_cold = _step_open_loop(lib, init_cold, throttle=1.0, steps=500)
    out_hot = _step_open_loop(lib, init_hot, throttle=1.0, steps=500)

    fade_pct = (1.0 - out_hot.thrust[0] / out_cold.thrust[0]) * 100.0
    assert 4.0 <= fade_pct <= 12.0, f"Expected 4-12% hot thrust fade, got {fade_pct:.2f}%"


def test_hot_copper_reduces_phase_current(lib: ctypes.CDLL, repo: pathlib.Path, eeprom_bytes: bytes) -> None:
    """Verify higher hot copper resistance lowers full-throttle phase current."""
    init_cold = _make_4inch_init(repo, eeprom_bytes, ambient_c=20.0, cth_override=1.0e6)
    init_hot = _make_4inch_init(repo, eeprom_bytes, ambient_c=90.0, cth_override=1.0e6)
    out_cold = _step_open_loop(lib, init_cold, throttle=1.0, steps=500)
    out_hot = _step_open_loop(lib, init_hot, throttle=1.0, steps=500)

    assert out_hot.motorCurrent[0] < out_cold.motorCurrent[0] * 0.96, (
        f"Expected hot current drop: cold={out_cold.motorCurrent[0]:.2f} A, hot={out_hot.motorCurrent[0]:.2f} A"
    )


def test_eddy_core_loss_opposes_high_rpm_spin(lib: ctypes.CDLL, repo: pathlib.Path, eeprom_bytes: bytes) -> None:
    """Verify eddy core loss matches expected Km torque deficit when motorI0 is zero."""
    init = _make_4inch_init(repo, eeprom_bytes, ambient_c=20.0, cth_override=1.0e6)
    for i in range(4):
        init.motorI0[i] = 0.0
    out = _step_open_loop(lib, init, throttle=1.0, steps=500)

    raw_elec_torque = out.motorCurrent[0] * (TORQUE_CONST_NUM / init.motorKV[0])
    observed_loss_torque = raw_elec_torque - out.motorTorque[0]
    expected_eddy = float(eddy_core_loss_torque(init.motorKV[0], init.motorR[0], out.motorRpm[0]))
    rel_err = abs(observed_loss_torque - expected_eddy) / max(expected_eddy, 1e-6)
    assert rel_err < 0.02, (
        f"Eddy loss torque mismatch: observed={observed_loss_torque:.6f} Nm, expected={expected_eddy:.6f} Nm"
    )


def test_esc_low_throttle_boost_parity(lib: ctypes.CDLL, repo: pathlib.Path, eeprom_bytes: bytes) -> None:
    """Verify low-throttle ESC voltage boost in C++ matches Python sim_model at 15% throttle."""
    init = _make_4inch_init(repo, eeprom_bytes, ambient_c=20.0, cth_override=1.0e6)
    init.batInternalR = 0.0
    out = _step_open_loop(lib, init, throttle=0.15, steps=600)

    params = MotorPropParams(
        motor_kv=init.motorKV[0],
        motor_r=init.motorR[0],
        motor_i0=init.motorI0[0],
        prop_max_rpm=init.propMaxRpm,
        prop_a_factor=init.propAFactor,
        prop_thrust_z=init.propThrustFactor.z,
        prop_torque_factor=init.propTorqueFactor,
        prop_inertia=init.propInertia,
    )
    t = np.arange(0, 600, dtype=np.float64) * 0.001
    rpm_py, _, _, _ = simulate_motor_trace(
        t,
        np.full_like(t, 0.15),
        np.full_like(t, out.batteryVoltage),
        params,
        open_loop=True,
    )
    linear_no_load_rpm = 0.15 * out.batteryVoltage * init.motorKV[0]
    rel_err = abs(out.motorRpm[0] - float(rpm_py[-1])) / max(float(rpm_py[-1]), 1.0)
    assert rel_err < 0.005 and out.motorRpm[0] > linear_no_load_rpm * 0.98, (
        f"Low-throttle ESC boost mismatch: cpp={out.motorRpm[0]:.1f}, py={rpm_py[-1]:.1f}, "
        f"linear_noload={linear_no_load_rpm:.1f}"
    )


def test_repair_restores_cold_temperature_and_thrust(lib: ctypes.CDLL, repo: pathlib.Path, eeprom_bytes: bytes) -> None:
    """Verify CommandType::Repair cools heated motors and restores cold thrust."""
    init = _make_4inch_init(repo, eeprom_bytes, ambient_c=20.0)
    out_cold = _step_open_loop(lib, init, throttle=1.0, steps=400, reinit=True)
    out_heated = _step_open_loop(lib, init, throttle=1.0, steps=4000, reinit=False)

    lib.simitl_command(COMMAND_REPAIR)
    out_repaired = _step_open_loop(lib, init, throttle=1.0, steps=400, reinit=False)

    assert out_heated.motorT[0] > 45.0 and out_repaired.thrust[0] > out_heated.thrust[0] and (
        abs(out_repaired.thrust[0] - out_cold.thrust[0]) / out_cold.thrust[0] < 0.02
    ), (
        f"Repair failed to restore cold performance: cold={out_cold.thrust[0]:.2f} N, "
        f"heated={out_heated.thrust[0]:.2f} N ({out_heated.motorT[0]:.1f} C), "
        f"repaired={out_repaired.thrust[0]:.2f} N ({out_repaired.motorT[0]:.1f} C)"
    )


def main() -> int:
    parser = argparse.ArgumentParser(description="Run SimITL motor thermal and core-loss regression tests.")
    parser.add_argument("--lib", type=pathlib.Path, default=None, help="Path to libSimITL shared library.")
    args = parser.parse_args()

    repo = default_repo_root()
    lib_path = find_simitl_lib(repo, args.lib)
    seed_eeprom = find_seed_eeprom(repo, repo / "tools" / "config", None)
    lib = load_simitl(lib_path)

    tests = [
        test_cold_calibration_parity,
        test_hot_copper_reduces_full_throttle_thrust,
        test_hot_copper_reduces_phase_current,
        test_eddy_core_loss_opposes_high_rpm_spin,
        test_esc_low_throttle_boost_parity,
        test_repair_restores_cold_temperature_and_thrust,
    ]

    with tempfile.TemporaryDirectory(prefix="simitl_thermal_test_", ignore_cleanup_errors=True) as tmp:
        tmp_eeprom = pathlib.Path(tmp) / "eeprom.bin"
        shutil.copy2(seed_eeprom, tmp_eeprom)
        eeprom_bytes = str(tmp_eeprom).encode("utf-8")

        boot_init = _make_4inch_init(repo, eeprom_bytes, ambient_c=20.0)
        lib.simitl_init(ctypes.byref(boot_init))

        for test_fn in tests:
            test_fn(lib, repo, eeprom_bytes)
            print(f"[PASS] {test_fn.__name__}")

    print(f"All {len(tests)} motor thermal and core-loss tests passed.")
    sys.stdout.flush()
    if platform.system() == "Windows":
        k32 = ctypes.windll.kernel32
        k32.GetCurrentProcess.restype = ctypes.c_void_p
        k32.TerminateProcess.argtypes = [ctypes.c_void_p, ctypes.c_uint]
        k32.TerminateProcess(k32.GetCurrentProcess(), 0)
    os._exit(0)


if __name__ == "__main__":
    sys.exit(main())
