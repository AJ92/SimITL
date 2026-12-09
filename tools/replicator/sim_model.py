"""Exact Python digital twin of SimITL::Physics motor/propeller dynamics.

Mirrors D:/Code/kwad/simflight/src/sim/physics.cpp so nonlinear least-squares
parameter fitting runs in milliseconds with zero drift from the C++ engine.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from typing import Tuple
import numpy as np


@dataclass
class MotorPropParams:
    motor_kv: float
    motor_r: float
    motor_i0: float
    prop_max_rpm: float
    prop_a_factor: float
    prop_thrust_z: float
    prop_torque_factor: float
    prop_inertia: float


def prop_thrust_static(rpm: np.ndarray | float, max_rpm: float, a_factor: float, thrust_z: float):
    """Exact mirror of Physics::propThrust(rpm, vel=0) for rpm >= 0."""
    max_rpm = max(max_rpm, 0.01)
    prop_f = max(0.0, thrust_z)
    b = (prop_f - a_factor * max_rpm * max_rpm) / max_rpm
    return b * rpm + a_factor * rpm * rpm


def simulate_motor_trace(
    time_s: np.ndarray,
    throttle: np.ndarray,
    vbat_v: np.ndarray,
    params: MotorPropParams,
    open_loop: bool = True,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Simulate a single motor+propeller driven by throttle(t) and vbat(t).

    Returns:
        rpm: mechanical RPM array
        thrust_n: thrust in Newtons array
        ibat_a: DC battery current (= |phase_current| * duty) array
        iphase_a: motor phase current array
    """
    n = len(time_s)
    rpm_out = np.empty(n, dtype=np.float64)
    thrust_out = np.empty(n, dtype=np.float64)
    ibat_out = np.empty(n, dtype=np.float64)
    iphase_out = np.empty(n, dtype=np.float64)

    kv = max(params.motor_kv, 0.0001)
    r = max(params.motor_r, 0.0001)
    i0 = params.motor_i0
    nm_per_a = 8.3 / kv
    inv_nm_per_a = kv / 8.3
    friction_torque = i0 * nm_per_a

    max_rpm = max(params.prop_max_rpm, 0.01)
    prop_a = params.prop_a_factor
    prop_f = max(0.0, params.prop_thrust_z)
    prop_b = (prop_f - prop_a * max_rpm * max_rpm) / max_rpm
    torque_factor = params.prop_torque_factor
    inv_inertia = 1.0 / max(params.prop_inertia, 1e-8)
    rad_to_rpm = 60.0 / (2.0 * math.pi)

    lpf_hz = 500.0 if open_loop else 1000.0
    two_pi_fc = 2.0 * math.pi * lpf_hz
    esc_delay_s = 0.0003

    rpm = 0.0
    pwm_lpf = 0.0
    pwm_history: deque[float] = deque()

    # Precompute dt array
    dts = np.empty(n, dtype=np.float64)
    dts[0] = 0.001
    if n > 1:
        diff = np.diff(time_s)
        diff = np.where((diff <= 0.0) | (diff > 0.05), 0.001, diff)
        dts[1:] = diff

    u_arr = throttle
    v_arr = vbat_v

    for i in range(n):
        dt = float(dts[i])
        u = float(u_arr[i])
        vb = float(v_arr[i])
        if vb < 1.0:
            vb = 1.0

        if open_loop:
            u_in = u
        else:
            pwm_history.append(u)
            delay_samples = int(esc_delay_s / max(dt, 1e-6))
            if delay_samples < 1:
                delay_samples = 1
            u_in = u
            while len(pwm_history) > delay_samples:
                u_in = pwm_history.popleft()

        epow = 1.0 - math.exp(-dt * two_pi_fc)
        pwm_lpf += (u_in - pwm_lpf) * epow
        volts = pwm_lpf * vb

        back_emf = rpm / kv
        elec_current = (volts - back_emf) / r
        m_torque = elec_current * nm_per_a

        if rpm > 1.0:
            m_torque -= friction_torque
        elif rpm < -1.0:
            m_torque += friction_torque
        else:
            if m_torque > friction_torque:
                m_torque -= friction_torque
            elif m_torque < -friction_torque:
                m_torque += friction_torque
            else:
                m_torque = 0.0

        phase_current = m_torque * inv_nm_per_a

        abs_rpm = abs(rpm)
        thrust = prop_b * abs_rpm + prop_a * abs_rpm * abs_rpm
        if rpm < 0.0:
            thrust = -thrust * 0.61
        p_torque = thrust * torque_factor
        net_torque = m_torque - p_torque

        drpm = (net_torque * inv_inertia) * dt * rad_to_rpm
        no_load_err = volts * kv - rpm
        if drpm > 0.0 and no_load_err > 0.0 and drpm > no_load_err:
            drpm = no_load_err
        elif drpm < 0.0 and no_load_err < 0.0 and drpm < no_load_err:
            drpm = no_load_err
        if volts == 0.0:
            if rpm > 0.0 and rpm + drpm < 0.0:
                drpm = -rpm
            elif rpm < 0.0 and rpm + drpm > 0.0:
                drpm = -rpm
        rpm += drpm

        # Post-step thrust matches physics.cpp stateOutput.thrust
        abs_rpm2 = abs(rpm)
        thrust_post = prop_b * abs_rpm2 + prop_a * abs_rpm2 * abs_rpm2
        if rpm < 0.0:
            thrust_post = -thrust_post * 0.61

        duty = 0.0 if u < 0.0 else (1.0 if u > 1.0 else u)
        rpm_out[i] = rpm
        thrust_out[i] = thrust_post
        iphase_out[i] = phase_current
        ibat_out[i] = abs(phase_current) * duty

    return rpm_out, thrust_out, ibat_out, iphase_out
