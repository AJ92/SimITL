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

K_TORQUE_CONST_NUM = 8.3
K_RPM_TO_RAD_S = 2.0 * math.pi / 60.0
K_ESC_WIRE_OVERHEAD_OHM = 0.050
K_MIN_STATOR_FRACTION = 0.45
K_PHASE_COPPER_HEAT_FACTOR = 0.58
K_COPPER_TEMP_COEFF_PER_C = 0.00393
K_CALIBRATION_TEMP_C = 20.0
K_MIN_COPPER_SCALE = 0.5
K_EDDY_WATTS_PER_KM_AT_REF = 700.0
K_EDDY_REF_OMEGA = 30000.0 * K_RPM_TO_RAD_S
K_INV_EDDY_REF_OMEGA_SQ = 1.0 / (K_EDDY_REF_OMEGA * K_EDDY_REF_OMEGA)
K_ESC_LOW_THROTTLE_BOOST_SCALE = 0.00037
K_MIN_ESC_DUTY_BOOST = 0.020
K_MAX_ESC_DUTY_BOOST = 0.100


def motor_constant_km(motor_kv: float, motor_r: float) -> float:
    """Compute motor constant Km = Kt / sqrt(cold_stator_R) matching Physics::initMotorElectricalParams."""
    kv = max(float(motor_kv), 0.0001)
    r_total = max(float(motor_r), 0.0001)
    cold_stator = max(r_total * K_MIN_STATOR_FRACTION, r_total - K_ESC_WIRE_OVERHEAD_OHM)
    return (K_TORQUE_CONST_NUM / kv) / math.sqrt(cold_stator)


def esc_duty_boost_coeff(motor_kv: float, motor_r: float) -> float:
    """Derive low-throttle discontinuous conduction mode boost constant c = clamp(0.00037 / Km, 0.020, 0.100)."""
    km = max(motor_constant_km(motor_kv, motor_r), 0.0001)
    c = K_ESC_LOW_THROTTLE_BOOST_SCALE / km
    return K_MIN_ESC_DUTY_BOOST if c < K_MIN_ESC_DUTY_BOOST else (K_MAX_ESC_DUTY_BOOST if c > K_MAX_ESC_DUTY_BOOST else c)


def esc_effective_duty(motor_kv: float, motor_r: float, pwm: np.ndarray | float):
    """Mirror Physics::escEffectiveDuty for low-throttle discontinuous conduction mode voltage boost."""
    c = esc_duty_boost_coeff(motor_kv, motor_r)
    if isinstance(pwm, np.ndarray):
        sign = np.where(pwm < 0.0, -1.0, 1.0)
        duty = np.clip(np.abs(pwm), 0.0, 1.0)
        eff = np.clip(duty + c * np.sqrt(duty) * (1.0 - duty), 0.0, 1.0)
        return sign * eff
    sign = -1.0 if pwm < 0.0 else 1.0
    duty = min(1.0, max(0.0, abs(float(pwm))))
    eff = min(1.0, max(0.0, duty + c * math.sqrt(duty) * (1.0 - duty)))
    return sign * eff


def eddy_core_loss_torque(motor_kv: float, motor_r: float, rpm: np.ndarray | float):
    """Mirror Physics::eddyCoreLossTorque using motor constant Km derived from KV and cold stator R."""
    km = motor_constant_km(motor_kv, motor_r)
    omega = np.abs(rpm) * K_RPM_TO_RAD_S if isinstance(rpm, np.ndarray) else abs(rpm) * K_RPM_TO_RAD_S
    return (K_EDDY_WATTS_PER_KM_AT_REF * km * K_INV_EDDY_REF_OMEGA_SQ) * omega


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
    motor_rth: float = 0.0
    motor_cth: float = 0.0
    ambient_temp: float = 20.0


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
    nm_per_a = K_TORQUE_CONST_NUM / kv
    friction_torque = i0 * nm_per_a
    cold_stator = max(r * K_MIN_STATOR_FRACTION, r - K_ESC_WIRE_OVERHEAD_OHM)
    fixed_overhead = r - cold_stator
    motor_km = motor_constant_km(kv, r)
    esc_boost = esc_duty_boost_coeff(kv, r)
    eddy_torque_per_rpm = (K_EDDY_WATTS_PER_KM_AT_REF * motor_km * K_INV_EDDY_REF_OMEGA_SQ) * K_RPM_TO_RAD_S
    rth = params.motor_rth
    cth = params.motor_cth
    ambient_temp = params.ambient_temp
    track_temp = (rth > 0.0 and cth > 0.0)
    temp_c = ambient_temp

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

        sign_in = -1.0 if u_in < 0.0 else 1.0
        duty_in = min(1.0, max(0.0, abs(u_in)))
        u_eff = sign_in * min(1.0, max(0.0, duty_in + esc_boost * math.sqrt(duty_in) * (1.0 - duty_in)))
        epow = 1.0 - math.exp(-dt * two_pi_fc)
        pwm_lpf += (u_eff - pwm_lpf) * epow
        volts = pwm_lpf * vb

        copper_scale = max(K_MIN_COPPER_SCALE, 1.0 + K_COPPER_TEMP_COEFF_PER_C * (temp_c - K_CALIBRATION_TEMP_C))
        hot_stator = cold_stator * copper_scale
        r_eff = max(fixed_overhead + hot_stator, 0.0001)

        back_emf = rpm / kv
        elec_current = (volts - back_emf) / r_eff
        m_torque = elec_current * nm_per_a
        loss_torque = friction_torque + eddy_torque_per_rpm * abs(rpm)

        if rpm > 1.0:
            m_torque -= loss_torque
        elif rpm < -1.0:
            m_torque += loss_torque
        else:
            if m_torque > loss_torque:
                m_torque -= loss_torque
            elif m_torque < -loss_torque:
                m_torque += loss_torque
            else:
                m_torque = 0.0

        phase_current = 0.0 if (abs(volts) < 1e-4 and abs(rpm) <= 1.0) else elec_current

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

        if track_temp:
            phase_r = hot_stator * K_PHASE_COPPER_HEAT_FACTOR
            omega_post = abs_rpm2 * K_RPM_TO_RAD_S
            heat_gen = (phase_current * phase_current * phase_r) + (loss_torque * omega_post)
            cool_mult = 1.0 + 0.85 * math.sqrt(max(0.0, thrust_post))
            heat_out = (temp_c - ambient_temp) / (rth / cool_mult)
            temp_c += ((heat_gen - heat_out) / cth) * dt

        duty = 0.0 if u < 0.0 else (1.0 if u > 1.0 else u)
        rpm_out[i] = rpm
        thrust_out[i] = thrust_post
        iphase_out[i] = phase_current
        ibat_out[i] = abs(phase_current) * duty

    return rpm_out, thrust_out, ibat_out, iphase_out
