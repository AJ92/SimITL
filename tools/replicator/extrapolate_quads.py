#!/usr/bin/env python3
"""
Physics-based extrapolation of Pr0Drone quadcopter configs from a single
thrust-stand-measured anchor quad (e.g. vtx-slayer-one-4-measured.json).

What it extrapolates (anchored to the measured quad):
  - motorR           : Winding resistance scaled by (KV_ref/KV)^2 * (d_ref/d)^2 * (m_ref/m)
                       plus ESC/wiring overhead (0.045-0.055 Ohm).
  - motorI0          : Small realistic idle current scaled by motor mass (0.25-0.80 A).
  - propPitch, propMaxRpm &
    propThrustFactor : Pure quadratic static thrust curve (b = 0) scaled by
                       D^4 * (P/D_eff)^0.65 with smooth high-pitch blade-stall
                       saturation above P/D > 0.85 (e.g. 3x4x3), propMaxRpm
                       with 1.28x static RPM headroom, and stall-limited
                       pitch-speed forward-flight dropoff (x, y).
  - propTorqueFactor : Scaled by D * (P/D_eff)^0.5 plus a stall profile-drag
                       penalty for high-pitch blades (P/D > 0.85).
  - propInertia      : Decomposed into motor bell inertia + blade inertia
                       (I_blade = c_blade * m_prop * R^2), then recomposed.
  - propHarmonic1/2  : Replaces uncalibrated 0.10/0.30 placeholders with measured
                       gyro harmonic amplitudes (preserves already-tuned values).
  - batInternalR     : Physical pack + connector/ESC-bus IR in Ohms:
                       Ns * R_cell(mAh) + R_conn (8 mOhm XT30 <= 850mAh,
                       5 mOhm XT60 > 850mAh; 0.60x cell IR for 6S+ high-C packs).

What it intentionally leaves untouched:
  - motorKV, motorRth, motorCth, motorMaxT, motorImbalance, mass
  - All frame aerodynamics, mass, invInertia, propwash, and gyro/frame noise fields
"""
from __future__ import annotations

import argparse
import math
import re
from pathlib import Path
from typing import Dict, List, Tuple

import numpy as np

from config_io import QuadConfigBundle, load_quad_bundle, write_measured_bundle
from sim_model import MotorPropParams, simulate_motor_trace


def _parse_prop(name: str) -> Tuple[float, float, int]:
    m = re.search(r"(\d+(?:\.\d+)?)\s*[xX]\s*(\d+(?:\.\d+)?)\s*[xX]\s*(\d+)", name)
    if m:
        return float(m.group(1)), float(m.group(2)), int(m.group(3))
    return 4.0, 3.0, 3


def _parse_stator(name: str) -> Tuple[float, float]:
    m = re.search(r"(\d{2})(\d{2}(?:\.\d+)?)", name)
    if m:
        return float(m.group(1)), float(m.group(2))
    return 16.0, 6.0


def _bell_inertia(motor_mass_kg: float, stator_d_mm: float) -> float:
    m_bell = 0.35 * motor_mass_kg
    r_bell = (stator_d_mm * 0.5 + 2.0) * 1e-3
    return 0.8 * m_bell * (r_bell ** 2)


def _effective_pitch_ratio(pd: float) -> Tuple[float, float]:
    """Return (pd_eff, stall_drag_mult) accounting for high-pitch blade stall.

    Standard FPV props (P/D <= 0.85) operate below root/mid-span stall and pass
    through unchanged. Extreme high-pitch props (e.g. 3x4x3 with P/D = 1.33)
    saturate in effective lift/pitch speed while paying a profile-drag penalty.
    """
    if pd <= 0.85:
        return pd, 1.0
    excess = pd - 0.85
    pd_eff = 0.85 + 0.14 * math.tanh(excess / 0.25)
    stall_drag_mult = 1.0 + 0.50 * excess
    return pd_eff, stall_drag_mult


def _connector_ir(cap_mah: float) -> float:
    """Typical pigtail + connector + ESC bus resistance (XT30 <= 850mAh, XT60 > 850mAh)."""
    return 0.008 if cap_mah <= 850.0 else 0.005


def _eval_quad(q: dict, m: dict, p: dict, b: dict) -> Dict[str, float]:
    t = np.linspace(0.0, 1.5, 3001)
    u_full = np.ones_like(t)
    u_step = np.where(t < 0.5, 0.25, np.where(t < 1.0, 0.85, 0.25))

    auw = (float(q["mass"]) + 4.0 * float(m["mass"]) + 4.0 * float(p["mass"]) + float(b["mass"])) * 1000.0
    v_nom = float(b["batCellCount"]) * 3.85
    r_pack = float(b.get("batInternalR", 0.020))
    mp = MotorPropParams(
        float(m["motorKV"]), float(m["motorR"]), float(m["motorI0"]),
        float(p["propMaxRpm"]), float(p["propAFactor"]), float(p["propThrustFactor"]["z"]),
        float(p["propTorqueFactor"]), float(p["propInertia"]),
    )
    # Solve self-consistent steady sag V_sag = V_nom - 4 * I_1m * R_pack
    sag = 0.0
    for _ in range(5):
        v_sag = max(1.0, v_nom - sag)
        r_f, th_f, _, i_f = simulate_motor_trace(t, u_full, np.full_like(t, v_sag), mp)
        sag = min(float(b["batCellCount"]) * 0.75, 4.0 * float(abs(i_f[-1])) * r_pack)
    max_rpm = float(r_f[-1])
    max_t = float(th_f[-1])
    max_i = float(abs(i_f[-1]))
    p_elec = max_i * v_sag
    d_in, _, _ = _parse_prop(str(p["name"]))
    area = math.pi * ((d_in * 0.0254) / 2.0) ** 2
    p_ideal = (max_t ** 1.5) / math.sqrt(2.0 * 1.225 * area) if max_t > 0 else 0.0
    fm = p_ideal / p_elec if p_elec > 0 else 0.0
    twr = (4.0 * max_t) / (auw / 1000.0 * 9.81)

    r_s, _, _, _ = simulate_motor_trace(t, u_step, np.full_like(t, v_nom), mp)
    r_lo = float(r_s[999])
    r_hi = float(r_s[1999])
    idx90 = np.where((t >= 0.5) & (r_s >= r_lo + 0.9 * (r_hi - r_lo)))[0]
    t90 = float((t[idx90[0]] - 0.5) * 1000.0) if len(idx90) else 999.0
    idx10 = np.where((t >= 1.0) & (r_s <= r_lo + 0.1 * (r_hi - r_lo)))[0]
    t10 = float((t[idx10[0]] - 1.0) * 1000.0) if len(idx10) else 999.0
    return dict(auw=auw, rpm=max_rpm, thrust=max_t, twr=twr, i1m=max_i, p1m=p_elec, fm=fm, t90=t90, t10=t10, sag=sag)


def extrapolate_bundle(
    anchor: QuadConfigBundle,
    target: QuadConfigBundle,
    anchor_r_pack: float = 0.040,
    anchor_esc_r: float = 0.060,
) -> Tuple[dict, dict, dict, float]:
    """Compute extrapolated (motor_updates, prop_updates, battery_updates, r_pack) for target."""
    ref_m = anchor.motor
    ref_p = anchor.prop
    ref_b = anchor.battery

    ref_d_in, ref_pit_in, _ = _parse_prop(str(ref_p["name"]))
    ref_sd, _ = _parse_stator(str(ref_m["name"]))
    ref_kv = float(ref_m["motorKV"])
    ref_rw = max(0.02, float(ref_m["motorR"]) - anchor_esc_r)
    ref_r_prop = (ref_d_in * 0.0254) / 2.0
    ref_i_bell = _bell_inertia(float(ref_m["mass"]), ref_sd)
    ref_i_blade = max(1e-8, float(ref_p["propInertia"]) - ref_i_bell)
    ref_c_blade = ref_i_blade / (float(ref_p["mass"]) * (ref_r_prop ** 2))
    ref_a_quad = float(ref_p["propThrustFactor"]["z"]) / (float(ref_p["propMaxRpm"]) ** 2)
    ref_cells = float(ref_b["batCellCount"])
    ref_cap = float(ref_b["batCapacity"])

    m0 = target.motor
    p0 = target.prop
    b0 = target.battery
    d_in_name, pit_in_name, _ = _parse_prop(str(p0["name"]))
    d_in = float(p0["propDiameter"]) if p0.get("propDiameter") else d_in_name
    pit_in = float(p0["propPitch"]) if p0.get("propPitch") else pit_in_name
    sd, _ = _parse_stator(str(m0["name"]))
    r_prop = (d_in * 0.0254) / 2.0

    # 1. Motor
    rw_est = (
        ref_rw
        * ((ref_kv / float(m0["motorKV"])) ** 2)
        * ((ref_sd / sd) ** 2.0)
        * (float(ref_m["mass"]) / float(m0["mass"]))
    )
    r_esc = 0.045 if sd >= 22.0 else 0.055
    motor_updates = {
        "motorR": round(rw_est + r_esc, 4),
        "motorI0": round(max(0.25, min(0.80, 0.35 * (float(m0["mass"]) / 0.019))), 2),
    }

    # 2. Battery (pack + connector/ESC-bus internal resistance in Ohms)
    ref_r_conn = _connector_ir(ref_cap)
    ref_r_cell = max(0.002, (anchor_r_pack - ref_r_conn) / max(ref_cells, 1.0))
    tgt_cells = float(b0["batCellCount"])
    tgt_cap = float(b0["batCapacity"])
    c_factor = 0.60 if int(b0["batCellCount"]) >= 6 else 1.0
    r_pack = tgt_cells * (ref_r_cell * (ref_cap / tgt_cap) * c_factor) + _connector_ir(tgt_cap)
    battery_updates = {
        "batInternalR": round(r_pack, 4),
    }

    # 3. Propeller (with high-pitch blade-stall saturation above P/D > 0.85)
    ref_pd_eff, ref_stall_mult = _effective_pitch_ratio(ref_pit_in / ref_d_in)
    tgt_pd_eff, tgt_stall_mult = _effective_pitch_ratio(pit_in / d_in)
    pit_eff_in = d_in * tgt_pd_eff

    i_new = _bell_inertia(float(m0["mass"]), sd) + ref_c_blade * float(p0["mass"]) * (r_prop ** 2)
    tf_new = (
        float(ref_p["propTorqueFactor"])
        * (d_in / ref_d_in)
        * ((tgt_pd_eff / ref_pd_eff) ** 0.5)
        * (tgt_stall_mult / ref_stall_mult)
    )
    kt_dim = ref_a_quad * ((d_in / ref_d_in) ** 4.0) * ((tgt_pd_eff / ref_pd_eff) ** 0.65)

    # Estimate static full-throttle RPM at 4.0 V/cell to give propMaxRpm 1.28x forward-flight headroom
    m_tmp = dict(m0); m_tmp.update(motor_updates)
    b_tmp = dict(b0); b_tmp.update(battery_updates)
    p_tmp = dict(p0)
    p_tmp["propAFactor"] = kt_dim
    p_tmp["propTorqueFactor"] = tf_new
    p_tmp["propInertia"] = i_new
    p_tmp["propThrustFactor"] = dict(p0["propThrustFactor"], z=kt_dim * (float(p0["propMaxRpm"]) ** 2))
    rpm0_est = _eval_quad(target.quad, m_tmp, p_tmp, b_tmp)["rpm"]
    new_max_rpm = round(max(rpm0_est * 1.28, 10000.0), -2)
    new_z = kt_dim * (new_max_rpm ** 2)
    # Use effective (stall-limited) aerodynamic pitch for forward-flight unloading speed
    v0_ms = max(5.0, 1.12 * (pit_eff_in * 0.0254) * (new_max_rpm / 60.0))

    ptf = {
        "x": round(-0.45 * new_z / (v0_ms * v0_ms), 6),
        "y": round(-0.55 * new_z / v0_ms, 4),
        "z": round(new_z, 3),
    }

    prop_updates: dict = {
        "propDiameter": round(d_in, 2),
        "propPitch": round(pit_in, 2),
        "propMaxRpm": new_max_rpm,
        "propAFactor": float(f"{kt_dim:.4e}"),
        "propThrustFactor": ptf,
        "propTorqueFactor": round(tf_new, 5),
        "propInertia": float(f"{i_new:.4e}"),
    }
    if abs(float(p0.get("propHarmonic1Amp", 0.0)) - 0.10) < 0.01 and abs(float(p0.get("propHarmonic2Amp", 0.0)) - 0.30) < 0.01:
        prop_updates["propHarmonic1Amp"] = round(float(ref_p.get("propHarmonic1Amp", 0.041)), 4)
        prop_updates["propHarmonic2Amp"] = round(float(ref_p.get("propHarmonic2Amp", 0.064)), 4)

    return motor_updates, prop_updates, battery_updates, r_pack


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Extrapolate other Pr0Drone quad configs from a thrust-stand-measured anchor quad."
    )
    parser.add_argument("--anchor", required=True, help="Path to measured anchor quad JSON (e.g. vtx-slayer-one-4-measured.json)")
    parser.add_argument("--quads", nargs="*", default=None, help="Specific target quad JSON paths (omit to process all built-in quads in the same folder)")
    parser.add_argument("--suffix", default="extrapolated", help="Suffix for generated configs (default: extrapolated)")
    parser.add_argument("--anchor-r-pack", type=float, default=None, help="Override anchor pack internal resistance in Ohms (default: batInternalR from anchor battery or 0.040)")
    parser.add_argument("--dry-run", action="store_true", help="Print before/after preview without writing any JSON files")
    args = parser.parse_args()

    anchor = load_quad_bundle(args.anchor)
    anchor_r_pack = (
        args.anchor_r_pack
        if args.anchor_r_pack is not None
        else float(anchor.battery.get("batInternalR", 0.040))
    )

    if args.quads:
        target_paths = [Path(p).resolve() for p in args.quads]
    else:
        quad_dir = anchor.quad_path.parent
        anchor_stem = re.sub(r"-(measured|extrapolated)$", "", anchor.quad_path.stem)
        target_paths = []
        for p in sorted(quad_dir.glob("*.json")):
            if p.resolve() == anchor.quad_path.resolve():
                continue
            if p.stem == anchor_stem or "test" in p.stem.lower():
                continue
            if p.stem.endswith("-measured") or p.stem.endswith(f"-{args.suffix}"):
                continue
            target_paths.append(p)

    print(f"Anchor: {anchor.quad['name']} (R_pack={anchor_r_pack*1000:.1f} mOhm)")
    print(f"Targets ({len(target_paths)}): {[p.name for p in target_paths]}\n")

    for qpath in target_paths:
        target = load_quad_bundle(qpath)
        m_upd, p_upd, b_upd, r_pack = extrapolate_bundle(anchor, target, anchor_r_pack=anchor_r_pack)

        m_after = dict(target.motor); m_after.update(m_upd)
        p_after = dict(target.prop); p_after.update(p_upd)
        b_after = dict(target.battery); b_after.update(b_upd)

        r_before = _eval_quad(target.quad, target.motor, target.prop, target.battery)
        r_after = _eval_quad(target.quad, m_after, p_after, b_after)

        print(f"=== {target.quad['name']} ({target.motor['name']} | {target.prop['name']} | {target.battery['name']}) ===")
        print(
            f"  motorR: {target.motor['motorR']:.3f} -> {m_upd['motorR']:.3f} Ohm | "
            f"motorI0: {target.motor['motorI0']:.2f} -> {m_upd['motorI0']:.2f} A"
        )
        print(
            f"  propAFactor: {target.prop['propAFactor']:.2e} -> {p_upd['propAFactor']:.2e} | "
            f"thrust_z: {target.prop['propThrustFactor']['z']:.2f} -> {p_upd['propThrustFactor']['z']:.2f} | "
            f"TF: {target.prop['propTorqueFactor']:.5f} -> {p_upd['propTorqueFactor']:.5f} | "
            f"I_p: {target.prop['propInertia']:.2e} -> {p_upd['propInertia']:.2e}"
        )
        print(
            f"  batInternalR: {target.battery.get('batInternalR', 0.020)*1000:.1f} -> {b_upd['batInternalR']*1000:.1f} mOhm "
            f"(est 4m full sag: {r_after['sag']:.2f} V)"
        )
        print(
            f"  BEFORE: RPM={r_before['rpm']:5.0f} | T={r_before['thrust']:5.2f}N (TWR={r_before['twr']:4.1f}) | "
            f"I={r_before['i1m']:4.1f}A ({r_before['p1m']:3.0f}W) | FM={r_before['fm']:.2f} | "
            f"T90/T10={r_before['t90']:4.1f}/{r_before['t10']:4.1f}ms"
        )
        print(
            f"  AFTER : RPM={r_after['rpm']:5.0f} | T={r_after['thrust']:5.2f}N (TWR={r_after['twr']:4.1f}) | "
            f"I={r_after['i1m']:4.1f}A ({r_after['p1m']:3.0f}W) | FM={r_after['fm']:.2f} | "
            f"T90/T10={r_after['t90']:4.1f}/{r_after['t10']:4.1f}ms"
        )

        if not args.dry_run:
            written = write_measured_bundle(target, m_upd, p_upd, b_upd, suffix=args.suffix)
            print(f"  -> Wrote {written.quad_path}")
        print()


if __name__ == "__main__":
    main()
