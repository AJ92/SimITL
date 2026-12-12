# simitl-replicator

Automated motor, propeller, and battery system identification for **SimITL / pr0p** using real Betaflight Blackbox (`.bbl`) thrust-stand recordings.

Turn a single `SYS_ID` thrust-stand log into tuned pr0p quad configs, extrapolate those measurements across the rest of your fleet, run manual physics sanity checks, or generate an interactive C++ diagnostics dashboard.

---

## Prerequisites

- **Python 3.9+** with `numpy`, `scipy`, and `matplotlib`:
  ```bash
  pip install numpy scipy matplotlib
  ```
- **Compiled SimITL binary** (built from the repository root):
  ```bash
  ./setup.sh   # first time or after CMakeLists changes
  ./build.sh
  ```
  This builds `simitl-replicator` (headless dyno executable) and `libSimITL` (`libSimITL.so` on Linux / `libSimITL.dll` on Windows) under `build/<platform>/install/`.

> **Config paths in examples:** The repository includes a synced copy of the pr0p configs under `tools/config/` (mirrored from `C:\Users\<you>\AppData\LocalLow\SigSegOwl\pr0p\config` on Windows). Examples below use `tools/config/...`; swap in your local pr0p config path if you want to edit installed configs directly.

---

## What's in This Directory

```text
tools/config/               # Shared pr0p quad, motor, propeller, battery & VTX configs
tools/replicator/
├── measurements/           # Recorded Betaflight thrust-stand .bbl logs (prop-off & SYS_ID)
├── quad_dashboard.py       # Standalone HTML diagnostics & comparison dashboard (C++ SimITL single source of truth)
├── dashboard_template.html # Self-contained HTML/CSS/JS template for quad_dashboard.py
├── fit_setup.py            # End-to-end CLI: decode .bbl → fit physics → write configs → verify in C++ → plot
├── extrapolate_quads.py    # Extrapolate other quad configs from a measured anchor quad
├── test_rotor_aero.py      # Closed-loop Betaflight SITL aerodynamics & 8 kHz throughput tests
├── bbl_decoder.py          # Pure-Python Betaflight Blackbox v2 (.bbl) decoder & SYS_ID segmenter
├── sim_model.py            # Fast Python digital twin of SimITL::Physics motor/prop dynamics
├── config_io.py            # Loader/writer for pr0p quad & component JSON bundles
├── main.cpp                # Headless C++ runner (`simitl-replicator`) linked against SimITL
├── config.h / json.h       # Minimal JSON parser & pr0p config loader for C++
└── CMakeLists.txt          # CMake build definition for `simitl-replicator`
```

---

## CLI Tools

### 1. Fit a Thrust-Stand Log (`fit_setup.py`)

Fits motor, propeller, battery, and gyro-harmonic parameters from a Betaflight `SYS_ID` `.bbl` recording, writes `-measured` pr0p JSON configs, verifies them against the C++ `simitl-replicator` binary, and saves a diagnostic plot and JSON summary.

```bash
python tools/replicator/fit_setup.py \
  --bbl path/to/prop_on_sys_id.bbl \
  --noload-bbl path/to/prop_off_noload.bbl \
  --quad tools/config/quad/my-quad.json \
  --current-scale 2.85 \
  --out-dir output
```

> **Tip (`--noload-bbl`):** Optional but strongly recommended. A short prop-off spin (e.g. a few seconds at 50–60% and 100% throttle) locks `motorKV` to ±0.5% without prop-load or current-sensor uncertainty. Without it, `motorKV` is anchored to the rated KV and bounded by `--kv-tol`.
>
> **Thrust-stand current sensor calibration (`--current-scale 2.85`):** All recordings in `measurements/` were captured on the same STM32F722 FC / ESC thrust-stand combo using Betaflight's uncalibrated default `currentSensor = 0,400`. Cross-run actuator-disk calibration across `emax-1606` (`2.98×`), `hglrc-1407` (`2.51×` @ assumed FoM 0.65), and `tmotor-22035` (`2.90×`) establishes a uniform shunt multiplier of **`--current-scale 2.85`** (equivalent to `ibata_scale ≈ 140` in Betaflight). Always pass `--current-scale 2.85` for recordings from this stand rather than `--current-scale 1.0`.

**What it outputs:**
- Updated `<component>-measured.json` and `<quad>-measured.json` files in your pr0p `config/` tree (original built-in presets are never overwritten).
- `output/fit_report.png` — before/after overlay of RPM, thrust, battery current, and step response.
- `output/fit_summary.json` — pre-fit diagnostics, fitted parameters, and RMSE/$R^2$ metrics.
- `output/sim_before.csv` & `output/sim_after.csv` — C++ replay traces (skipped when `--no-write` is passed, which verifies with `python:sim_model` instead).

**Key flags:**

| Flag | Default | Description |
| --- | --- | --- |
| `--noload-bbl <path>` | *(none)* | Prop-off `.bbl` log for direct `motorKV` measurement (±0.5% lock) |
| `--kv-tol <float>` | `5.0` | Allowed ±% `motorKV` deviation when `--noload-bbl` is omitted |
| `--current-scale <auto\|float>` | `auto` | Current sensor multiplier (`auto` estimates via momentum theory; use `2.85` for this stand, or `1.0` if FC current sensor is calibrated) |
| `--prop-inch <float>` | *(from config/name)* | Prop diameter in inches (used by `--current-scale auto`) |
| `--prop-pitch <float>` | *(from config/name)* | Prop pitch in inches (sets forward-flight thrust dropoff `propThrustFactor.{x,y}`) |
| `--suffix <name>` | `measured` | Suffix for generated JSON configs |
| `--sim-exe <path>` | *(auto-detected)* | Path to compiled `simitl-replicator` binary |
| `--dwell`, `--cycles`, `--chirp` | `0.8`, `2`, `3.5` | Override non-default `SYS_ID` waveform timings |
| `--no-write` | `false` | Dry run — fit and plot via `sim_model.py` without writing configs |

<details>
<summary>How the staged fit works</summary>

1. **Pre-fit diagnostics**: verifies `motor_poles` against the 1× `gyroUnfilt` FFT peak, locks or bounds `motorKV`, and checks FC current sensor scaling.
2. **Static & forward-flight thrust**: fits `propMaxRpm` (with 1.28× static RPM headroom), `propAFactor`, `propPitch`, and `propThrustFactor.{x,y,z}`.
3. **Steady-state electromechanical**: fits `motorKV`, `motorR`, `motorI0`, and `propTorqueFactor`.
4. **Dynamic response**: fits `propInertia` and refines electromechanical parameters across step pairs and the log-chirp.
5. **Battery & harmonics**: fits pack internal resistance (`batInternalR`) from voltage sag, and 2×/3× RPM gyro harmonics (`propHarmonic1Amp`, `propHarmonic2Amp`).

</details>

---

### 2. Extrapolate Other Quads (`extrapolate_quads.py`)

Once you have a thrust-stand-measured anchor quad, you can preview or scale its physics to other quads in your pr0p fleet using physical scaling laws (prop diameter/pitch, motor KV/size, bell + blade inertia, and battery cell count/capacity).

```bash
# Preview before/after parameter & performance diffs (no files written):
python tools/replicator/extrapolate_quads.py \
  --anchor tools/config/quad/my-quad.json \
  --dry-run

# Write `-extrapolated` copies for all other built-in quads in the same folder:
python tools/replicator/extrapolate_quads.py \
  --anchor tools/config/quad/my-quad.json

# Or target specific quad configs only:
python tools/replicator/extrapolate_quads.py \
  --anchor tools/config/quad/my-quad.json \
  --quads tools/config/quad/quad-a.json tools/config/quad/quad-b.json
```

**Key flags:**

| Flag | Default | Description |
| --- | --- | --- |
| `--anchor <path>` | *(required)* | Measured anchor quad JSON |
| `--quads <paths...>` | *(all built-in)* | Specific target quad JSONs to extrapolate |
| `--suffix <name>` | `extrapolated` | Suffix for generated component & quad configs |
| `--anchor-r-pack <float>` | *(from anchor or `0.040`)* | Override anchor pack resistance in Ohms |
| `--dry-run` | `false` | Print before/after comparison table without writing files |

- **Extrapolated:** `propPitch`, `propMaxRpm`, `propAFactor`, `propThrustFactor.{x,y,z}`, `propTorqueFactor`, `propInertia`, `propHarmonic1Amp/2Amp`, `motorR`, `motorI0`, and `batInternalR`.
- **Left untouched:** `motorKV`, thermal parameters, `motorImbalance`, component masses, frame aerodynamics, `invInertia`, propwash, and frame/gyro noise.

---

### 3. Headless C++ Dyno (`simitl-replicator`)

Runs `SimITL::Physics` directly without a GUI—either executing the canonical 12.6 s `SYS_ID` dyno sweep or replaying a custom `(time_s, throttle[, vbat])` CSV trace.

```bash
# Run the built-in 12.6s SYS_ID dyno sweep (all 4 motors):
./build/linux/install/bin/simitl-replicator \
  --config tools/config/quad/my-quad.json \
  --out dyno.csv

# Replay a recorded single-motor trace without motor KV variance:
./build/linux/install/bin/simitl-replicator \
  --config tools/config/quad/my-quad.json \
  --trace trace.csv \
  --single-motor --no-variance \
  --out replay.csv
```

*(On Windows, use `build\win\install\bin\simitl-replicator.exe`.)*

**Flags:** `--config <path>`, `--out <path>`, `--trace <path>`, `--single-motor`, `--no-variance`, `--closed-loop` (uses closed-loop ESC LPF instead of open-loop).

---

### 4. Rotor Aerodynamics & Performance Tests (`test_rotor_aero.py`)

Loads `libSimITL` via `ctypes`, boots closed-loop Betaflight SITL (using a temporary EEPROM copy so the repo stays clean), and verifies rotor aerodynamic effects and 8 kHz throughput.

```bash
# Auto-detects libSimITL and seed EEPROM from the repo:
python tools/replicator/test_rotor_aero.py

# Or specify custom paths:
python tools/replicator/test_rotor_aero.py \
  --lib path/to/libSimITL.so \
  --eeprom path/to/quad_eeprom.bin
```

**What it checks (5.1" 6S 620 g reference quad):**
1. **Horizontal Prop Drag (Glauert H-Force, `C_H = 0.05`, 20 m/s lateral slide):** ~3.5 N at idle (preserves freestyle float), scaling cleanly to mid and high throttle without double-counting frame drag.
2. **Negative-Inflow Windmill Brake (`cdDisk = 0.03..0.15`, −15 m/s vertical drop):** ~4.69 N stopped props vs. ~5.19–5.36 N spinning/idling props.
3. **Trailing-Motor Wake Obscuration (20 m/s forward slide, closed-loop PID):** rear motors spin ~5–16% faster than front motors (~+1,500 RPM / +8.8%) to hold attitude.
4. **3D Diagonal Frame Drag (`L2²` smooth projection, 20 m/s disarmed):** verifies `dot(frameDragArea, local_dir * local_dir)` matches the smooth `(Ax+Ay+Az)/3` area with zero L1 brick bulge.
5. **8 kHz Throughput (80,000 steps = 10 s sim):** checks `> 15×` real-time (typically ~37–40× real-time / ~3 µs per step).

---

### 5. Quadcopter Diagnostics & Comparison Dashboard (`quad_dashboard.py`)

Scans a pr0p config directory, evaluates every quad exclusively through the compiled C++ `SimITL` engine (`libSimITL` + `simitl-replicator` — single source of truth, no Python physics fallback), and generates a single self-contained `.html` dashboard you can open in any browser or share.

```bash
# Scan a pr0p config directory and generate a standalone HTML dashboard:
python tools/replicator/quad_dashboard.py \
  --config-dir tools/config \
  --out output/quad_dashboard.html

# Optionally overlay a real Betaflight SYS_ID .bbl thrust-stand recording:
python tools/replicator/quad_dashboard.py \
  --config-dir tools/config \
  --bbl path/to/prop_on_sys_id.bbl \
  --current-scale 2.85 \
  --out output/quad_dashboard.html
```

**What it evaluates & displays (single quad or side-by-side A vs. B comparison):**
- **Hover & Power**: exact C++ hover throttle %, hover RPM/power/flight time, max static thrust, TWR, and electrical Figure of Merit.
- **Top Speed & Aero**: C++ 6-DOF full-throttle level-flight top speed (km/h), pitch angle, and net acceleration curve.
- **Cornering & Rotor Aero**: 20 m/s lateral H-force (idle / mid / high throttle) & grip (g), −15 m/s windmill-brake drop drag, and closed-loop rear-motor wake split.
- **Spool Dynamics & Battery**: 15%→100%→15% T90/T10 spool times, peak inrush current, ohmic + 1-RC voltage sag (V/cell), and 5 s full-throttle thermal margin.
- **Class-Aware Reality Checks**: color-coded Pass / Warn / Fail gauges (`3"`, `4"`, `5"`, `6"–7"+`) highlighting realistic vs. over-the-top or weak attributes, plus optional `.bbl` SYS_ID overlay charts.

---

## Quad Configuration Guide & Physics Reference

Use this section when fitting new thrust-stand logs or manually creating / sanity-checking quad configs without Blackbox data.

### 1. Recording Naming & Thrust-Stand Conventions

Recordings under `measurements/<motor>/` follow two conventions:
- `*-prop-off.bbl`: No-load spin (e.g. 60% and 100% throttle) used via `--noload-bbl` to lock `motorKV`. Note that 60% throttle typically reads +1–4% higher effective KV than 100% throttle due to ESC PWM switching/freewheeling; `fit_setup.py` automatically prefers the ≥90% throttle plateau.
- `*-sys-id-<prop>-amps.bbl`: Full 12.6 s `SYS_ID` sweep (6 steady plateaus + 2 step pairs + 3.5 s log-chirp) with `amperageLatest` enabled.
- **Current sensor check:** Always inspect `P_in = Vbat * Ibat` vs ideal actuator-disk power $P_{\text{ideal}} = T^{3/2} / \sqrt{2 \rho A}$ at P5/P6. If $P_{\text{ideal}} / P_{\text{in}} > 0.75$ (or worse, $> 1.0$), the FC current sensor is under-reporting and must be scaled (e.g. `--current-scale 2.85` for our `currentSensor = 0,400` stand, or `--current-scale auto` for an unknown stand). Using `--current-scale 1.0` on an uncalibrated log inflates `motorR` by 2.5–3.7× and collapses `propTorqueFactor` and `propInertia` by 2–3×.

### 2. Verified Fleet Reference Table

Reference values from the measured (`2.85×` stand calibration) and physics-verified pr0p fleet:

| Quad | Motor (Poles) | Prop | Battery | `motorKV` | `motorR` (Ω) | `motorI0` (A) | `propMaxRpm` | `propAFactor` | `propTorqueFactor` | `propInertia` (kg·m²) | `H1 / H2` | Source |
| --- | --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- | --- |
| `vtx-slayer-one-3` | 1407 3600KV (12P) | 3.0×4.0×3 | 4S 850 | `3686` | `0.2448` | `0.050` | `47100` | `4.585e-9` | `0.00882` | `8.14e-7` | `0.081 / 0.110` | Measured (`hglrc-1407`) |
| `vtx-slayer-one-4` | 1606 3000KV (12P) | 4.0×3.0×3 | 4S 850 | `3339` | `0.2121` | `0.050` | `39600` | `9.339e-9` | `0.00830` | `1.47e-6` | `0.041 / 0.064` | Measured (`emax-1606`) |
| `270Supra` | 2203.5 2800KV (14P) | 5.1×2.5×3 | 4S 1300 | `2828` | `0.1960` | `0.059` | `34500` | `1.528e-8` | `0.00813` | `3.13e-6` | `0.060 / 0.087` | Measured (`tmotor-22035`) |
| `propeater-5` | 2208 1900KV (14P) | 5.1×3.7×3 | 6S 1100 | `1900` | `0.1100` | `0.150` | `38500` | `1.800e-8` | `0.01120` | `6.00e-6` | `0.045 / 0.065` | Physics-verified |

### 3. Parameter Sanity-Check Rules

When auditing or hand-tuning a quad config, check these invariants to avoid physically impossible or cancelling-error setups:

- **Watch for the `motorR` vs. `propAFactor` cancelling trap:** An overly high `motorR` drags full-throttle RPM down, while an overly high `propAFactor` inflates thrust per RPM to hide the error at 100% static throttle. Always check **Aerodynamic Figure of Merit** (`Aero FoM = P_ideal / P_mech`) and **Motor Electrical Efficiency** (`P_mech / P_in`) independently:
  - Realistic **Aero FoM** for 3–5" 3-blade polycarbonate props is **`0.55–0.70`** (oversquare high-pitch props like `3×4×3` sit near `0.55–0.60`; low-pitch `5.1×2.5×3` sits near `0.65–0.70`). Values **`> 0.78`** indicate `propAFactor` is too high or `propTorqueFactor` is too low.
  - Realistic **Motor electrical efficiency** at full throttle is **`65–80%`**. Values `< 60%` indicate `motorR` is too high for the stator class.
- **`motorR` (effective phase + ESC + lead resistance):** Larger stators have thicker windings and lower `motorR`. Typical SimITL values: 1407 (`~0.24–0.28 Ω`), 1606 (`~0.20–0.23 Ω`), 2203.5 (`~0.18–0.20 Ω`), 2207/2208 6S (`~0.09–0.12 Ω`).
- **`motorI0` in SimITL:** Real ESCs deliver slightly higher RPM/V at low/mid throttle than SimITL's linear `volts = u * Vbat` model. Keeping `motorI0` low (`0.05–0.15 A`) produces the closest in-flight RPM/thrust match across active racing throttle ranges (cold-start from 0 RPM is irrelevant in flight).
- **`propMaxRpm` & Forward-Flight Dropoff (`propThrustFactor.{x,y,z}`):**
  - Set `propMaxRpm ≈ 1.28 ×` static full-throttle RPM so forward-flight unloading stays within range.
  - Anchor `propThrustFactor.{x,y}` so `propF(v) = 0` at effective pitch speed $v_0 = 1.12 \cdot (\text{pitch}_m) \cdot (\text{propMaxRpm} / 60)$:
    - `x = -0.45 * z / v0^2`
    - `y = -0.55 * z / v0`
- **`propInertia` & Spool Times (`T90 / T10`):** Scales strongly with both blade diameter ($D^4$–$D^5$) and motor bell mass/radius. Typical 15%→100% `T90` targets: 3" (`~40–45 ms`), 4" (`~48–55 ms`), 5" 6S race (`~42–55 ms`), 5" 4S ultralight (`~65–75 ms`).
- **Gyro Harmonics (`propHarmonic1Amp` = 2× RPM, `propHarmonic2Amp` = 3× RPM):** At 1 kHz Blackbox logging (`Nyquist ≈ 500 Hz`), 3× RPM exceeds the Nyquist cutoff on 3"–5" props and `fit_setup.py` outputs `null` for `propHarmonic2Amp`. For 3-blade props, 3× RPM is the blade-passing fundamental and is typically **`1.35×–1.55×` of `propHarmonic1Amp`** (keep or scale cleanly rather than leaving `null`).
- **Battery `batInternalR`:** Do **not** blindly overwrite flight-pack `batInternalR` from a single-motor thrust-stand fit—stand sag includes bench wiring/XT60 resistance and single-motor current doesn't reliably extrapolate 4-motor thermal/C-rate sag. Keep well-characterized pack values (`~4–9 mΩ/cell` depending on capacity and C-rating).
- **Component JSON Cross-References:** `quad/*.json` references components by their internal `"name"` string (not filename). When updating a component in place, preserve `"name"` and `"fileName"` unless updating the parent quad JSON to match.

---

## Python Modules (Library Usage)

The helper modules in this directory can also be imported directly for custom analysis, notebooks, or scripting. Make sure `tools/replicator` is on your `PYTHONPATH` (or run from inside `tools/replicator`).

### Decode Betaflight `.bbl` Logs (`bbl_decoder.py`)

Pure-Python Betaflight Blackbox v2 decoder (no external `blackbox_decode` binary needed), thrust-stand signal extractor, `SYS_ID` segmenter, and `tuner_*.csv` loader.

```python
from bbl_decoder import decode_bbl, extract_thrust_stand_trace, segment_sysid_trace, load_tuner_csv

bbl = decode_bbl("path/to/prop_on_sys_id.bbl")
trace = extract_thrust_stand_trace(bbl)
seg = segment_sysid_trace(trace, plateau_dwell_s=0.8, step_pairs=2, chirp_duration_s=3.5)

print(f"Active motor: {trace.active_motor_idx}, peak RPM: {trace.rpm.max():.0f}")
print(f"Peak thrust: {trace.thrust_n.max():.2f} N, plateaus: {len(seg.plateaus)}")

# Also loads pr0p tuner CSV exports (handles both '.' and ',' decimal locales):
tuner = load_tuner_csv("path/to/tuner_export.csv")
```

### Simulate Motor & Prop Dynamics (`sim_model.py`)

Fast Python digital twin of `src/sim/physics.cpp` for prototyping or custom optimization loops.

```python
import numpy as np
from sim_model import MotorPropParams, prop_thrust_static, simulate_motor_trace

params = MotorPropParams(
    motor_kv=1900.0,
    motor_r=0.11,
    motor_i0=0.15,
    prop_max_rpm=38500.0,
    prop_a_factor=1.8e-8,
    prop_thrust_z=26.68,
    prop_torque_factor=0.0112,
    prop_inertia=6.0e-6,
)

t = np.linspace(0.0, 2.0, 2000)
throttle = np.where(t > 0.2, 0.8, 0.0)
vbat = np.full_like(t, 23.1)

rpm, thrust_n, ibat_a, iphase_a = simulate_motor_trace(t, throttle, vbat, params)
print(f"Settled: {rpm[-1]:.0f} RPM, {thrust_n[-1]:.2f} N, {ibat_a[-1]:.1f} A")
```

### Read & Write pr0p Config Bundles (`config_io.py`)

Resolves a quad JSON together with its referenced motor, propeller, and battery JSONs, and writes suffixed copies with updated internal `name`, `fileName`, and cross-references (`buildIn: false`).

```python
from config_io import load_quad_bundle, write_measured_bundle

bundle = load_quad_bundle("tools/config/quad/my-quad.json")
print(bundle.quad["name"], "->", bundle.motor["name"], "/", bundle.prop["name"])

written = write_measured_bundle(
    bundle,
    motor_updates={"motorKV": 2828.0, "motorR": 0.196},
    prop_updates={"propTorqueFactor": 0.008127},
    battery_updates={"batInternalR": 0.0259},
    suffix="custom",
)
print("Wrote:", written.quad_path)
```
