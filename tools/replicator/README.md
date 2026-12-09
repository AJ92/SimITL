# simitl-replicator

Automated motor, propeller, and battery system identification for **SimITL / pr0p** using real Betaflight Blackbox (`.bbl`) thrust-stand recordings.

Turn a single `SYS_ID` thrust-stand log into tuned pr0p quad configs, extrapolate those measurements across the rest of your fleet, or run headless physics & aerodynamics checks directly from the command line.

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

> **Config paths in examples:** Examples below use `path/to/pr0p/config/...` as a placeholder for your pr0p config directory (on Windows, this is typically `C:\Users\<you>\AppData\LocalLow\SigSegOwl\pr0p\config`).

---

## What's in This Directory

```text
tools/replicator/
├── quad_dashboard.py     # Standalone HTML diagnostics & comparison dashboard (C++ SimITL single source of truth)
├── dashboard_template.html # Self-contained HTML/CSS/JS template for quad_dashboard.py
├── fit_setup.py          # End-to-end CLI: decode .bbl → fit physics → write configs → verify in C++ → plot
├── extrapolate_quads.py  # Extrapolate other quad configs from a measured anchor quad
├── test_rotor_aero.py    # Closed-loop Betaflight SITL aerodynamics & 8 kHz throughput tests
├── bbl_decoder.py        # Pure-Python Betaflight Blackbox v2 (.bbl) decoder & SYS_ID segmenter
├── sim_model.py          # Fast Python digital twin of SimITL::Physics motor/prop dynamics
├── config_io.py          # Loader/writer for pr0p quad & component JSON bundles
├── main.cpp              # Headless C++ runner (`simitl-replicator`) linked against SimITL
├── config.h / json.h     # Minimal JSON parser & pr0p config loader for C++
└── CMakeLists.txt        # CMake build definition for `simitl-replicator`
```

---

## CLI Tools

### 1. Fit a Thrust-Stand Log (`fit_setup.py`)

Fits motor, propeller, battery, and gyro-harmonic parameters from a Betaflight `SYS_ID` `.bbl` recording, writes `-measured` pr0p JSON configs, verifies them against the C++ `simitl-replicator` binary, and saves a diagnostic plot and JSON summary.

```bash
python tools/replicator/fit_setup.py \
  --bbl path/to/prop_on_sys_id.bbl \
  --noload-bbl path/to/prop_off_noload.bbl \
  --quad path/to/pr0p/config/quad/my-quad.json \
  --out-dir output
```

> **Tip:** `--noload-bbl` is optional but strongly recommended. A short prop-off spin (e.g. a few seconds at 50% and/or 100% throttle) locks `motorKV` to ±0.5% without prop-load or current-sensor uncertainty. Without it, `motorKV` is anchored to the rated KV and bounded by `--kv-tol`.

**What it outputs:**
- Updated `<component>-measured.json` and `<quad>-measured.json` files in your pr0p `config/` tree (original built-in presets are never overwritten).
- `output/fit_report.png` — before/after overlay of RPM, thrust, battery current, and step response.
- `output/fit_summary.json` — pre-fit diagnostics, fitted parameters, and RMSE/$R^2$ metrics.
- `output/sim_before.csv` & `output/sim_after.csv` — C++ replay traces.

**Key flags:**

| Flag | Default | Description |
| --- | --- | --- |
| `--noload-bbl <path>` | *(none)* | Prop-off `.bbl` log for direct `motorKV` measurement (±0.5% lock) |
| `--kv-tol <float>` | `5.0` | Allowed ±% `motorKV` deviation when `--noload-bbl` is omitted |
| `--current-scale <auto\|float>` | `auto` | Current sensor multiplier (`auto` estimates via momentum theory; pass `1.0` if calibrated) |
| `--prop-inch <float>` | *(from name)* | Prop diameter in inches (used by `--current-scale auto`) |
| `--prop-pitch <float>` | *(from config/name)* | Prop pitch in inches (sets forward-flight thrust dropoff `propThrustFactor.{x,y}`) |
| `--suffix <name>` | `measured` | Suffix for generated JSON configs |
| `--sim-exe <path>` | *(auto-detected)* | Path to compiled `simitl-replicator` binary |
| `--dwell`, `--cycles`, `--chirp` | `0.8`, `2`, `3.5` | Override non-default `SYS_ID` waveform timings |
| `--no-write` | `false` | Dry run — fit and plot without writing configs |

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

Once you have one thrust-stand-measured quad, you can scale those real-world physics to the rest of your pr0p fleet using physical scaling laws (prop diameter/pitch, motor KV/size, bell + blade inertia, and battery cell count/capacity).

```bash
# Preview before/after parameter & performance diffs (no files written):
python tools/replicator/extrapolate_quads.py \
  --anchor path/to/pr0p/config/quad/my-quad-measured.json \
  --dry-run

# Write `-extrapolated` copies for all other built-in quads in the same folder:
python tools/replicator/extrapolate_quads.py \
  --anchor path/to/pr0p/config/quad/my-quad-measured.json

# Or target specific quad configs only:
python tools/replicator/extrapolate_quads.py \
  --anchor path/to/pr0p/config/quad/my-quad-measured.json \
  --quads path/to/pr0p/config/quad/quad-a.json path/to/pr0p/config/quad/quad-b.json
```

**Key flags:**

| Flag | Default | Description |
| --- | --- | --- |
| `--anchor <path>` | *(required)* | Measured anchor quad JSON |
| `--quads <paths...>` | *(all built-in)* | Specific target quad JSONs to extrapolate |
| `--suffix <name>` | `extrapolated` | Suffix for generated component & quad configs |
| `--anchor-r-pack <float>` | *(from anchor)* | Override anchor pack resistance in Ohms (fallback: `0.023`) |
| `--dry-run` | `false` | Print before/after comparison table without writing files |

- **Extrapolated:** `propPitch`, `propMaxRpm`, `propAFactor`, `propThrustFactor.{x,y,z}`, `propTorqueFactor`, `propInertia`, `propHarmonic1Amp/2Amp`, `motorR`, `motorI0`, and `batInternalR`.
- **Left untouched:** `motorKV`, thermal parameters, `motorImbalance`, component masses, frame aerodynamics, `invInertia`, propwash, and frame/gyro noise.

---

### 3. Headless C++ Dyno (`simitl-replicator`)

Runs `SimITL::Physics` directly without a GUI—either executing the canonical 12.6 s `SYS_ID` dyno sweep or replaying a custom `(time_s, throttle[, vbat])` CSV trace.

```bash
# Run the built-in 12.6s SYS_ID dyno sweep (all 4 motors):
./build/linux/install/bin/simitl-replicator \
  --config path/to/pr0p/config/quad/my-quad.json \
  --out dyno.csv

# Replay a recorded single-motor trace without motor KV variance:
./build/linux/install/bin/simitl-replicator \
  --config path/to/pr0p/config/quad/my-quad.json \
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

### 5. Quadcopter Diagnostics & Comparison Dashboard (`quad_dashboard.py`)

Scans a Pr0Drone config directory, evaluates every quad exclusively through the compiled C++ `SimITL` engine (`libSimITL` + `simitl-replicator` — single source of truth, no Python physics fallback), and generates a single self-contained `.html` dashboard you can open in any browser or share.

```bash
# Scan a Pr0Drone config directory and generate a standalone HTML dashboard:
python tools/replicator/quad_dashboard.py \
  --config-dir path/to/pr0drone/config \
  --out output/quad_dashboard.html

# Optionally overlay a real Betaflight SYS_ID .bbl thrust-stand recording:
python tools/replicator/quad_dashboard.py \
  --config-dir path/to/pr0drone/config \
  --bbl path/to/prop_on_sys_id.bbl \
  --out output/quad_dashboard.html
```

**What it evaluates & displays (single quad or side-by-side A vs. B comparison):**
- **Hover & Power**: exact C++ hover throttle %, hover RPM/power/flight time, max static thrust, TWR, and electrical Figure of Merit.
- **Top Speed & Aero**: C++ 6-DOF full-throttle level-flight top speed (km/h), pitch angle, and net acceleration curve.
- **Cornering & Rotor Aero**: 20 m/s lateral H-force (idle / mid / high throttle) & grip (g), −15 m/s windmill-brake drop drag, and closed-loop rear-motor wake split.
- **Spool Dynamics & Battery**: 15%→100%→15% T90/T10 spool times, peak inrush current, ohmic + 1-RC voltage sag (V/cell), and 5 s full-throttle thermal margin.
- **Class-Aware Reality Checks**: color-coded Pass / Warn / Fail gauges (`3"`, `4"`, `5"`, `6"–7"+`) highlighting realistic vs. over-the-top or weak attributes, plus optional `.bbl` SYS_ID overlay charts.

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
    motor_kv=2400.0,
    motor_r=0.065,
    motor_i0=0.45,
    prop_max_rpm=42000.0,
    prop_a_factor=1.1e-8,
    prop_thrust_z=19.4,
    prop_torque_factor=0.014,
    prop_inertia=2.5e-5,
)

t = np.linspace(0.0, 2.0, 2000)
throttle = np.where(t > 0.2, 0.8, 0.0)
vbat = np.full_like(t, 16.0)

rpm, thrust_n, ibat_a, iphase_a = simulate_motor_trace(t, throttle, vbat, params)
print(f"Settled: {rpm[-1]:.0f} RPM, {thrust_n[-1]:.2f} N, {ibat_a[-1]:.1f} A")
```

### Read & Write pr0p Config Bundles (`config_io.py`)

Resolves a quad JSON together with its referenced motor, propeller, and battery JSONs, and writes suffixed copies with updated internal `name`, `fileName`, and cross-references (`buildIn: false`).

```python
from config_io import load_quad_bundle, write_measured_bundle

bundle = load_quad_bundle("path/to/pr0p/config/quad/my-quad.json")
print(bundle.quad["name"], "->", bundle.motor["name"], "/", bundle.prop["name"])

written = write_measured_bundle(
    bundle,
    motor_updates={"motorKV": 2410.0, "motorR": 0.068},
    prop_updates={"propTorqueFactor": 0.0142},
    battery_updates={"batInternalR": 0.022},
    suffix="custom",
)
print("Wrote:", written.quad_path)
```

### config comparison 

```
python3 tools/replicator/quad_dashboard.py --config-dir path/to/pr0p/config --out output/quad_dashboard.html
```
