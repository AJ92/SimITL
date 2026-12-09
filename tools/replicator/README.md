# simitl-replicator

Automated motor, propeller, and battery system identification for **SimITL / Pr0Drone** from real Betaflight Blackbox (`.bbl`) `SYS_ID` thrust-stand recordings.

## Architecture

```
tools/replicator/
├── CMakeLists.txt   # Builds headless C++ `simitl-replicator` linked directly against `SimITL`
├── json.h           # Minimal JSON parser for Pr0Drone configs
├── config.h         # Quad + component config loader (resolves motor/prop/battery by `name`)
├── main.cpp         # Headless C++ runner driving `SimITL::Physics` directly (SYS_ID or trace replay)
├── bbl_decoder.py   # Pure-Python Betaflight Blackbox v2 decoder & SYS_ID waveform segmenter
├── sim_model.py     # Fast Python digital twin of `src/sim/physics.cpp` for nonlinear optimization
├── config_io.py         # Reads/writes Pr0Drone `-measured` / `-extrapolated` component & quad JSONs
├── fit_setup.py         # End-to-end CLI: decode → staged fit → write configs → verify in C++ → plot report
└── extrapolate_quads.py # Physics-based extrapolation of other quad configs from a measured anchor quad
```

## Build the C++ Headless Runner

From the `simflight` root (via Ubuntu 20.04 WSL):

```bash
./setup.sh   # first time or after CMakeLists changes
./build.sh
```

This builds and installs both `win` and `linux` targets, including `build/win/install/bin/simitl-replicator.exe`.

## Usage

### 1. Fit a Real Thrust-Stand `.bbl` Log & Generate `-measured` Pr0Drone Configs

```powershell
python D:\Code\kwad\simflight\tools\replicator\fit_setup.py `
  --bbl D:\Code\kwad\simflight\tools\replicator\btfl_prop_on_sys_id.bbl `
  --noload-bbl D:\Code\kwad\simflight\tools\replicator\btfl_prop_off_50_100.bbl `
  --quad "C:\Users\AJ\AppData\LocalLow\SigSegOwl\pr0p\config\quad\vtx-slayer-one-4.json" `
  --out-dir D:\Code\kwad\simflight\tools\replicator\output
```

`--noload-bbl` is optional but strongly recommended: a short prop-off recording (e.g. a few seconds at 50% and/or 100% throttle) gives an exact direct `motorKV` measurement without prop load or current-sensor uncertainty. Without it, `motorKV` is anchored to the rated KV (cross-checked by plateau regression) and bounded by `--kv-tol`.

What this does:
1. Decodes the Betaflight `.bbl` binary log directly in Python (no `blackbox_decode` needed).
2. Runs pre-fit diagnostics (printed to stdout and saved under `diagnostics` in `fit_summary.json`):
   - **Motor pole verification**: cross-checks the BBL header `motor_poles` against the $1\times$ `gyroUnfilt` FFT peak across plateaus.
   - **KV anchor**: measures exact no-load `motorKV` from `--noload-bbl` (locked to ±0.5%) or estimates/bounds `motorKV` via current-free plateau regression and `--kv-tol`.
   - **Current scaling**: with `--current-scale auto` (default), estimates a physically sane multiplier for uncalibrated FC current sensors (`ibata_scale`) using actuator-disk momentum theory from measured thrust and prop diameter.
3. Identifies parameters in decoupled physical stages:
   - **Static & forward-flight thrust curve**: `propMaxRpm` ($1.28\times$ static peak headroom), `propAFactor`, `propPitch`, and `propThrustFactor.{x,y,z}` (with `x, y` anchored to effective pitch speed $v_0 = 1.12 \cdot P \cdot \text{propMaxRpm}/60$)
   - **Steady-state electromechanical**: `motorKV`, `motorR`, `motorI0`, `propTorqueFactor`
   - **Dynamic spool & chirp**: `propInertia` + joint electromechanical refinement across Phase 2 steps & Phase 3 chirp
   - **Battery resistance**: `batInternalR` (pack internal resistance $R_{\text{bat}}$ in Ohms)
   - **Gyro harmonics**: `propHarmonic1Amp` ($2\times$ RPM), `propHarmonic2Amp` ($3\times$ RPM) from `gyroUnfilt` FFT
4. Writes (or overwrites on rerun) `<component>-measured.json` and `<quad>-measured.json` in Pr0Drone's `config/` tree with updated internal `name`, `fileName`, and component references (`buildIn: false`).
5. Runs the real C++ `simitl-replicator.exe` binary on both the base and `-measured` quad configs using the exact recorded `(time, throttle, vbat)` trace.
6. Writes `output/fit_report.png`, `output/fit_summary.json`, `output/sim_before.csv`, and `output/sim_after.csv`.

Useful flags:
- `--noload-bbl <path>` — optional prop-off `.bbl` recording (e.g. 50%/100% throttle) for exact `motorKV` lock (±0.5%)
- `--kv-tol <float>` — allowed ±% `motorKV` deviation around anchor when `--noload-bbl` is omitted (default: `5.0`)
- `--current-scale <auto|float>` — current sensor multiplier; `auto` (default) estimates scale from thrust via momentum theory, or pass a float (e.g. `1.0` if FC current sensor is calibrated)
- `--prop-inch <float>` — propeller diameter in inches for `auto` current scaling (default: parsed from prop name)
- `--prop-pitch <float>` — propeller pitch in inches for forward-flight thrust dropoff `propThrustFactor.{x,y}` (default: `propPitch` config field or parsed from prop name)
- `--suffix <name>` — custom config suffix (default: `measured`)
- `--sim-exe <path>` — path to compiled `simitl-replicator.exe` (default: `build/win/install/bin/simitl-replicator.exe`)
- `--dwell`, `--cycles`, `--chirp` — override if non-default `SYS_ID` waveform timings were used
- `--no-write` — dry run without writing JSONs to Pr0Drone's `config/` folder

### 2. Extrapolate Other Quad Configs From a Measured Anchor

Once you have a thrust-stand-measured quad (e.g. `vtx-slayer-one-4-measured.json`), you can extrapolate the rest of your Pr0Drone fleet using physical scaling laws:

```powershell
# Preview before/after performance & parameter diffs (no files written):
python D:\Code\kwad\simflight\tools\replicator\extrapolate_quads.py `
  --anchor "C:\Users\AJ\AppData\LocalLow\SigSegOwl\pr0p\config\quad\vtx-slayer-one-4-measured.json" `
  --dry-run

# Generate `-extrapolated` quad & component JSON copies for all other built-in quads:
python D:\Code\kwad\simflight\tools\replicator\extrapolate_quads.py `
  --anchor "C:\Users\AJ\AppData\LocalLow\SigSegOwl\pr0p\config\quad\vtx-slayer-one-4-measured.json"
```

Useful flags:
- `--quads <path1> <path2> ...` — extrapolate only specific quad JSONs (omit to process all other built-in quads in the same folder)
- `--suffix <name>` — custom suffix for generated configs (default: `extrapolated`)
- `--anchor-r-pack <float>` — override anchor pack resistance in Ohms (default: `batInternalR` from anchor battery, or `0.023`)
- `--dry-run` — print the before/after table without writing files

What it can realistically extrapolate vs. what it leaves untouched:
- **Reliably extrapolated**:
  - `propPitch`, `propMaxRpm`, `propAFactor` & `propThrustFactor.{x,y,z}`: enforces a physical quadratic static thrust curve ($b = 0$) scaled by $D^4 \cdot (P/D)^{0.65}$, gives `propMaxRpm` $1.28\times$ static RPM headroom, and anchors forward-flight thrust dropoff (`x, y`) to effective pitch speed
  - `propInertia`: decomposes the measured anchor into rotating motor-bell inertia + blade inertia ($c_{\text{blade}} \cdot m_{\text{prop}} R^2$) and recomposes per target motor/prop
  - `propTorqueFactor`: scaled by $D \cdot (P/D)^{0.5}$, bringing electrical Figure of Merit into a realistic `0.45–0.50` range
  - `motorR`: winding resistance scaled by $(KV_{\text{ref}}/KV)^2 \cdot (d_{\text{ref}}/d)^2 \cdot (m_{\text{ref}}/m)$ plus ESC/wiring overhead (`0.045–0.055 Ω`)
  - `batInternalR`: pack internal resistance (Ohms) scaled by $(N_s/4) \cdot (C_{\text{ref}}/C_{\text{mAh}})$ (`0.75×` for 6S+ high-C packs)
  - `propHarmonic1Amp` / `propHarmonic2Amp`: replaces uncalibrated `0.10 / 0.30` placeholders with measured values (preserves already-tuned props)
- **Intentionally left untouched** (not observable from a single static thrust-stand log):
  - `motorKV`, thermal params (`motorRth`, `motorCth`, `motorMaxT`), `motorImbalance`, component masses
  - Frame aerodynamics, `invInertia`, propwash, and frame/gyro noise parameters

### 3. Run `simitl-replicator` Directly (Headless C++ Dyno)

```powershell
# Canonical 12.6s SYS_ID dyno sweep (matches Pr0Drone Dyno.cs):
simitl-replicator.exe --config path\to\quad.json --out dyno.csv

# Replay a recorded (time_s,throttle[,vbat]) trace:
simitl-replicator.exe --config path\to\quad.json --trace trace.csv --single-motor --no-variance --out replay.csv
```

### 4. Verify Rotor Aerodynamics & 8 kHz Performance (`test_rotor_aero.py`)

Runs closed-loop Betaflight SITL regression tests directly against the compiled `libSimITL.dll` / `libSimITL.so` (using a temporary EEPROM copy so the repo stays clean):

```powershell
python D:\Code\kwad\simflight\tools\replicator\test_rotor_aero.py
```

Optional flags:
- `--lib <path>` — override path to `libSimITL.dll` (Windows) or `libSimITL.so` (Linux)
- `--eeprom <path>` — override seed Betaflight EEPROM `.bin`

What it verifies (5.1" 6S 620 g reference quad) and expected values:
- **Horizontal Prop Drag (Rotor H-Force, `C_H = 0.15`, 20 m/s lateral slide):**
  - Tuned to account for Glauert edgewise induced-velocity rolloff and match flight-ID rotor drag ($d_x/m \approx 0.15\text{ s}^{-1}$ at hover; avoids over-braking when leveling out from speed)
  - Idle (~2,070 RPM): `F_lat ≈ 3.95 N` (expected `3.5–4.6 N` — preserves zero-throttle freestyle float)
  - Mid (~17,700 RPM): `F_lat ≈ 6.58 N` (`> 1.5×` idle — natural cornering bite)
  - High (~24,800 RPM): `F_lat ≈ 8.12 N` (`~2.0×` idle, ~1.3 g lateral grip)
- **Negative-Inflow Windmill Brake Drag (`cdDisk = 0.08..0.40`, −15 m/s vertical drop):**
  - Kept moderate so it layers cleanly on top of `frameDragArea.y` without making falls feel parachute-like
  - Disarmed / stopped props (`0 RPM`): `F_drag ≈ 5.05 N` (expected `4.7–5.6 N`, frame + blade planform)
  - Armed idle (~2,000 RPM): `F_drag ≈ 6.20 N` (`+1.15 N` windmill-brake drag over stopped props)
  - Armed low (~9,500 RPM): `F_drag ≈ 6.79 N` (approaching full disk windmill-brake plateau)
- **Trailing-Motor Wake Obscuration (20 m/s forward slide, closed-loop Betaflight PID):**
  - Rear motors (`M0, M2`) spin **`+1,574 RPM` (`+9.2%`)** faster than front motors (`M1, M3`) to hold attitude (expected `+5%` to `+16%`)
- **8 kHz Throughput Benchmark (80,000 steps = 10 s sim):**
  - Typically **~40× real-time** (`~3 µs/step`, checked `> 15× real-time`)
