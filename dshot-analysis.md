# DShot Support Analysis for SimITL

Goal: make DShot appear fully functional to the Betaflight Configurator over MSP, without
modeling a real DShot ESC. The simulation already provides RPM, temperature, current and
voltage per motor (`SimState::motorsState[]`, `SimState::batteryState`), so all telemetry
data is available from the sim.

Decisions confirmed with the user:

1. **Full `USE_DSHOT` for SITL** — ARM-specific code is mocked in the SimITL override layer
   (betaflightext), which is the existing mechanism to override Betaflight functionality.
   The internal fake-PWM motor math is reused: the sim still receives a 0..1 PWM value.
2. **All DShot variants supported** (DShot150, DShot300, DShot600, ProShot1000). The fake driver is
   protocol-generic anyway, so supporting all variants avoids any SITL-specific protocol clamp in
   upstream `config.c` (no `#ifdef SITL` edit needed there).
3. **All DShot commands are handled**: beep is mapped to the existing sim beeper
   (`systemBeep` → `BF::getBeeper` → `simState.beep`), motor direction commands are
   accepted and tracked.
4. **EDT data is exposed only when `dshot_edt` is ON** (real-BF behavior). The
   arm-time `DSHOT_CMD_EXTENDED_TELEMETRY_ENABLE` path in `fc/core.c` is compiled out
   (guarded by `USE_ESC_SENSOR`), so the fake decides via `motorConfig().dev.useDshotEdt`.
   Note: `MSP_MOTOR_TELEMETRY` voltage is scaled as `telemetryData[VOLTAGE] >> 2`, so the
   fake stores `centiVolt << 2`. This makes the configurator display correct volts but the
   CLI `dshot` command (which prints `value / 4` V) will read ~100x too high — accepted.
5. **No `build/atomic.h` shadow** — upstream `drivers/dshot.c` is the only compiled file
   that includes it, and it is replaced by the shadow. The file is not created.

---

## 1. Current state (findings)

### 1.1 Why DShot is disabled today

- `extern/betaflight/src/main/target/common_pre.h:53`
  ```c
  #if !defined(CLOUD_BUILD) && !defined(SITL)
  #define USE_DSHOT
  #endif
  ```
  DShot is intentionally switched off for SITL builds.
- Consequently `common_post.h` also drops `USE_DSHOT_TELEMETRY`, `USE_DSHOT_BITBANG`,
  `USE_DSHOT_TELEMETRY_STATS`, `USE_ESC_SENSOR` and `USE_RPM_LIMIT`/`USE_DYN_IDLE`.
- `drivers/dshot.c` compiles to an empty translation unit (`#ifdef USE_DSHOT` guard).
- The SITL motor driver (`betaflightext/.../target/simITL/target.c`) exposes a PWM-style
  motor VTable and ignores the protocol field. Selecting a DShot protocol in the
  configurator therefore ends in `motorNullDevInit()`:
  - `MSP_ARMING_CONFIG` reports problem bit `PROBLEM_MOTOR_PROTOCOL_DISABLED`,
  - motors do not spin,
  - `MSP_MOTOR_TELEMETRY` always reports rpm 0,
  - `MSP2_SEND_DSHOT_COMMAND` is not compiled in at all.

### 1.2 What enabling `USE_DSHOT` pulls in (and what breaks on x86)

| Component | Status on SITL today | Problem when enabled |
|---|---|---|
| `drivers/dshot.c` | compiled, empty | uses `build/atomic.h` (`ATOMIC_BLOCK`, ARM `BASEPRI` asm) -> must be mocked |
| `drivers/dshot_command.c` | **not in CMake** | must be added (or shadowed) |
| `dshotPwmDevInit()` | not implemented anywhere in this repo (per-MCU driver in real BF) | must be implemented (SITL fake) |
| `USE_DSHOT_BITBANG` | off | must stay off (DMA/bitbang decode code, would not compile) |
| `USE_DSHOT_DMAR` | off | keep off (only affects burst setting + validation) |
| `USE_ESC_SENSOR` | off (undef'd by common_post) | with `USE_DSHOT` on, `common_post.h` *keeps* it -> must be undef'd again in the SITL target, otherwise `esc_sensor.c` compiles and references UART/timer hardware APIs |
| `USE_RPM_LIMIT` | off | only defined by `common_pre.h` under `#ifdef USE_DSHOT_TELEMETRY`; because of header order it stays off for SITL (verified), no action needed |
| `fc/core.c` arming check | - | `if (useDshotTelemetry && !isDshotTelemetryActive())` disables arming (`ARMING_DISABLED_DSHOT_TELEM`) -> fake telemetry must be reported active |
| `msp.c` `MSP_MOTOR_TELEMETRY` | dshot branch compiled out | compiled in; reads `dshotTelemetryState`/`getDshotRpm()` -> our fake must feed them |
| `msp.c` `MSP2_SEND_DSHOT_COMMAND` | compiled out | compiled in; needs `dshotCommandWrite()` |
| `config.c` validation | dshot blocks compiled out | loops are fine; `USE_PID_DENOM_CHECK` is not defined for SITL -> no F4-style `pid_process_denom` bump; the unguarded `motorUpdateRestriction` switch works for all DShot variants at the 4 kHz SITL loop (DShot150+bidir raises denom to 2, real-BF behavior — see 2.4) |
| `pg/motor.c` defaults | with `USE_DSHOT` on and no `DEFAULT_MOTOR_DSHOT_SPEED`, the default protocol becomes `MOTOR_PROTOCOL_DSHOT600` | leave it: stock DShot600 default is what we want (2.4) |
| `blackbox.c`, `osd.c`, `osd_elements.c`, `cli.c` | dshot blocks compiled out | compile in; all symbols they need (`getDshotRpm*`, `dshotTelemetryState`, `useDshotTelemetry`, `dshotDMAHandlerCycleCounters`, `readDoneCount`, `inputStampUs`) must be provided by the fake driver |

### 1.3 Header include order (important for the design)

`platform.h` includes, in this order:
`target/common_pre.h` -> `platform/platform.h` -> `target.h` (simITL) -> `target/common_post.h`

Because `target.h` runs *after* `common_pre.h` but *before* `common_post.h`, we can do all
`#define`s and `#undef`s in the simITL `target.h` **without touching `common_pre.h`**:

- define `USE_DSHOT`, `USE_DSHOT_TELEMETRY`, `USE_DSHOT_TELEMETRY_STATS` (the `#ifdef
  USE_DSHOT` blocks in `common_pre.h` have already been evaluated, so nothing else is
  implicitly enabled),
- explicitly `#undef USE_DSHOT_BITBANG`, `#undef USE_DSHOT_DMAR`, `#undef USE_ESC_SENSOR`,
  `#undef USE_ESC_SENSOR_INFO`, `#undef USE_ESC_SENSOR_TELEMETRY`,
- deliberately **no** `DEFAULT_MOTOR_DSHOT_SPEED` define (stock DShot600 default, see 2.4).

Also: `betaflightext/src/main` is the **first** include directory, so a file
`betaflightext/src/main/build/atomic.h` shadows the upstream ARM one.

---

## 2. Design: fake DShot driver

### 2.1 Principle

- Betaflight thinks it runs a real bidirectional DShot ESC stack (protocol, endpoints,
  MSP telemetry, commands, OSD/blackbox/CLI).
- The hardware layer is replaced by a fake DShot device (new `dshotPwmDevInit`) that:
  - maps DShot output values (0..2047) back to the **same 0..1000 `motorsPwm` scale** the
    sim already consumes (bf.cpp divides by 1000 -> pwm 0..1; disarmed
    `DSHOT_CMD_MOTOR_STOP` -> 0), i.e. the sim physics is untouched,
  - feeds **sim RPM/temp/voltage/current** into the standard `dshotTelemetryState` so all
    existing consumers (MSP, OSD, blackbox, arming check) work unmodified.
- No real DShot waveform, no bit-banging, no timers/DMA.

### 2.2 Telemetry pipeline

```
physics (sim thread) -> SimState.motorsState[].rpm/temp/current, batteryState
        |
        v  Bf::update() every scheduler tick
simitlDshotSetTelemetry(i, rpm, tempC, voltageV, currentA)   [bf.cpp]
        |
        v  cached in fake driver
vTable->decodeTelemetry()  (called by motorWriteAll each loop)
        |
        v
dshotTelemetryState.motorState[i]: eRPM flag (+ extended flags when dshot_edt on)
        |
        v
MSP_MOTOR_TELEMETRY / OSD ESC RPM / blackbox / arming check  (all unmodified upstream code)
```

Key consequences:

- `getDshotRpm(i)` returns the mechanical sim RPM (like real BF: erpm / polePairs).
- `isDshotTelemetryActive()` returns true once the first frames arrive -> the
  `ARMING_DISABLED_DSHOT_TELEM` check in `fc/core.c` stays satisfied.
- eRPM for `getDshotErpm()`/blackbox: `rpm * motorPoleCount / 2`, clamped to uint16.
- Extended telemetry values are stored so that `MSP_MOTOR_TELEMETRY` displays correct
  numbers:
  - temperature: raw °C (0..255), clamp 0 when frozen/negative data,
  - current: `A * 100` (0.01 A per unit, per the MSP field comment),
  - voltage: `centiVolt << 2` (msp.c does `telemetryData[VOLTAGE] >> 2`),
  - invalid packets: `getDshotTelemetryMotorInvalidPercent()` returns 0 (100% valid).
  (Exact unit mappings must be verified numerically against the configurator during
  implementation.)

### 2.3 DShot commands

`MSP2_SEND_DSHOT_COMMAND` is compiled in and handled by a simplified SITL
`dshot_command.c` shadow (see file list):

| Command | Fake behavior |
|---|---|
| `DSHOT_CMD_BEACON1..5` | `systemBeep(true)` for ~150 ms (then off via the per-loop update hook); the existing sim beeper path (`BF::getBeeper` -> `simState.beep` -> game client) is reused. Extensible later to multi-beep sequences. |
| `DSHOT_CMD_SPIN_DIRECTION_1/2/NORMAL/REVERSED` | accepted, recorded per-motor direction state (no sim effect yet; can later be wired to physics motor sign) |
| `DSHOT_CMD_3D_MODE_ON/OFF` | accepted, recorded |
| `DSHOT_CMD_SAVE_SETTINGS` | no-op ack (settings persist anyway) |
| `DSHOT_CMD_EXTENDED_TELEMETRY_ENABLE/DISABLE` | toggles the extended telemetry flags in `dshotTelemetryState` (temp/voltage/current become visible in MSP). The fake also gates EDT data on `motorConfig().dev.useDshotEdt != DSHOT_EDT_OFF` (real-BF behavior; the arm-time EDT_ENABLE path is compiled out) |
| `DSHOT_CMD_MOTOR_STOP`, others | no-op |

Blocking and inline command types are both accepted; `dshotCommandIsProcessing()` /
`dshotCommandQueueEmpty()` / `dshotCommandGetCurrent()` /
`dshotCommandOutputIsEnabled()` / `dshotStreamingCommandsAreEnabled()` are provided so
`fc/core.c` (spin direction on arm) and `io/beeper.c` (beacon on rx-loss etc.) link and
behave.

### 2.4 Protocol support: all DShot variants, no upstream clamp

- The fake driver is protocol-generic: `dshotInitEndpoints` / `dshotConvertFromExternal` /
  `dshotConvertToExternal` use the standard `DSHOT_MIN_THROTTLE`/`DSHOT_MAX_THROTTLE` math,
  identical for DShot150/300/600/ProShot1000. The configurator can select any DShot protocol
  exactly like on real hardware.
- Fresh eeprom defaults to **DShot600** (Betaflight's stock default in `pg/motor.c` when
  `USE_DSHOT` is defined and no `DEFAULT_MOTOR_DSHOT_SPEED` override exists - we deliberately
  do **not** define it). Older eeproms keep their stored protocol (PWM/Multishot/...).
- No `config.c` change, no `#ifdef SITL` protocol clamp anywhere.
- Note: with all variants enabled, `config.c`'s unguarded `motorUpdateRestriction` logic is
  active for DShot (real-BF behavior). At the SITL 4 kHz loop (250 µs) this only matters for
  **DShot150 + bidirectional DShot**: the restriction doubles to 500 µs and `pid_process_denom`
  is raised to 2 (2 kHz PID loop), exactly as on real hardware. DShot300 (100 µs) and
  DShot600/ProShot1000 (31 µs) leave the loop untouched. This is correct simulation behavior,
  not a defect; the `USE_PID_DENOM_CHECK`-guarded F4 workaround is not compiled on SITL.

---

## 3. Necessary changes (file by file)

### 3.1 New files (betaflightext = override layer)

| File | Content |
|---|---|
| `extern/betaflightext/src/main/drivers/dshot.c` | Shadow of upstream `drivers/dshot.c`, implementing the whole `dshot.h` API for SITL: `dshotInitEndpoints`, `dshotConvertFromExternal/ToExternal` (real DShot math), `prepareDshotPacket`, `useDshotTelemetry` (unconditional, replaces `target.c`), `dshotMotorCount` (unconditional), `dshotTelemetryState` + `dshotTelemetryQuality` + `dshotDMAHandlerCycleCounters`/`readDoneCount`/`inputStampUs` stubs, `initDshotTelemetry`, `updateDshotTelemetry` (beep-off timer + telemetry housekeeping, incl. `maxTemp`), all `getDshotRpm*`/`getMotorFrequencyHz`/`getMinMotorFrequencyHz`/`getDshotErpm` getters (sim-backed), `isDshotMotorTelemetryActive`, `isDshotTelemetryActive`, `dshotCleanTelemetryData`, `getDshotSensorData`, `erpmToRpm`, stats functions, `validateAndfixMotorOutputReordering` (must stay **unguarded**, `config.c:520` uses it), `isDshotBitbangActive` (returns false), and **`dshotPwmDevInit()`** installing the fake VTable. Also exposes `simitlDshotSetTelemetry()` (see 3.4). |
| `extern/betaflightext/src/main/drivers/dshot_command.c` | Shadow of upstream `dshot_command.c`, simplified: immediate execution of commands, no timing queue; beacon -> sim beeper; direction/3D state stored; all queue API functions provided (see 2.3). |

Fake DShot VTable (= the old PWM VTable from `target.c`, adapted):

- `postInit` null, `convertExternalToMotor`/`convertMotorToExternal` = `dshotConvert*`
  (real 1000..2000 <-> 0..2047 mapping, so the configurator sees genuine DShot values),
- `enable`/`disable`/`isMotorEnabled` as before,
- `write`/`writeInt`: `motorsPwm[i] = clamp((value - DSHOT_MIN_THROTTLE) * 1000 / DSHOT_RANGE, 0, 1000)`
  — DShot command values (< `DSHOT_MIN_THROTTLE`) map to 0. **The sim-facing scale is
  unchanged**, bf.cpp keeps `motorsPwm / 1000` -> pwm 0..1,
- `updateComplete` no-op, `shutdown` no-op, `requestTelemetry` no-op,
  `decodeTelemetry` -> copy cached sim telemetry into `dshotTelemetryState` (2.2),
  `telemetryWait` returns false, `isMotorIdle` returns true when motor output <
  `DSHOT_MIN_THROTTLE` (needed by the command queue in the unmodified parts),
  `getMotorIO` -> IO_NONE.

### 3.2 Changed files (betaflightext, no upstream edits)

| File | Change |
|---|---|
| `extern/betaflightext/src/main/target/simITL/target.h` | Add DShot feature block (order matters, see 1.3): `#define USE_DSHOT`, `#define USE_DSHOT_TELEMETRY`, `#define USE_DSHOT_TELEMETRY_STATS`, `#undef USE_DSHOT_BITBANG`, `#undef USE_DSHOT_DMAR`, `#undef USE_ESC_SENSOR`, `#undef USE_ESC_SENSOR_INFO`, `#undef USE_ESC_SENSOR_TELEMETRY`. No `DEFAULT_MOTOR_DSHOT_SPEED` define (stock DShot600 default, see 2.4).
| `extern/betaflightext/src/main/target/simITL/target.c` | Remove `bool useDshotTelemetry = false;` (now owned by `drivers/dshot.c`). The PWM VTable and `motorPwmDevInit` stay untouched for non-DShot protocols. |

Note: no `build/atomic.h` shadow is created (decision 5) — nothing in the build includes it once upstream `dshot.c` is removed.
| `extern/CMakeLists.txt` | Remove `drivers/dshot.c` from `BETAFLIGHT_SOURCES`; add `betaflightext/src/main/drivers/dshot.c` and `betaflightext/src/main/drivers/dshot_command.c` to the extensions list. Upstream `drivers/dshot.h`/`dshot_command.h` headers remain in use (include path `betaflight/src/main`). |

### 3.3 Minimal upstream edits (guarded `#ifdef SITL`)

**No upstream Betaflight edits are required.**

| File | Change |
|---|---|
| `extern/betaflight/src/main/drivers/motor.c` | **No change required** — with `USE_DSHOT` defined, the existing `motorDevInit()` already routes DShot protocols to `dshotPwmDevInit()` and `motorInitEndpoints()` to `dshotInitEndpoints()`. |
| `extern/betaflight/src/main/config/config.c` | **No change required** — all DShot protocols are supported by the generic fake driver (2.4), so no SITL clamp is needed. |

### 3.4 SimITL side (src/)

| File | Change |
|---|---|
| `extern/sitl.h` | Add prototype in the `extern "C"` block: `void simitlDshotSetTelemetry(uint8_t index, float rpm, float tempDegC, float voltageV, float currentA);` |
| `src/sim/bf.cpp` | In `BF::update()`, per motor: `simitlDshotSetTelemetry(i, motorsState[i].rpm, motorsState[i].temp, batteryState.batVoltageSag, motorsState[i].current)` (cheap; the fake driver ignores it unless bidir DShot is enabled). |

No changes to `physics.cpp`, `sim.cpp`, `state.h` or the client lib — the existing
`motorsPwm -> pwm 0..1` handoff is preserved.

---

## 4. What the user will see (acceptance criteria)

With the configurator connected to SimITL:

1. **Settings tab**: motor protocol shows DShot600 by default (fresh eeprom); DShot150/300/600/
   ProShot1000 are all selectable and all keep the motors working after save/reboot.
2. **Motors tab**: master/test sliders spin the sim motors; `MSP_MOTOR` reports DShot
   values (0..2047 scale); enabling *Bidirectional DShot* makes the ESC telemetry panel
   show live RPM with 100% valid packets; with *dshot_edt* additionally ON it also shows
   temperature, current and voltage from the sim.
3. **Beep button** (MSP2_SEND_DSHOT_COMMAND beacon): SimITL beeper fires
   (`simState.beep` -> game client), even while disarmed.
4. **Motor direction test**: commands accepted/acked, direction state recorded (no motor
   effect; extension point).
5. **Arming**: no `ARMING_DISABLED_DSHOT_TELEM` when bidir DShot is on.
6. **OSD**: ESC RPM/temp elements display sim values (bonus, comes free via
   `USE_DSHOT_TELEMETRY`).
7. **Regression**: switching back to PWM/Multishot/Oneshot behaves exactly as before.

## 5. Verification plan

1. Build: `./setup.sh && ./build.sh` (Linux first; then Windows toolchain).
2. Unit-level: `nm` on `libsitl.a` — `dshotPwmDevInit`, `getDshotRpm`,
   `dshotCommandWrite` present; upstream `dshot.c`/`dshot_command.c` no longer in the
   archive.
3. Run SimITL + `tools/simitl-tester` (or Betaflight Configurator):
   - `MSP_ADVANCED_CONFIG` shows the selected DShot protocol (DShot600 on fresh eeprom),
   - arm -> `MSP_MOTOR` values 48..2047 while throttle up, `simState.motorsState.pwm`
     stays 0..1,
   - enable bidir DShot -> `MSP_MOTOR_TELEMETRY` rpm tracks sim rpm; temp/current/voltage
     plausible,
   - `MSP2_SEND_DSHOT_COMMAND` beacon -> beep flag toggles, direction commands acked,
   - check `simitl-tester` output for unexpected MSP errors.
4. Numerically verify the voltage/current unit conversion against the configurator
   display (2.2) and adjust the stored scaling if needed.

## 6. Deliberately not modeled (out of scope)

- Real DShot signal generation, timing, GCR encoding, checksums on the wire.
- ESC direction/settings persistence (state kept in RAM only).
- RPM filter / dynamic idle / rpm limiter (`USE_RPM_FILTER`, `USE_DYN_IDLE`,
  `USE_RPM_LIMIT` stay off; `USE_ESC_SENSOR` stays off).
- Multi-tone beep sequences (single beep per command initially; queue extension point
  exists).

## 7. Risks / notes

- **Header ordering** is the subtle part: all DShot defines/undefs must live in the SITL
  `target.h` (runs after `common_pre.h`, before `common_post.h`). Do not add them to
  `common_pre.h`.
- `dshotTelemetryState` voltage scaling (`>> 2` in `msp.c`) is counter-intuitive;
  decision: store `centiVolt << 2` (configurator-correct). Verify with a known battery
  voltage (e.g. 16.8 V) in the configurator. Accepted side effect: the CLI `dshot`
  command prints voltage ~100x too high (cli.c expects raw 0.25 V steps).
- The arming telemetry check requires `isDshotTelemetryActive()` to be true once frames
  are fed; ensure `decodeTelemetry` sets the eRPM telemetry flag even at 0 rpm.
- `dshot_command.c` (upstream) is compiled by `mixer.c`-adjacent callers only via symbols
  we provide; keeping the simplified shadow avoids the timing/queue complexity of the
  upstream 358-line version.
- DShot150 + bidirectional DShot raises `pid_process_denom` to 2 via `config.c`'s unguarded
  `motorUpdateRestriction` logic (real-BF behavior, see 2.4). Verify the sim still behaves
  correctly at the resulting 2 kHz PID loop; if it is ever undesirable, pinning the default
  protocol with `DEFAULT_MOTOR_DSHOT_SPEED` in the SITL target restricts the default but not
  the user-selectable set.
