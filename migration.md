# Betaflight Dependency Architecture & Migration Guide

## Overview

SimITL previously maintained a fork of Betaflight with inline patches plus ~28 shadow/override files (~7,250 LOC) under `extern/betaflightext/` and a hand-maintained ~110-file CMake list in `extern/CMakeLists.txt`. This made catching up with upstream Betaflight slow and error-prone.

SimITL now links **unmodified upstream Betaflight** (tracked via our fork branch `feat/upstreaming` in `extern/betaflight`) behind two strict boundaries while preserving the `SimITL` C ABI (`src/simitl.h`, `src/network/packets.h`, `lib/sharedmem.h`) unchanged:

```
Game Client / Tools (unchanged C ABI: src/simitl.h + packets.h)
        │
  Sim & Physics (C++17: src/sim/)
        │
  Pure-C Stable Bridge (extern/bf_bridge.h + extern/bf_platform/bf_bridge.c)
        │  (no Betaflight C headers leak into C++)
  Platform / Virtual Peripheral Layer (extern/bf_platform/)
        │  - target/target.h    (thin wrapper #including upstream SITL/target.h)
        │  - platform_sim.c     (monotonic clock, EEPROM, PWM VTable, beeper PWM hooks, reset unwind)
        │  - adc_sim.c          (virtual ADC feeding unmodified voltage.c / current.c / battery.c)
        │  - displayport_sim.c  (virtual MAX7456 DisplayPort, 16x30 dual-layer OSD framebuffer)
        │  - dshot_sim.c        (virtual DShot motorVTable_t feeding unmodified dshot.c & dshot_command.c)
        │  - serial_ws.c        (thread-safe WebSocket UART implementing uartOpen() directly)
        │  - link/sitl_win.ld   (PE/COFF .pg_registry linker script for MinGW Windows)
        │
  Unmodified Upstream Betaflight (extern/betaflight -> feat/upstreaming)
        - Source list auto-derived from mk/source.mk + SITL/target.mk via cmake/BetaflightSources.cmake
        - Native USE_BLACKBOX_VIRTUAL (blackbox/blackbox_virtual.c)
        - Native ENABLE_RX_UDP (rxUpdateUdpChannels())
```

---

## How to Bump `extern/betaflight` in the Future

1. Fetch and fast-forward/rebase `feat/upstreaming` inside `extern/betaflight` onto `betaflight/master` (or a release tag):
   ```bash
   git -C extern/betaflight fetch betaflight
   git -C extern/betaflight rebase betaflight/master
   ```
2. Rebuild both targets (`cmake/BetaflightSources.cmake` watches `mk/source.mk`, `SITL.mk`, and `target.mk` via `CMAKE_CONFIGURE_DEPENDS` and automatically picks up added/removed/renamed upstream `.c` files):
   ```bash
   ./build.sh
   ```
3. Verify:
   - Exported `simitl_*` symbols in `libSimITL.so` / `libSimITL.dll` remain unchanged.
   - Boot, 8 kHz gyro / 4 kHz PID lock (`pid_process_denom = 2`), 1 kHz accelerometer rate, UDP RX, DShot telemetry & spin direction commands, virtual ADC battery voltage/current/sag compensation, MAX7456 OSD (`osdFlags = 0x31`), beeper, WebSocket Configurator connection (Motors tab, Motor Direction wizard, OSD tab, CLI save/reboot), and Virtual Blackbox all work cleanly.

---

## Notes & Upstreaming Candidates (`feat/upstreaming`)

Currently **zero patches** are required in `extern/betaflight` — SimITL builds and runs cleanly against unmodified `betaflight/master`. The items below are minor upstreaming candidates worth considering via PRs from `feat/upstreaming` to reduce workarounds in `extern/bf_platform/`:

### 1. Windows PE/COFF Linker Script (`src/platform/SIMULATOR/link/sitl.ld`)
- **Issue**: Upstream changed `sitl.ld` from `INSERT AFTER .text;` to `INSERT BEFORE .fini_array;`. `.fini_array` is an ELF-only section, causing MinGW (`x86_64-w64-mingw32-ld`) links to fail with `.fini_array not found for insert`.
- **Current workaround**: `src/CMakeLists.txt` uses [extern/bf_platform/link/sitl_win.ld](extern/bf_platform/link/sitl_win.ld) (`INSERT AFTER .text;`) when `WIN32` is set, and upstream `sitl.ld` on Linux.
- **Upstream PR idea**: Provide a separate `sitl_win.ld` or conditional section placement for PE/COFF targets in `src/platform/SIMULATOR/link/`.

### 2. Scheduler Overrun Recovery on 1-cycle/µs Clocks (`src/main/scheduler/scheduler.c`)
- **Issue**: Around line 529 of `src/main/scheduler/scheduler.c`, when `schedLoopRemainingCycles < -desiredPeriodCycles`, overrun recovery computes:
  ```c
  nextTargetCycles += desiredPeriodCycles * (1 + (schedLoopRemainingCycles / -desiredPeriodCycles));
  schedLoopRemainingCycles = cmpTimeCycles(nextTargetCycles, nowCycles);
  ```
  Because `lastTargetCycles` is not updated unless `schedLoopRemainingCycles < schedLoopStartCycles`, on a 1 cycle/µs clock where `schedLoopStartMinCycles == 1` (`SCHED_START_LOOP_MIN_US = 1`), the resulting `schedLoopRemainingCycles` always falls in `[1, desiredPeriodCycles]`, which is never `< 1`. Once a sleep or overrun skips more than one gyro cycle, `TASK_GYRO`, `TASK_PID`, and `rxFrameCheck()` can permanently stall.
- **Current workaround**: `bf_bridge.c` temporarily widens `schedLoopStartCycles` to `clockMicrosToCycles(getTask(TASK_GYRO)->attribute->desiredPeriodUs) + 1` for a single tick after init or runtime sleeps (`needSchedulerRelock`) so `scheduler()` immediately re-locks `lastTargetCycles` without patching `scheduler.c`.
- **Upstream PR idea**: Update `lastTargetCycles` during overrun recovery or use `<= schedLoopStartCycles` / avoid adding `+ 1` full extra period when `schedLoopRemainingCycles` is already aligned (`0`), so discrete-step/1-cycle-per-µs simulators recover cleanly.

### 2b. Virtual Gyro and Accelerometer Sample Rates (`src/main/sensors/gyro_init.c`)
- **Behavior**: Upstream `gyro_init.c` assigns `VIRTUAL_GYRO_SAMPLE_RATE_HZ` to both `gyroSampleRateHz` and `accSampleRateHz` when `gyroHardware == GYRO_VIRTUAL` (instead of falling through to `gyroSetSampleRate()`, which used `8000 Hz` gyro and `1000 Hz` accelerometer).
- **Reason for SimITL override**: `Sim::simStep()` steps physics and the virtual clock at `8 kHz` (`125 us`). Setting `VIRTUAL_GYRO_SAMPLE_RATE_HZ` to `4000` halved gyro sampling to `4 kHz` and halved PID rate to `2 kHz` on EEPROM configs with `pid_process_denom = 2`. Setting `VIRTUAL_GYRO_SAMPLE_RATE_HZ` to `8000` and `TASK_GYROPID_DESIRED_PERIOD` to `125` in `extern/bf_platform/target/target.h` restores `8 kHz` gyro sampling (`4 kHz` PID at denom `2`, `8 kHz` PID at denom `1`).
- **Two-pass scheduler dispatch at 8 kHz**: In upstream `scheduler.c`, when `TASK_GYRO` runs on a tick where `nowCycles == nextTargetCycles`, `lastTargetCycles` updates to `nextTargetCycles` while `nextTargetCycles` stays unchanged for the rest of that call. The non-realtime guard (`schedLoopRemainingCycles > CHECK_GUARD_MARGIN_US`) then sees `0 > 2` (false) and skips all non-realtime tasks (`RX`, `ACC`, `ATTITUDE`, `OSD`, `SERIAL`, `BATTERY`, `BEEPER`). When the gyro period equals the `125 us` step, a single `scheduler()` call per step permanently starves non-realtime tasks. Calling `scheduler()` a second time at the same virtual timestamp in `bf_bridge.c` (when `simitlSleepTimer == 0`) matches real hardware's `while (true) scheduler();` loop: the second call sees `schedLoopRemainingCycles == 125`, skips `TASK_GYRO`, and dispatches one pending non-realtime task.
- **Accelerometer rate decoupling**: Because upstream ties `accSampleRateHz` to `VIRTUAL_GYRO_SAMPLE_RATE_HZ`, `applyPostInitTweaks()` in `extern/bf_platform/bf_bridge.c` resets `gyro.accSampleRateHz` and `acc.sampleRateHz` to `1000 Hz`, rebuilds the accelerometer low-pass filter via `accInitFilters()`, and reschedules `TASK_ACCEL` to `1000 Hz`. This prevents `TASK_ACCEL` and `TASK_ATTITUDE` from running at `8 kHz` while keeping accelerometer filtering and jerk scaling accurate.

### 3. Hosted / Non-ARM `build/atomic.h` Guard for `USE_DSHOT` on SIMULATOR
- **Issue**: Enabling `USE_DSHOT` on `SIMULATOR` compiles `drivers/dshot.c`, which includes `build/atomic.h`. `src/platform/SIMULATOR/include/platform/platform.h` does not currently define `PLATFORM_CUSTOM_BASEPRI_NB` or no-op `__get_BASEPRI` / `__set_BASEPRI*` helpers.
- **Current workaround**: Defined in [extern/bf_platform/target/target.h](extern/bf_platform/target/target.h).
- **Upstream PR idea**: Add the hosted no-op BASEPRI inline stubs + `#define PLATFORM_CUSTOM_BASEPRI_NB` to `src/platform/SIMULATOR/include/platform/platform.h` so any `SIMULATOR` target can enable `USE_DSHOT`.

### 4. Configurator Support for `OSD_FLAGS_OSD_HARDWARE_FB_OSD` vs `USE_MAX7456`
- **Observation**: Upstream `ENABLE_FB_OSD` (`io/displayport_fb_osd.c`) provides a very clean HAL (`drivers/fb_osd_impl.h`), but `MSP_OSD_CONFIG` reports `OSD_FLAGS_OSD_HARDWARE_FB_OSD` (`1 << 2`) and `MSP_BOARD_INFO` reports `boardType = 0`. Current Betaflight Configurator builds expect `OSD_FLAGS_OSD_HARDWARE_MAX_7456` (`1 << 4`) or `OSD_FLAGS_OSD_MSP_DEVICE` (`1 << 6`) to render the OSD tab.
- **Current approach**: SimITL uses `USE_MAX7456` with [extern/bf_platform/displayport_sim.c](extern/bf_platform/displayport_sim.c) implementing `max7456DisplayPortInit()` (and a 1-line `spiDeviceByInstance()` stub in `platform_sim.c`), which compiles cleanly against unmodified `cli/settings.c` and `pg/max7456.c` and works with all Configurator versions. Once Configurator broadly supports `FB_OSD`, switching back is a trivial swap.

### 5. `dshotStreamingCommandsAreEnabled()` Boot Timestamp `millis() == 0`
- **Observation**: `drivers/dshot_command.c` checks `motorGetMotorEnableTimeMs() && (cmpTimeMs(millis(), motorGetMotorEnableTimeMs()) > DSHOT_PROTOCOL_DETECTION_DELAY_MS)`. If a simulated clock starts at `0`, `motorEnable()` during `initPhase3()` stores `0`, which is treated as falsy ("never enabled") and permanently blocks `ARMING_DISABLED_BOOT_GRACE_TIME`.
- **Current workaround**: `simitlMicrosPassed` initializes to `1000` (`1 ms`) and advances directly during `initPhase1/2/3()`.
