/*
 * Pure-C bridge between SimITL (C++17) and Betaflight internals (GNU C).
 *
 * Isolates C++ completely from Betaflight headers and applies all SimITL
 * runtime adjustments (task rates, non-blocking reboot unwind, beeper PWM
 * fallback, arming-flag hygiene) cleanly without modifying upstream files.
 */

#include <math.h>
#include <setjmp.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

#include "platform.h"

#include "build/debug.h"
#include "cli/cli.h"
#include "cli/settings.h"
#include "common/maths.h"
#include "common/printf_serial.h"
#include "common/time.h"
#include "config/feature.h"
#include "drivers/accgyro/accgyro_virtual.h"
#include "drivers/barometer/barometer_virtual.h"
#include "drivers/sound_beeper.h"
#include "drivers/system.h"
#include "drivers/time.h"
#include "fc/init.h"
#include "fc/runtime_config.h"
#include "fc/tasks.h"
#include "flight/imu.h"
#include "io/gps.h"
#include "io/gps_virtual.h"
#include "pg/beeper_dev.h"
#include "pg/gps.h"
#include "pg/pg.h"
#include "rx/rx.h"
#include "scheduler/scheduler.h"
#include "sensors/acceleration.h"
#include "sensors/battery.h"
#include "sensors/current.h"
#include "sensors/gyro.h"
#include "sensors/sensors.h"

#include "adc_sim.h"
#include "dshot_sim.h"
#include "displayport_sim.h"
#include "platform_sim.h"
#include "serial_ws.h"

#include "../bf_bridge.h"

static const float GYRO_SCALE = 16.4f;
static const float RAD2DEG = 180.0f / 3.14159265358979323846f;
static const float ACC_SCALE = 256.0f / 9.80665f;
static const uint16_t SIM_ACC_SAMPLE_RATE_HZ = 1000u;

// Standard ISA sea-level pressure and lapse constants (inverse of pressureToAltitude).
static const double ISA_SEA_LEVEL_PRESSURE_PA = 101325.0;
static const double ISA_ALTITUDE_LAPSE_PER_M = 2.25577e-5;
static const double ISA_PRESSURE_EXPONENT = 5.25588;
static const float BARO_NOISE_AMPLITUDE_PA = 1.5f;
static const uint32_t GPS_MSP_UPDATE_INTERVAL_MS = 100u;

static uint16_t rcDataCache[SIMULATOR_MAX_RC_CHANNELS];
static bool initialized = false;
static bool needSchedulerRelock = false;
static uint32_t baroNoiseState = 0x12345678u;
static uint32_t nextMspGpsUpdateMs = 0u;

// Exposed by upstream scheduler/scheduler.c
extern int32_t schedLoopStartCycles;

static void runBetaflightInit(void)
{
    simitlSetInitializing(true);
#if SERIAL_PORT_COUNT > 0
    printfSerialInit();
#endif
    systemInit();
    initPhase1();
    initPhase2();
    initPhase3();
    simitlSetInitializing(false);
    needSchedulerRelock = true;
}

static void applyPostInitTweaks(void)
{
    // Keep RX and OSD responsive in lockstep simulation without patching fc/tasks.c.
    rescheduleTask(TASK_RX, TASK_PERIOD_HZ(125));
#ifdef USE_OSD
    rescheduleTask(TASK_OSD, TASK_PERIOD_HZ(60));
#endif

    // Upstream gyro_init.c sets accSampleRateHz equal to VIRTUAL_GYRO_SAMPLE_RATE_HZ (8 kHz).
    // Restore the standard 1 kHz accelerometer rate so TASK_ACCEL, TASK_ATTITUDE,
    // accInitFilters(), and jerk calculation match real hardware and pre-bump behavior.
#ifdef USE_ACC
    if (sensors(SENSOR_ACC)) {
        gyro.accSampleRateHz = SIM_ACC_SAMPLE_RATE_HZ;
        acc.sampleRateHz = SIM_ACC_SAMPLE_RATE_HZ;
        accInitFilters();
        rescheduleTask(TASK_ACCEL, TASK_PERIOD_HZ(SIM_ACC_SAMPLE_RATE_HZ));
    }
#endif

    // Ensure legacy EEPROM configs with beeper_frequency = 0 still route
    // through platform pwmWriteBeeper() / pwmToggleBeeper().
#ifdef USE_BEEPER
    if (beeperDevConfig()->frequency == 0) {
        beeperDevConfigMutable()->frequency = BEEPER_PWM_HZ;
        beeperInit(beeperDevConfig());
    }
#endif

    // Ensure UDP RX channel feed works even if an older EEPROM disabled FEATURE_RX_UDP
#if ENABLE_RX_UDP
    if (!featureIsEnabled(FEATURE_RX_UDP)) {
        featureEnableImmediate(FEATURE_RX_UDP);
        rxInit();
    }
#endif

    // Ensure GPS uses a simulator-fed provider when FEATURE_GPS is active.
    // Keep GPS_VIRTUAL and GPS_MSP untouched; convert serial providers (UBLOX/NMEA)
    // that have no virtual UART in SimITL to GPS_VIRTUAL.
#if defined(USE_GPS) && defined(USE_VIRTUAL_GPS)
    if (featureIsEnabled(FEATURE_GPS)) {
        const gpsProvider_e provider = gpsConfig()->provider;
        if (provider != GPS_VIRTUAL && provider != GPS_MSP) {
            gpsConfigMutable()->provider = GPS_VIRTUAL;
            gpsInit();
        }
    }
    nextMspGpsUpdateMs = 0u;
#endif

    // Clear any battery-continue mAh offset after re-init
#ifdef USE_BATTERY_CONTINUE
    setMAhDrawn(0);
#endif

    // Seed Betaflight RTC from host UTC clock if not yet set (e.g. for OSD clock & Blackbox dates)
#ifdef USE_RTC_TIME
    if (!rtcHasTime()) {
        const time_t nowSec = time(NULL);
        if (nowSec > 0) {
            const rtcTime_t nowRtcMs = (rtcTime_t)nowSec * 1000;
            rtcSet(&nowRtcMs);
        }
    }
#endif

    // Clear CLI mode after re-init
    cliMode = 0;
}

void bf_bridge_set_eeprom_filename(const char *filename)
{
    simitlSetEepromFileName(filename);
}

void bf_bridge_init(void)
{
    runBetaflightInit();
    applyPostInitTweaks();
    bf_bridge_verify_cli_pgs();
    initialized = true;
}

void bf_bridge_reset_rc(void)
{
    for (int i = 0; i < SIMULATOR_MAX_RC_CHANNELS; i++) {
        rcDataCache[i] = 1000u;
    }
#if ENABLE_RX_UDP
    rxUpdateUdpChannels(rcDataCache, SIMULATOR_MAX_RC_CHANNELS);
#endif
}

void bf_bridge_reset_battery(void)
{
    if (!initialized) {
        return;
    }

    // Sync ibatLastServiced to the current virtual time before zeroing the meters.
    // The second call with the same timestamp has lastUpdateAt == 0, so it copies
    // the reset mAh value (0) into battery.c without integrating any old current.
    const timeUs_t nowUs = micros();
    batteryUpdateCurrentMeter(nowUs);

    currentMeterADCInit();
#ifdef USE_VIRTUAL_CURRENT_METER
    currentMeterVirtualInit();
#endif
#ifdef USE_ESC_SENSOR
    currentMeterESCInit();
#endif
#ifdef USE_MSP_CURRENT_METER
    currentMeterMSPInit();
#endif
#ifdef USE_BATTERY_CONTINUE
    setMAhDrawn(0);
#endif

    batteryUpdateCurrentMeter(nowUs);
}

void bf_bridge_set_rc(const float channels[BF_BRIDGE_RC_CHANNELS])
{
    for (int i = 0; i < BF_BRIDGE_RC_CHANNELS; i++) {
        int val = (int)lrintf(1500.0f + channels[i] * 500.0f);
        rcDataCache[i] = (uint16_t)constrain(val, 885, 2115);
    }
#if ENABLE_RX_UDP
    rxUpdateUdpChannels(rcDataCache, SIMULATOR_MAX_RC_CHANNELS);
#endif
}

#ifdef USE_VIRTUAL_BARO
// Deterministic LCG noise in [-BARO_NOISE_AMPLITUDE_PA, +BARO_NOISE_AMPLITUDE_PA].
static float nextBaroNoisePa(void)
{
    baroNoiseState = baroNoiseState * 1664525u + 1013904223u;
    const float unit = (float)(baroNoiseState >> 8) * (1.0f / 16777216.0f);
    return (unit * 2.0f - 1.0f) * BARO_NOISE_AMPLITUDE_PA;
}

static int32_t altitudeToIsaPressurePa(float altitudeM)
{
    const double base = fmax(1.0 - ISA_ALTITUDE_LAPSE_PER_M * (double)altitudeM, 0.05);
    const double pressure = ISA_SEA_LEVEL_PRESSURE_PA * pow(base, ISA_PRESSURE_EXPONENT);
    const double noisyPressure = pressure + (double)nextBaroNoisePa();
    return (int32_t)llround(fmax(noisyPressure, 1.0));
}

static void feedBarometer(const bf_bridge_sensors_t *s)
{
    const int32_t pressurePa = altitudeToIsaPressurePa(s->baroAltM);
    const int32_t tempCentiC = (int32_t)lrintf(s->baroTempDegC * 100.0f);
    virtualBaroSet(pressurePa, tempCentiC);
}
#endif

#ifdef USE_GPS
static void feedGps(const bf_bridge_sensors_t *s)
{
    if (!featureIsEnabled(FEATURE_GPS)) {
        return;
    }

#ifdef USE_VIRTUAL_GPS
    if (gpsConfig()->provider == GPS_VIRTUAL) {
        setVirtualGPS(
            s->gpsLatDeg,
            s->gpsLonDeg,
            s->gpsAltM,
            (double)s->gpsGroundSpeedMs,
            (double)s->gpsSpeed3dMs,
            (double)s->gpsCourseDeg,
            (double)s->gpsVelNorthMs,
            (double)s->gpsVelEastMs,
            (double)s->gpsVelDownMs);
        return;
    }
#endif

    if (gpsConfig()->provider == GPS_MSP) {
        const uint32_t nowMs = millis();
        if (nextMspGpsUpdateMs != 0u && cmp32(nowMs, nextMspGpsUpdateMs) < 0) {
            return;
        }
        nextMspGpsUpdateMs = nowMs + GPS_MSP_UPDATE_INTERVAL_MS;

        gpsSetFixState(true);
        gpsSol.numSat = 12;
        gpsSol.acc.hAcc = 500;
        gpsSol.acc.vAcc = 500;
        gpsSol.acc.sAcc = 400;
        gpsSol.dop.pdop = 10;
        gpsSol.llh.lat = (int32_t)llround(s->gpsLatDeg * GPS_DEGREES_DIVIDER);
        gpsSol.llh.lon = (int32_t)llround(s->gpsLonDeg * GPS_DEGREES_DIVIDER);
        gpsSol.llh.altCm = (int32_t)llround(s->gpsAltM * 100.0);
        gpsSol.groundSpeed = (uint16_t)constrain((int)lrintf(s->gpsGroundSpeedMs * 100.0f), 0, 65535);
        gpsSol.speed3d = (uint16_t)constrain((int)lrintf(s->gpsSpeed3dMs * 100.0f), 0, 65535);
        gpsSol.groundCourse = (uint16_t)constrain((int)lrintf(s->gpsCourseDeg * 10.0f), 0, 3600);
        gpsSol.velned.velN = (int16_t)constrain((int)lrintf(s->gpsVelNorthMs * 100.0f), -32767, 32767);
        gpsSol.velned.velE = (int16_t)constrain((int)lrintf(s->gpsVelEastMs * 100.0f), -32767, 32767);
        gpsSol.velned.velD = (int16_t)constrain((int)lrintf(s->gpsVelDownMs * 100.0f), -32767, 32767);
        gpsSol.time = nowMs;
        GPS_update |= GPS_MSP_UPDATE;
    }
}
#endif

static void feedSensors(const bf_bridge_sensors_t *s)
{
    // Virtual ADC battery feed (unmodified upstream voltage.c / current.c / battery.c)
    adcSimSetBattery(s->batVoltageSagV, s->batCurrentA);

    // Coordinate conversion from SimITL body frame (left-handed: X=Right, Y=Up, Z=Forward)
    // to Betaflight body frame (right-handed NWU/FLU: X=Forward, Y=Left, Z=Up):
    //   Polar vectors (specific force):  bf = (+sim.z, -sim.x, +sim.y)
    //   Axial vectors (angular rate):    bf = (-sim.z, +sim.x, -sim.y)
    if (virtualAccDev) {
        const int16_t ax = (int16_t)constrain((int)lrintf( s->acc[2] * ACC_SCALE), -32767, 32767);
        const int16_t ay = (int16_t)constrain((int)lrintf(-s->acc[0] * ACC_SCALE), -32767, 32767);
        const int16_t az = (int16_t)constrain((int)lrintf( s->acc[1] * ACC_SCALE), -32767, 32767);
        virtualAccSet(virtualAccDev, ax, ay, az);
    }

    if (virtualGyroDev) {
        const int16_t gx = (int16_t)constrain((int)lrintf(-s->gyro[2] * GYRO_SCALE * RAD2DEG), -32767, 32767);
        const int16_t gy = (int16_t)constrain((int)lrintf( s->gyro[0] * GYRO_SCALE * RAD2DEG), -32767, 32767);
        const int16_t gz = (int16_t)constrain((int)lrintf(-s->gyro[1] * GYRO_SCALE * RAD2DEG), -32767, 32767);
        virtualGyroSet(virtualGyroDev, gx, gy, gz);
    }

#if !defined(USE_IMU_CALC)
    // Body-to-world NWU quaternion from SimITL quaternion [x, y, z, w].
    imuSetAttitudeQuat(
        s->rotation[3],
        -s->rotation[2],
        s->rotation[0],
        -s->rotation[1]);
#endif

#ifdef USE_VIRTUAL_BARO
    feedBarometer(s);
#endif

#ifdef USE_GPS
    feedGps(s);
#endif

    // Simulated ESC telemetry into virtual DShot driver
#ifdef USE_DSHOT
    for (uint8_t i = 0; i < BF_BRIDGE_MAX_MOTORS; i++) {
        dshotSimSetTelemetry(
            i,
            s->motorRpm[i],
            s->motorTempDegC[i],
            s->batVoltageSagV,
            s->motorCurrentA[i]);
    }
#endif
}

void bf_bridge_step(uint64_t dtUs, const bf_bridge_sensors_t *sensors, bf_bridge_output_t *out)
{
    bool schedulerExecuted = false;

    simitlMicrosPassed += dtUs;

    if (sensors) {
        feedSensors(sensors);
    }

#ifdef USE_DSHOT
    dshotSimUpdate();
#endif

    if (simitlSleepTimer > 0) {
        simitlSleepTimer -= (int64_t)dtUs;
        if (simitlSleepTimer <= 0) {
            simitlSleepTimer = 0;
            needSchedulerRelock = true;
        }
    } else if (initialized) {
        if (simitlConsumeDelayOccurred()) {
            needSchedulerRelock = true;
        }

        // After init or a runtime sleep, virtual time can jump more than one gyro period
        // past lastTargetCycles. Upstream scheduler.c overrun recovery then leaves
        // schedLoopRemainingCycles in [1, desiredPeriodCycles], which is never less than
        // schedLoopStartMinCycles (1) on a 1 cycle/us clock.
        // Widen schedLoopStartCycles to (active gyro period + 1) for one tick so TASK_GYRO
        // executes immediately and re-locks lastTargetCycles without patching scheduler.c.
        int32_t savedStartCycles = schedLoopStartCycles;
        if (needSchedulerRelock) {
            const int32_t gyroPeriodCycles = (int32_t)clockMicrosToCycles(
                (uint32_t)getTask(TASK_GYRO)->attribute->desiredPeriodUs);
            schedLoopStartCycles = gyroPeriodCycles + 1;
        }

        // Pure-C soft-reboot boundary: if MSP/CLI/CMS triggers systemReset(),
        // unwind cleanly before any `while (true);` and re-run init().
        jmp_buf resetEnv;
        if (setjmp(resetEnv) == 0) {
            simitlSetResetJmpBuf(&resetEnv);
            scheduler();
            if (needSchedulerRelock) {
                schedLoopStartCycles = savedStartCycles;
                needSchedulerRelock = false;
            }
            // On real hardware, main() calls scheduler() in a continuous loop: the first
            // call executes realtime gyro/filter/PID tasks when due (leaving
            // nextTargetCycles == nowCycles, so schedLoopRemainingCycles == 0 fails the
            // > CHECK_GUARD_MARGIN_US check and skips non-realtime tasks). The next call
            // sees nextTargetCycles = lastTargetCycles + desiredPeriodCycles
            // (schedLoopRemainingCycles == desiredPeriodCycles) and dispatches one due
            // non-realtime task (RX, ACC, ATTITUDE, OSD, SERIAL, BATTERY, BEEPER).
            // Running a second scheduler() pass at the same virtual timestamp prevents
            // non-realtime task starvation when the gyro period matches dtUs (125 us / 8 kHz),
            // without running TASK_GYRO twice and without patching upstream scheduler.c.
            if (simitlSleepTimer == 0) {
                scheduler();
            }
            simitlSetResetJmpBuf(NULL);
            schedulerExecuted = true;
        } else {
            simitlSetResetJmpBuf(NULL);
            runBetaflightInit();
            applyPostInitTweaks();
            schedulerExecuted = true;
        }

        // Circumvent reboot-required / CLI arming locks in simulation without
        // patching cli/cli.c or config/config.c
        unsetArmingDisabled(ARMING_DISABLED_REBOOT_REQUIRED);
        if (!cliMode) {
            unsetArmingDisabled(ARMING_DISABLED_CLI);
        }
    }

    if (out) {
        out->schedulerExecuted = schedulerExecuted;
        out->armed = (armingFlags & ARMED) == ARMED;
        out->armingDisabledFlags = (int32_t)getArmingDisableFlags();
        out->microsPassed = simitlMicrosPassed;

        for (uint8_t i = 0; i < BF_BRIDGE_MAX_MOTORS; i++) {
            out->motorPwm[i] = simitlMotorsPwm[i] / 1000.0f;
#ifdef USE_DSHOT
            out->motorSpinDir[i] = (float)dshotSimGetMotorDirection(i);
#else
            out->motorSpinDir[i] = 1.0f;
#endif
        }

        out->beep = simitlGetBeeperState() ? 1u : 0u;

#ifdef USE_MAX7456
        memcpy(out->osd, simitlOsdScreen, BF_BRIDGE_OSD_SIZE);
#else
        memset(out->osd, 0, BF_BRIDGE_OSD_SIZE);
#endif
    }
}

void bf_bridge_set_debug(uint8_t mode, uint8_t index, int16_t value)
{
    if (debugMode == mode && index < DEBUG16_VALUE_COUNT) {
        debug[index] = value;
    }
}

void bf_bridge_update_serial(void)
{
    wsUpdate();
}

void bf_bridge_stop_serial(void)
{
    wsStop();
}

int bf_bridge_verify_cli_pgs(void)
{
    int missing = 0;

    for (uint32_t i = 0; i < valueTableEntryCount; i++) {
        const clivalue_t *val = &valueTable[i];
        if (pgFind(val->pgn) == NULL) {
            fprintf(stderr,
                    "[pg-verify] ERROR: CLI setting '%s' (index %u) references unregistered PGN %u\n",
                    val->name ? val->name : "<null>",
                    (unsigned)i,
                    (unsigned)(val->pgn & PGR_PGN_MASK));
            missing++;
        }
    }

    return missing;
}
