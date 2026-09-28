/*
 * This file is part of SimITL.
 *
 * SITL fake DShot driver.
 *
 * Replaces upstream Betaflight drivers/dshot.c for SITL builds.
 * Function signatures and order match the upstream file to keep future
 * Betaflight migrations easy. Bodies are simplified to the minimum needed:
 * the hardware layer is faked, sim telemetry is fed in via
 * simitlDshotSetTelemetry() and copied into the standard dshotTelemetryState
 * by the fake VTable decodeTelemetry() hook. All SITL-specific additions are
 * at the end of this file.
 */

#include <float.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "platform.h"

#include "drivers/dshot.h" // upstream uses "dshot.h" (same include dir)

#ifdef USE_DSHOT

#include "common/maths.h"
#include "common/time.h"
#include "common/utils.h"

#include "config/feature.h"

#include "drivers/dshot_command.h"
#include "drivers/motor_impl.h"
#include "drivers/motor_types.h"
#include "drivers/pwm_output.h"
#include "drivers/pwm_output_impl.h"
#include "drivers/time.h"

#include "pg/motor.h"
#include "pg/pg.h"

#include "rx/rx.h"

// SITL: beacon beep-off timer, implemented in the fake dshot_command.c
extern void simitlDshotCommandUpdate(void);

// SITL: motor output array, provided by the SITL target (target.c)
extern int16_t motorsPwm[MAX_SUPPORTED_MOTORS];

#define ERPM_PER_LSB            100.0f

FAST_DATA_ZERO_INIT uint8_t dshotMotorCount = 0;

void dshotInitEndpoints(const motorConfig_t *motorConfig, float outputLimit, float *outputLow, float *outputHigh, float *disarm, float *deadbandMotor3dHigh, float *deadbandMotor3dLow)
{
    float outputLimitOffset = DSHOT_RANGE * (1 - outputLimit);
    const float motorIdlePercent = CONVERT_PARAMETER_TO_PERCENT(motorConfig->motorIdle * 0.01f);
    *disarm = DSHOT_CMD_MOTOR_STOP;
    if (featureIsEnabled(FEATURE_3D)) {
        *outputLow = DSHOT_MIN_THROTTLE + motorIdlePercent * (DSHOT_3D_FORWARD_MIN_THROTTLE - 1 - DSHOT_MIN_THROTTLE);
        *outputHigh = DSHOT_MAX_THROTTLE - outputLimitOffset / 2;
        *deadbandMotor3dHigh = DSHOT_3D_FORWARD_MIN_THROTTLE + motorIdlePercent * (DSHOT_MAX_THROTTLE - DSHOT_3D_FORWARD_MIN_THROTTLE);
        *deadbandMotor3dLow = DSHOT_3D_FORWARD_MIN_THROTTLE - 1 - outputLimitOffset / 2;
    } else {
        *outputLow = DSHOT_MIN_THROTTLE + motorIdlePercent * DSHOT_RANGE;
        *outputHigh = DSHOT_MAX_THROTTLE - outputLimitOffset;
    }
}

float dshotConvertFromExternal(uint16_t externalValue)
{
    float motorValue;

    externalValue = constrain(externalValue, PWM_RANGE_MIN, PWM_RANGE_MAX);

    if (featureIsEnabled(FEATURE_3D)) {
        if (externalValue == PWM_RANGE_MIDDLE) {
            motorValue = DSHOT_CMD_MOTOR_STOP;
        } else if (externalValue < PWM_RANGE_MIDDLE) {
            motorValue = scaleRangef(externalValue, PWM_RANGE_MIN, PWM_RANGE_MIDDLE - 1, DSHOT_3D_FORWARD_MIN_THROTTLE - 1, DSHOT_MIN_THROTTLE);
        } else {
            motorValue = scaleRangef(externalValue, PWM_RANGE_MIDDLE + 1, PWM_RANGE_MAX, DSHOT_3D_FORWARD_MIN_THROTTLE, DSHOT_MAX_THROTTLE);
        }
    } else {
        motorValue = (externalValue == PWM_RANGE_MIN) ? DSHOT_CMD_MOTOR_STOP : scaleRangef(externalValue, PWM_RANGE_MIN + 1, PWM_RANGE_MAX, DSHOT_MIN_THROTTLE, DSHOT_MAX_THROTTLE);
    }

    return motorValue;
}

uint16_t dshotConvertToExternal(float motorValue)
{
    float externalValue;

    if (featureIsEnabled(FEATURE_3D)) {
        if (motorValue == DSHOT_CMD_MOTOR_STOP || motorValue < DSHOT_MIN_THROTTLE) {
            externalValue = PWM_RANGE_MIDDLE;
        } else if (motorValue <= DSHOT_3D_FORWARD_MIN_THROTTLE - 1) {
            externalValue = scaleRangef(motorValue, DSHOT_MIN_THROTTLE, DSHOT_3D_FORWARD_MIN_THROTTLE - 1, PWM_RANGE_MIDDLE - 1, PWM_RANGE_MIN);
        } else {
            externalValue = scaleRangef(motorValue, DSHOT_3D_FORWARD_MIN_THROTTLE, DSHOT_MAX_THROTTLE, PWM_RANGE_MIDDLE + 1, PWM_RANGE_MAX);
        }
    } else {
        externalValue = (motorValue < DSHOT_MIN_THROTTLE) ? PWM_RANGE_MIN : scaleRangef(motorValue, DSHOT_MIN_THROTTLE, DSHOT_MAX_THROTTLE, PWM_RANGE_MIN + 1, PWM_RANGE_MAX);
    }

    return lrintf(externalValue);
}

FAST_CODE uint16_t prepareDshotPacket(dshotProtocolControl_t *pcb)
{
    uint16_t packet = (pcb->value << 1) | (pcb->requestTelemetry ? 1 : 0);
    pcb->requestTelemetry = false;    // reset telemetry request to make sure it's triggered only once in a row

    // compute checksum
    unsigned csum = 0;
    unsigned csum_data = packet;
    for (int i = 0; i < 3; i++) {
        csum ^= csum_data;   // xor data by nibbles
        csum_data >>= 4;
    }
    // append checksum
#ifdef USE_DSHOT_TELEMETRY
    if (useDshotTelemetry) {
        csum = ~csum;
    }
#endif
    csum &= 0xf;
    packet = (packet << 4) | csum;

    return packet;
}

#ifdef USE_DSHOT_TELEMETRY

FAST_DATA_ZERO_INIT dshotTelemetryState_t dshotTelemetryState;

static float motorFrequencyHz[MAX_SUPPORTED_MOTORS];
static float minMotorFrequencyHz;
static float erpmToHz;
static float dshotRpmAverage;
static float dshotRpm[MAX_SUPPORTED_MOTORS];

void initDshotTelemetry(const timeUs_t looptimeUs)
{
    UNUSED(looptimeUs);

    // if bidirectional DShot is not available
    if (!motorConfig()->dev.useDshotTelemetry && !featureIsEnabled(FEATURE_ESC_SENSOR)) {
        return;
    }

    // erpmToHz is used by bidir dshot and ESC telemetry
    erpmToHz = ERPM_PER_LSB / SECONDS_PER_MINUTE / (motorConfig()->motorPoleCount / 2.0f);
}

FAST_CODE_NOINLINE void updateDshotTelemetry(void)
{
    // SITL: beacon beep-off timer (fake dshot_command.c)
    simitlDshotCommandUpdate();

    if (!useDshotTelemetry) {
        return;
    }

    // update average RPM (signed: reversed motors count negative)
    float rpmTotal = 0.0f;
    uint32_t rpmSamples = 0;
    for (unsigned motorIndex = 0; motorIndex < dshotMotorCount; motorIndex++) {
        if (isDshotMotorTelemetryActive(motorIndex)) {
            rpmTotal += dshotRpm[motorIndex];
            rpmSamples++;
        }
    }
    dshotRpmAverage = (rpmSamples > 0) ? rpmTotal / rpmSamples : 0.0f;

    // update filtered rotation speed of motors for features (e.g. "RPM filter")
    minMotorFrequencyHz = FLT_MAX;
    for (unsigned motor = 0; motor < dshotMotorCount; motor++) {
        motorFrequencyHz[motor] = erpmToHz * getDshotErpm(motor);
        minMotorFrequencyHz = MIN(minMotorFrequencyHz, motorFrequencyHz[motor]);
    }
}

uint16_t getDshotErpm(uint8_t motorIndex)
{
    return dshotTelemetryState.motorState[motorIndex].telemetryData[DSHOT_TELEMETRY_TYPE_eRPM];
}

float getDshotRpm(uint8_t motorIndex)
{
    return dshotRpm[motorIndex];
}

float getDshotRpmAverage(void)
{
    return dshotRpmAverage;
}

float getMotorFrequencyHz(uint8_t motorIndex)
{
    return motorFrequencyHz[motorIndex];
}

float getMinMotorFrequencyHz(void)
{
    return minMotorFrequencyHz;
}

bool isDshotMotorTelemetryActive(uint8_t motorIndex)
{
    return (dshotTelemetryState.motorState[motorIndex].telemetryTypes & (1 << DSHOT_TELEMETRY_TYPE_eRPM)) != 0;
}

bool isDshotTelemetryActive(void)
{
    const unsigned motorCount = dshotMotorCount;
    if (motorCount) {
        for (unsigned i = 0; i < motorCount; i++) {
            if (!isDshotMotorTelemetryActive(i)) {
                return false;
            }
        }
        return true;
    }
    return false;
}

void dshotCleanTelemetryData(void)
{
    memset(&dshotTelemetryState, 0, sizeof(dshotTelemetryState));
}

bool getDshotSensorData(escSensorData_t *dest, int motorIndex)
{
    // Check if DShot telemetry is active for this motor
    if (!isDshotMotorTelemetryActive(motorIndex)) {
        return false;
    }

    const dshotTelemetryMotorState_t *motorState = &dshotTelemetryState.motorState[motorIndex];

    dest->rpm = motorState->telemetryData[DSHOT_TELEMETRY_TYPE_eRPM];

    const bool edt = (motorState->telemetryTypes & DSHOT_EXTENDED_TELEMETRY_MASK) != 0;

    // Extract telemetry data if available
    dest->temperature = edt && (motorState->telemetryTypes & (1 << DSHOT_TELEMETRY_TYPE_TEMPERATURE)) ?
        motorState->telemetryData[DSHOT_TELEMETRY_TYPE_TEMPERATURE] : 0;

    dest->current = edt && (motorState->telemetryTypes & (1 << DSHOT_TELEMETRY_TYPE_CURRENT)) ?
        motorState->telemetryData[DSHOT_TELEMETRY_TYPE_CURRENT] : 0;

    return true;
}

#endif // USE_DSHOT_TELEMETRY

#if defined(USE_ESC_SENSOR) || defined(USE_DSHOT_TELEMETRY)

// Used with serial esc telem as well as dshot telem
float erpmToRpm(uint32_t erpm)
{
    // rpm = (erpm * ERPM_PER_LSB) / (motorConfig()->motorPoleCount / 2)
    return erpm * erpmToHz * SECONDS_PER_MINUTE;
}

#endif // USE_ESC_SENSOR || USE_DSHOT_TELEMETRY

#ifdef USE_DSHOT_TELEMETRY_STATS

FAST_DATA_ZERO_INIT dshotTelemetryQuality_t dshotTelemetryQuality[MAX_SUPPORTED_MOTORS];

int16_t getDshotTelemetryMotorInvalidPercent(uint8_t motorIndex)
{
    int16_t invalidPercent = 0;

    if (isDshotMotorTelemetryActive(motorIndex)) {
        const uint32_t totalCount = dshotTelemetryQuality[motorIndex].packetCountSum;
        const uint32_t invalidCount = dshotTelemetryQuality[motorIndex].invalidCountSum;
        if (totalCount > 0) {
            invalidPercent = lrintf(invalidCount * 10000.0f / totalCount);
        }
    } else {
        invalidPercent = 10000;  // 100.00%
    }
    return invalidPercent;
}

void updateDshotTelemetryQuality(dshotTelemetryQuality_t *qualityStats, bool packetValid, timeMs_t currentTimeMs)
{
    // SITL: all simulated packets are valid, so the stats stay zero and
    // getDshotTelemetryMotorInvalidPercent() reports 0.00% (see above).
    UNUSED(qualityStats);
    UNUSED(packetValid);
    UNUSED(currentTimeMs);
}
#endif // USE_DSHOT_TELEMETRY_STATS

#endif // USE_DSHOT

// temporarily here, needs to be moved during refactoring
void validateAndfixMotorOutputReordering(uint8_t *array, const unsigned size)
{
    bool invalid = false;

    for (unsigned i = 0; i < size; i++) {
        if (array[i] >= size) {
            invalid = true;
            break;
        }
    }

    int valuesAsIndexes[size];

    for (unsigned i = 0; i < size; i++) {
        valuesAsIndexes[i] = -1;
    }

    if (!invalid) {
        for (unsigned i = 0; i < size; i++) {
            if (-1 != valuesAsIndexes[array[i]]) {
                invalid = true;
                break;
            }

            valuesAsIndexes[array[i]] = array[i];
        }
    }

    if (invalid) {
        for (unsigned i = 0; i < size; i++) {
            array[i] = i;
        }
    }
}

// ============================================================================
// SITL extension (not present in upstream dshot.c): fake DShot hardware device
// ============================================================================

// globals normally provided by the per-MCU DShot driver
bool useDshotTelemetry = false;

#ifdef USE_DSHOT_TELEMETRY

uint32_t readDoneCount = 0;
uint32_t inputStampUs = 0;
dshotTelemetryCycleCounters_t dshotDMAHandlerCycleCounters = { 0, 0 };

// sim telemetry cache, fed from the sim loop (bf.cpp)
typedef struct {
    bool valid;
    float rpm;
    float tempDegC;
    float voltageV;
    float currentA;
} simitlMotorTelemetry_t;

static simitlMotorTelemetry_t simitlTelemetry[MAX_SUPPORTED_MOTORS];

void simitlDshotSetTelemetry(uint8_t index, float rpm, float tempDegC, float voltageV, float currentA)
{
    if (index >= MAX_SUPPORTED_MOTORS) {
        return;
    }

    simitlTelemetry[index].rpm = rpm;
    simitlTelemetry[index].tempDegC = tempDegC;
    simitlTelemetry[index].voltageV = voltageV;
    simitlTelemetry[index].currentA = currentA;
    simitlTelemetry[index].valid = true;
}

static void simitlDecodeTelemetryMotor(uint8_t motorIndex)
{
    const simitlMotorTelemetry_t *telemetry = &simitlTelemetry[motorIndex];
    if (!telemetry->valid) {
        return;
    }

    dshotTelemetryMotorState_t *motorState = &dshotTelemetryState.motorState[motorIndex];

    // mechanical RPM from the sim
    dshotRpm[motorIndex] = telemetry->rpm;

    // eRPM in BLHeli telemetry units (0.01 eRPM): eRPM = rpm * polePairs / 100.
    // eRPM is a pulse count, always positive; the direction stays visible in
    // getDshotRpm() (negative for reversed motors).
    const float rpm = fabsf(telemetry->rpm);
    const uint16_t erpm = (uint16_t)lrintf(rpm * motorConfig()->motorPoleCount / 2.0f / 100.0f);
    motorState->telemetryData[DSHOT_TELEMETRY_TYPE_eRPM] = erpm;
    motorState->telemetryTypes |= (1 << DSHOT_TELEMETRY_TYPE_eRPM);

    // Extended telemetry is exposed only when dshot_edt is ON (real-BF
    // behavior). The arm-time DSHOT_CMD_EXTENDED_TELEMETRY_ENABLE path in
    // fc/core.c is compiled out because USE_ESC_SENSOR is undef'd for SITL.
    if (motorConfig()->dev.useDshotEdt != DSHOT_EDT_OFF) {
        // temperature, degree Celsius (0..255)
        const uint16_t temperature = (uint16_t)constrain(lrintf(telemetry->tempDegC), 0, 255);
        motorState->telemetryData[DSHOT_TELEMETRY_TYPE_TEMPERATURE] = temperature;
        motorState->telemetryTypes |= (1 << DSHOT_TELEMETRY_TYPE_TEMPERATURE);
        if (temperature > motorState->maxTemp) {
            motorState->maxTemp = temperature;
        }

        // current in 0.01 A per unit (MSP_MOTOR_TELEMETRY field spec)
        const float currentA = (telemetry->currentA > 0.0f) ? telemetry->currentA : 0.0f;
        motorState->telemetryData[DSHOT_TELEMETRY_TYPE_CURRENT] = (uint16_t)lrintf(currentA * 100.0f);

        // voltage: store centiVolt << 2; msp.c does telemetryData[VOLTAGE] >> 2,
        // so MSP_MOTOR_TELEMETRY reports 0.01 V per unit (configurator-correct).
        // Note: the CLI 'dshot' command interprets this field as raw 0.25 V EDT
        // steps and will print ~100x too high -- accepted (see dshot-analysis.md).
        const float voltageV = (telemetry->voltageV > 0.0f) ? telemetry->voltageV : 0.0f;
        const uint32_t centiVolt = (uint32_t)lrintf(voltageV * 100.0f);
        motorState->telemetryData[DSHOT_TELEMETRY_TYPE_VOLTAGE] = (uint16_t)(centiVolt << 2);

        motorState->telemetryTypes |= (1 << DSHOT_TELEMETRY_TYPE_VOLTAGE) | (1 << DSHOT_TELEMETRY_TYPE_CURRENT);
    }
}

// called from motorWriteAll() via the VTable; once per motor output cycle
static bool dshotDecodeTelemetry(void)
{
    // Telemetry flows only when bidirectional DShot is enabled
    if (!useDshotTelemetry) {
        return true;
    }

    for (uint8_t motorIndex = 0; motorIndex < dshotMotorCount; motorIndex++) {
        simitlDecodeTelemetryMotor(motorIndex);
    }

    dshotTelemetryState.readCount++;

    return true;
}

#endif // USE_DSHOT_TELEMETRY

// last DShot value written per motor (used by dshotIsMotorIdle)
static float dshotLastValue[MAX_SUPPORTED_MOTORS];

static void dshotDisableMotors(void)
{
    // NOOP
}

static void dshotWriteMotor(uint8_t index, float value)
{
    if (index >= MAX_SUPPORTED_MOTORS) {
        return;
    }

    dshotLastValue[index] = value;

    // Map DShot value 48..2047 to the same 0..1000 scale the sim consumes
    // (bf.cpp divides by 1000 -> pwm 0..1). DShot command values below
    // DSHOT_MIN_THROTTLE (e.g. DSHOT_CMD_MOTOR_STOP) map to 0. In 3D mode
    // negative direction values map to 0..500, positive to 500..1000.
    const float pwm = (value - DSHOT_MIN_THROTTLE) * 1000.0f / DSHOT_RANGE;
    motorsPwm[index] = (int16_t)constrain(lrintf(pwm), 0, 1000);
}

static void dshotWriteMotorInt(uint8_t index, uint16_t value)
{
    dshotWriteMotor(index, (float)value);
}

static void dshotUpdateComplete(void)
{
    // NOOP
}

static void dshotShutdown(void)
{
    // NOOP
}

static void dshotRequestTelemetry(unsigned index)
{
    UNUSED(index);
    // NOOP
}

static bool dshotTelemetryWait(void)
{
    return false;
}

static bool dshotIsMotorIdle(unsigned index)
{
    if (index >= MAX_SUPPORTED_MOTORS) {
        return true;
    }
    return dshotLastValue[index] < DSHOT_MIN_THROTTLE;
}

static const motorVTable_t dshotVTable = {
    .postInit = motorPostInitNull,
    .convertExternalToMotor = dshotConvertFromExternal,
    .convertMotorToExternal = dshotConvertToExternal,
    .enable = pwmEnableMotors,
    .disable = dshotDisableMotors,
    .isMotorEnabled = pwmIsMotorEnabled,
    .telemetryWait = dshotTelemetryWait,
    .decodeTelemetry = dshotDecodeTelemetry,
    .write = dshotWriteMotor,
    .writeInt = dshotWriteMotorInt,
    .updateComplete = dshotUpdateComplete,
    .shutdown = dshotShutdown,
    .requestTelemetry = dshotRequestTelemetry,
    .isMotorIdle = dshotIsMotorIdle,
    .getMotorIO = NULL,
};

bool dshotPwmDevInit(motorDevice_t *device, const motorDevConfig_t *motorDevConfig)
{
    if (!device) {
        return false;
    }

    device->vTable = &dshotVTable;
    dshotMotorCount = device->count;
    useDshotTelemetry = motorDevConfig->useDshotTelemetry;
    pwmMotorCount = device->count; // enable motors (pwmEnableMotors returns pwmMotorCount > 0)

    for (int motorIndex = 0; motorIndex < MAX_SUPPORTED_MOTORS && motorIndex < device->count; motorIndex++) {
        pwmMotors[motorIndex].enabled = true;
    }

    printf("Initialized DShot motor count %d\n", dshotMotorCount);

    return true;
}

bool isDshotBitbangActive(const motorDevConfig_t *motorDevConfig)
{
    UNUSED(motorDevConfig);
    return false;
}
