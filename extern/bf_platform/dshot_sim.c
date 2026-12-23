/*
 * Virtual DShot platform driver for SimITL.
 *
 * Implements ONLY the platform motor device contract (dshotPwmDevInit +
 * motorVTable_t) while compiling upstream Betaflight drivers/dshot.c and
 * drivers/dshot_command.c completely unmodified.
 *
 * Telemetry from the simulator physics is encoded into standard 12-bit
 * bidirectional DShot / Extended DShot Telemetry (EDT) frames and placed in
 * dshotTelemetryState.motorState[k].rawValue so upstream updateDshotTelemetry()
 * runs the real decoder, RPM filter LPF, EDT stats, and MSP/CLI reporting.
 */

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "platform.h"

#ifdef USE_DSHOT

#include "common/maths.h"
#include "common/time.h"
#include "common/utils.h"

#include "config/feature.h"

#include "drivers/dshot.h"
#include "drivers/dshot_command.h"
#include "drivers/motor_impl.h"
#include "drivers/motor_types.h"
#include "drivers/pwm_output.h"
#include "drivers/pwm_output_impl.h"
#include "drivers/sound_beeper.h"
#include "drivers/time.h"

#include "pg/motor.h"

#include "platform_sim.h"
#include "dshot_sim.h"

#define DSHOT_SIM_BEEP_DURATION_US 150000
#define DSHOT_3D_REVERSE_RANGE     (DSHOT_3D_FORWARD_MIN_THROTTLE - 1 - DSHOT_MIN_THROTTLE)
#define DSHOT_3D_FORWARD_RANGE     (DSHOT_MAX_THROTTLE - DSHOT_3D_FORWARD_MIN_THROTTLE)

// Globals normally provided by per-MCU DShot hardware drivers
bool useDshotTelemetry = false;
#ifdef USE_DSHOT_TELEMETRY
uint32_t readDoneCount = 0;
uint32_t inputStampUs = 0;
dshotTelemetryCycleCounters_t dshotDMAHandlerCycleCounters = { 0, 0 };
#endif

typedef struct {
    bool valid;
    float rpm;
    float tempDegC;
    float voltageV;
    float currentA;
} dshotSimTelemetry_t;

static dshotSimTelemetry_t simTelemetry[MAX_SUPPORTED_MOTORS];
static uint16_t dshotStagedFrame[MAX_SUPPORTED_MOTORS];
static uint16_t dshotLastFrame[MAX_SUPPORTED_MOTORS];
static uint8_t simSpinDirection[MAX_SUPPORTED_MOTORS];
static bool sim3dMode[MAX_SUPPORTED_MOTORS];
static int8_t sim3dFrameDirection[MAX_SUPPORTED_MOTORS];
static bool simBeepActive = false;
static timeUs_t simBeepUntilUs = 0;
static uint32_t edtCycleCounter = 0;

void dshotSimSetTelemetry(uint8_t index, float rpm, float tempDegC, float voltageV, float currentA)
{
    if (index >= MAX_SUPPORTED_MOTORS) {
        return;
    }
    simTelemetry[index].rpm = rpm;
    simTelemetry[index].tempDegC = tempDegC;
    simTelemetry[index].voltageV = voltageV;
    simTelemetry[index].currentA = currentA;
    simTelemetry[index].valid = true;
}

int dshotSimGetMotorDirection(uint8_t index)
{
    if (index >= MAX_SUPPORTED_MOTORS) {
        return 1;
    }

    int baseDirection = 1;
    switch (simSpinDirection[index]) {
    case DSHOT_CMD_SPIN_DIRECTION_2:
    case DSHOT_CMD_SPIN_DIRECTION_REVERSED:
        baseDirection = -1;
        break;
    default:
        baseDirection = 1;
        break;
    }

    const int frameDirection = (sim3dFrameDirection[index] < 0) ? -1 : 1;
    return baseDirection * frameDirection;
}

void dshotSimUpdate(void)
{
    if (simBeepActive && cmpTimeUs(micros(), simBeepUntilUs) >= 0) {
        systemBeep(false);
        simBeepActive = false;
    }
}

static void dshotSimHandleCommand(uint8_t motorIndex, uint8_t command)
{
    if (motorIndex >= MAX_SUPPORTED_MOTORS) {
        return;
    }

    switch (command) {
    case DSHOT_CMD_BEACON1:
    case DSHOT_CMD_BEACON2:
    case DSHOT_CMD_BEACON3:
    case DSHOT_CMD_BEACON4:
    case DSHOT_CMD_BEACON5:
        systemBeep(true);
        simBeepActive = true;
        simBeepUntilUs = micros() + DSHOT_SIM_BEEP_DURATION_US;
        break;

    case DSHOT_CMD_SPIN_DIRECTION_1:
    case DSHOT_CMD_SPIN_DIRECTION_2:
    case DSHOT_CMD_SPIN_DIRECTION_NORMAL:
    case DSHOT_CMD_SPIN_DIRECTION_REVERSED:
        simSpinDirection[motorIndex] = command;
        break;

    case DSHOT_CMD_3D_MODE_ON:
        sim3dMode[motorIndex] = true;
        break;

    case DSHOT_CMD_3D_MODE_OFF:
        sim3dMode[motorIndex] = false;
        sim3dFrameDirection[motorIndex] = 1;
        break;

    default:
        break;
    }
}

#ifdef USE_DSHOT_TELEMETRY
// Encode mechanical RPM into standard 12-bit bidirectional DShot eRPM rawValue
// (eeem mmmm mmmm). Choosing the smallest shift in 0..7 guarantees that either
// shift == 0 or mantissa bit 8 == 1, so upstream EDT decoding always recognizes
// this frame as eRPM.
static uint16_t encodeErpmRawValue(float mechRpm, uint8_t poleCount)
{
    const float rpm = fabsf(mechRpm);
    const float erpm100 = rpm * (poleCount * 0.5f) / 100.0f;
    if (erpm100 < 1.0f) {
        return 0x0fff; // stopped (decodes to 0 eRPM)
    }

    const uint32_t periodUs = (uint32_t)lrintf(600000.0f / erpm100);
    if (periodUs == 0) {
        return 0x0001;
    }

    uint32_t shift = 0;
    uint32_t mantissa = periodUs;
    while (mantissa > 0x01ff && shift < 7) {
        mantissa >>= 1;
        shift++;
    }
    if (mantissa > 0x01ff) {
        return 0x0fff; // slower than minimum representable eRPM
    }

    return (uint16_t)((shift << 9) | (mantissa & 0x01ff));
}

static bool dshotDecodeTelemetry(void)
{
    if (!useDshotTelemetry) {
        return true;
    }

    const uint8_t poleCount = motorConfig()->motorPoleCount;
    const bool edtEnabled = (motorConfig()->dev.useDshotEdt != DSHOT_EDT_OFF);
    const uint32_t cycle = edtCycleCounter++;

    // Send an EDT frame every 32nd cycle (temp / voltage / current round-robin)
    // and eRPM on all other cycles, matching real BLHeli32/AM32 ESC behavior.
    const bool sendEdt = edtEnabled && ((cycle & 0x1fu) == 0);
    const uint32_t edtSlot = (cycle >> 5) % 3u;

    for (uint8_t i = 0; i < dshotMotorCount && i < MAX_SUPPORTED_MOTORS; i++) {
        const dshotSimTelemetry_t *t = &simTelemetry[i];
        if (!t->valid) {
            continue;
        }

        uint16_t rawValue;
        if (sendEdt) {
            if (edtSlot == 0) {
                // Temperature: type index 1 -> nibble 0x2, 1 degC/LSB (0..255)
                const uint8_t temp = (uint8_t)constrain(lrintf(t->tempDegC), 0, 255);
                rawValue = (uint16_t)(0x0200u | temp);
            } else if (edtSlot == 1) {
                // Voltage: type index 2 -> nibble 0x4, 0.25 V/LSB (0..63.75 V)
                const uint8_t volt = (uint8_t)constrain(lrintf(t->voltageV * 4.0f), 0, 255);
                rawValue = (uint16_t)(0x0400u | volt);
            } else {
                // Current: type index 3 -> nibble 0x6, 1 A/LSB (0..255 A)
                const uint8_t curr = (uint8_t)constrain(lrintf(t->currentA), 0, 255);
                rawValue = (uint16_t)(0x0600u | curr);
            }
            // Mark extended telemetry active so upstream decoder accepts EDT frames
            dshotTelemetryState.motorState[i].telemetryTypes |= (1u << DSHOT_TELEMETRY_TYPE_STATE_EVENTS);
        } else {
            rawValue = encodeErpmRawValue(t->rpm, poleCount);
        }

        dshotTelemetryState.motorState[i].rawValue = rawValue;
#ifdef USE_DSHOT_TELEMETRY_STATS
        updateDshotTelemetryQuality(&dshotTelemetryQuality[i], true, millis());
#endif
    }

    dshotTelemetryState.rawValueState = DSHOT_RAW_VALUE_STATE_NOT_PROCESSED;
    dshotTelemetryState.readCount++;
    readDoneCount++;

    return true;
}
#endif // USE_DSHOT_TELEMETRY

static void dshotDisableMotors(void)
{
}

static void dshotApplyFrame(uint8_t index, uint16_t frame)
{
    dshotLastFrame[index] = frame;

    if (frame < DSHOT_MIN_THROTTLE) {
        if (frame > DSHOT_CMD_MOTOR_STOP) {
            dshotSimHandleCommand(index, (uint8_t)frame);
        }
        simitlMotorsPwm[index] = 0;
        sim3dFrameDirection[index] = 1;
        return;
    }

    // In 3D mode, Betaflight encodes reverse throttle in [48..1047] and forward
    // throttle in [1048..2047] instead of using spin-direction commands.
    const bool is3d = sim3dMode[index] || featureIsEnabled(FEATURE_3D);
    if (is3d) {
        if (frame < DSHOT_3D_FORWARD_MIN_THROTTLE) {
            const float pwm = ((float)frame - DSHOT_MIN_THROTTLE) * 1000.0f / DSHOT_3D_REVERSE_RANGE;
            simitlMotorsPwm[index] = (int16_t)constrain(lrintf(pwm), 0, 1000);
            sim3dFrameDirection[index] = -1;
        } else {
            const float pwm = ((float)frame - DSHOT_3D_FORWARD_MIN_THROTTLE) * 1000.0f / DSHOT_3D_FORWARD_RANGE;
            simitlMotorsPwm[index] = (int16_t)constrain(lrintf(pwm), 0, 1000);
            sim3dFrameDirection[index] = 1;
        }
        return;
    }

    sim3dFrameDirection[index] = 1;
    const float pwm = ((float)frame - DSHOT_MIN_THROTTLE) * 1000.0f / DSHOT_RANGE;
    simitlMotorsPwm[index] = (int16_t)constrain(lrintf(pwm), 0, 1000);
}

static void dshotWriteMotorInt(uint8_t index, uint16_t value)
{
    if (index >= MAX_SUPPORTED_MOTORS) {
        return;
    }

    // Replace motor throttle with the active inline DShot command while the
    // upstream command queue processes, matching real Betaflight DShot drivers.
    if (dshotCommandIsProcessing()) {
        value = dshotCommandGetCurrent(index);
    }

    dshotStagedFrame[index] = value;
}

static void dshotWriteMotor(uint8_t index, float value)
{
    const long rounded = lrintf(value);
    const uint16_t frame = (uint16_t)constrain(rounded, 0, DSHOT_MAX_THROTTLE);
    dshotWriteMotorInt(index, frame);
}

static void dshotUpdateComplete(void)
{
    // Gate transmission with the upstream DShot command state machine before
    // applying the staged frames. Do not read dshotCommandGetCurrent() after
    // dshotCommandOutputIsEnabled(), because popping the final command exposes
    // the next stale ring-buffer slot.
    if (!dshotCommandQueueEmpty() && !dshotCommandOutputIsEnabled(dshotMotorCount)) {
        return;
    }

    for (uint8_t i = 0; i < dshotMotorCount && i < MAX_SUPPORTED_MOTORS; i++) {
        dshotApplyFrame(i, dshotStagedFrame[i]);
    }
}

static void dshotShutdown(void)
{
    for (int i = 0; i < MAX_SUPPORTED_MOTORS; i++) {
        simitlMotorsPwm[i] = 0;
        dshotStagedFrame[i] = DSHOT_CMD_MOTOR_STOP;
        dshotLastFrame[i] = DSHOT_CMD_MOTOR_STOP;
    }
}

static void dshotRequestTelemetry(unsigned index)
{
    UNUSED(index);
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
    return dshotLastFrame[index] < DSHOT_MIN_THROTTLE;
}

static const motorVTable_t dshotVTable = {
    .postInit = motorPostInitNull,
    .convertExternalToMotor = dshotConvertFromExternal,
    .convertMotorToExternal = dshotConvertToExternal,
    .enable = pwmEnableMotors,
    .disable = dshotDisableMotors,
    .isMotorEnabled = pwmIsMotorEnabled,
#ifdef USE_DSHOT_TELEMETRY
    .telemetryWait = dshotTelemetryWait,
    .decodeTelemetry = dshotDecodeTelemetry,
#else
    .decodeTelemetry = motorDecodeTelemetryNull,
#endif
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
    pwmMotorCount = device->count;

    for (int i = 0; i < MAX_SUPPORTED_MOTORS; i++) {
        dshotStagedFrame[i] = DSHOT_CMD_MOTOR_STOP;
        dshotLastFrame[i] = DSHOT_CMD_MOTOR_STOP;
        sim3dMode[i] = false;
        sim3dFrameDirection[i] = 1;
        if (simSpinDirection[i] == DSHOT_CMD_SPIN_DIRECTION_REVERSED) {
            simSpinDirection[i] = DSHOT_CMD_SPIN_DIRECTION_NORMAL;
        }
    }
    simBeepActive = false;

    for (int i = 0; i < MAX_SUPPORTED_MOTORS && i < device->count; i++) {
        pwmMotors[i].enabled = true;
    }

    printf("Initialized DShot motor count %d (bidir=%d)\n", dshotMotorCount, useDshotTelemetry);
    return true;
}

bool isDshotBitbangActive(const motorDevConfig_t *motorDevConfig)
{
    UNUSED(motorDevConfig);
    return false;
}

#endif // USE_DSHOT
