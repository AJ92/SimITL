/*
 * This file is part of SimITL.
 *
 * SITL fake DShot command handler.
 *
 * Replaces upstream Betaflight drivers/dshot_command.c for SITL builds.
 * Function signatures and order match the upstream file to keep future
 * Betaflight migrations easy. Bodies are simplified: commands are executed
 * immediately, no timing queue. Beacon commands are mapped to the existing
 * sim beeper (systemBeep -> simState.beep -> game client). Direction / 3D /
 * EDT commands are accepted and tracked per motor as an extension point.
 * All SITL-specific additions are at the end of this file.
 */

#include <stdbool.h>
#include <stdint.h>

#include "platform.h"

#ifdef USE_DSHOT

#include "common/time.h"
#include "common/utils.h"

#include "drivers/dshot_command.h"
#include "drivers/motor_types.h"
#include "drivers/sound_beeper.h"
#include "drivers/time.h"

// SITL extension: state and helpers used by dshotCommandWrite() above,
// implemented at the end of this file (marked section).
#define DSHOT_SIMULATED_BEEP_DURATION_US 150000

typedef void (*simitlCommandApplier)(uint8_t motorIndex, uint8_t command);

static bool simitlBeepActive;
static timeUs_t simitlBeepUntilUs;
static uint8_t simitlSpinDirection[MAX_SUPPORTED_MOTORS];
static bool simitl3DMode[MAX_SUPPORTED_MOTORS];
static bool simitlExtendedTelemetry[MAX_SUPPORTED_MOTORS];

static void simitlApplyCommand(uint8_t index, uint8_t motorCount, uint8_t command, simitlCommandApplier apply);
static void simitlRecordSpinDirection(uint8_t motorIndex, uint8_t command);
static void simitlRecord3DMode(uint8_t motorIndex, uint8_t command);
static void simitlRecordExtendedTelemetry(uint8_t motorIndex, uint8_t command);

static timeUs_t dshotCommandPidLoopTimeUs = 125; // default to 8KHz (125us) loop to prevent possible div/0
                                                 // gets set to the actual value when the PID loop is initialized

void dshotSetPidLoopTime(uint32_t pidLoopTime)
{
    dshotCommandPidLoopTimeUs = pidLoopTime;
}

bool dshotCommandQueueEmpty(void)
{
    return true;
}

bool dshotCommandIsProcessing(void)
{
    return false;
}

bool dshotStreamingCommandsAreEnabled(void)
{
    return true;
}

void dshotCommandWrite(uint8_t index, uint8_t motorCount, uint8_t command, dshotCommandType_e commandType)
{
    UNUSED(commandType);

    switch (command) {
    case DSHOT_CMD_BEACON1:
    case DSHOT_CMD_BEACON2:
    case DSHOT_CMD_BEACON3:
    case DSHOT_CMD_BEACON4:
    case DSHOT_CMD_BEACON5:
        // Map the beacon to the existing sim beeper; the per-loop hook
        // simitlDshotCommandUpdate() turns it off again after a while.
        systemBeep(true);
        simitlBeepActive = true;
        simitlBeepUntilUs = micros() + DSHOT_SIMULATED_BEEP_DURATION_US;
        break;

    case DSHOT_CMD_SPIN_DIRECTION_1:
    case DSHOT_CMD_SPIN_DIRECTION_2:
    case DSHOT_CMD_SPIN_DIRECTION_NORMAL:
    case DSHOT_CMD_SPIN_DIRECTION_REVERSED:
        simitlApplyCommand(index, motorCount, command, simitlRecordSpinDirection);
        break;

    case DSHOT_CMD_3D_MODE_ON:
    case DSHOT_CMD_3D_MODE_OFF:
        simitlApplyCommand(index, motorCount, command, simitlRecord3DMode);
        break;

    case DSHOT_CMD_EXTENDED_TELEMETRY_ENABLE:
    case DSHOT_CMD_EXTENDED_TELEMETRY_DISABLE:
        // Note: whether EDT data is actually reported is gated on the
        // dshot_edt setting in the fake driver (see dshot.c), matching
        // real-BF behavior with USE_ESC_SENSOR disabled.
        simitlApplyCommand(index, motorCount, command, simitlRecordExtendedTelemetry);
        break;

    case DSHOT_CMD_SAVE_SETTINGS:
    case DSHOT_CMD_ESC_INFO:
    case DSHOT_CMD_MOTOR_STOP:
    default:
        // accepted, no sim effect
        break;
    }
}

uint8_t dshotCommandGetCurrent(unsigned index)
{
    UNUSED(index);
    return 0;
}

bool dshotCommandOutputIsEnabled(unsigned motorCount)
{
    UNUSED(motorCount);
    return true;
}

// ============================================================================
// SITL extension (not present in upstream dshot_command.c)
// ============================================================================

static void simitlApplyCommand(uint8_t index, uint8_t motorCount, uint8_t command, simitlCommandApplier apply)
{
    if (index == ALL_MOTORS) {
        for (uint8_t i = 0; i < motorCount && i < MAX_SUPPORTED_MOTORS; i++) {
            apply(i, command);
        }
    } else if (index < MAX_SUPPORTED_MOTORS) {
        apply(index, command);
    }
}

void simitlRecordSpinDirection(uint8_t motorIndex, uint8_t command)
{
    simitlSpinDirection[motorIndex] = command;
}

void simitlRecord3DMode(uint8_t motorIndex, uint8_t command)
{
    simitl3DMode[motorIndex] = (command == DSHOT_CMD_3D_MODE_ON);
}

void simitlRecordExtendedTelemetry(uint8_t motorIndex, uint8_t command)
{
    simitlExtendedTelemetry[motorIndex] = (command == DSHOT_CMD_EXTENDED_TELEMETRY_ENABLE);
}

// per-loop hook, called from the fake dshot.c updateDshotTelemetry()
void simitlDshotCommandUpdate(void)
{
    if (simitlBeepActive && cmpTimeUs(micros(), simitlBeepUntilUs) >= 0) {
        systemBeep(false);
        simitlBeepActive = false;
    }
}

// motor spin direction as seen by the sim: +1 normal, -1 reversed
int simitlDshotGetMotorDirection(uint8_t index)
{
    if (index >= MAX_SUPPORTED_MOTORS) {
        return 1;
    }

    switch (simitlSpinDirection[index]) {
    case DSHOT_CMD_SPIN_DIRECTION_2:
    case DSHOT_CMD_SPIN_DIRECTION_REVERSED:
        return -1;
    default:
        return 1;
    }
}

#endif // USE_DSHOT
