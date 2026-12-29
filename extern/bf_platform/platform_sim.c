/*
 * SimITL platform HAL for Betaflight.
 *
 * Implements the simulator platform contract (clock, EEPROM file IO, PWM motor
 * VTable, beeper PWM hooks, GPIO/system stubs, and soft-reboot unwinding)
 * without copying or modifying upstream Betaflight core files.
 */

#include <ctype.h>
#include <errno.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "platform.h"

#include "common/maths.h"

#include "config/config.h"
#include "config/config_eeprom_impl.h"
#include "config/config_streamer.h"
#include "config/config_streamer_impl.h"
#include "config/feature.h"

#include "drivers/bus_spi.h"
#include "drivers/dma.h"
#include "drivers/exti.h"
#include "drivers/io.h"
#include "drivers/light_led.h"
#include "drivers/motor_impl.h"
#include "drivers/pwm_output.h"
#include "drivers/pwm_output_impl.h"
#include "drivers/serial_uart.h"
#include "drivers/servo_impl.h"
#include "drivers/sound_beeper.h"
#include "drivers/system.h"
#include "drivers/time.h"
#include "drivers/timer.h"
#include "drivers/usb_io.h"

#include "fc/init.h"
#include "pg/motor.h"
#include "pg/rx.h"
#include "rx/rx.h"
#include "rx/spektrum.h"

#include "platform_sim.h"

// ============================================================================
// Globals required by Betaflight core
// ============================================================================

uint32_t SystemCoreClock = 500 * 1000000;
const timerHardware_t timerHardware[1];

char _estack;
char _Min_Stack_Size;

// Monotonic simulated time (starts at 1 ms so millis() != 0 during init(),
// e.g. motorEnableTimeMs in dshot_command.c, and never resets to 0 on reboot)
uint64_t simitlMicrosPassed = 1000;
int64_t simitlSleepTimer = 0;

int16_t simitlMotorsPwm[MAX_SUPPORTED_MOTORS];

static char eepromFilenameBuf[512] = "eeprom.bin";
char *simitlEepromFilename = eepromFilenameBuf;

static jmp_buf *resetJmpBuf = NULL;
static bool beeperState = false;
static bool isInitializing = false;
static bool delayOccurred = false;

// ============================================================================
// SimITL bridge helpers
// ============================================================================

void simitlSetEepromFileName(const char *filename)
{
    if (!filename || filename[0] == '\0') {
        snprintf(eepromFilenameBuf, sizeof(eepromFilenameBuf), "eeprom.bin");
    } else {
        // Bound the source read to the buffer capacity in case the caller omits a NUL byte.
        snprintf(eepromFilenameBuf, sizeof(eepromFilenameBuf), "%.*s",
                 (int)(sizeof(eepromFilenameBuf) - 1), filename);
    }
    simitlEepromFilename = eepromFilenameBuf;
}

bool simitlGetBeeperState(void)
{
    return beeperState;
}

void simitlSetInitializing(bool initializing)
{
    isInitializing = initializing;
}

bool simitlConsumeDelayOccurred(void)
{
    bool v = delayOccurred;
    delayOccurred = false;
    return v;
}

void simitlSetResetJmpBuf(jmp_buf *env)
{
    resetJmpBuf = env;
}

// ============================================================================
// Time & Cycle Counter (deterministic virtual clock)
// ============================================================================

int32_t clockCyclesToMicros(int32_t clockCycles)
{
    return clockCycles;
}

int32_t clockCyclesTo10thMicros(int32_t clockCycles)
{
    return clockCycles * 10;
}

int32_t clockCyclesTo100thMicros(int32_t clockCycles)
{
    return clockCycles * 100;
}

uint32_t clockMicrosToCycles(uint32_t micros)
{
    return micros;
}

uint32_t getCycleCounter(void)
{
    return (uint32_t)(simitlMicrosPassed & 0xFFFFFFFFu);
}

uint64_t micros64(void)
{
    return simitlMicrosPassed;
}

uint64_t millis64(void)
{
    return simitlMicrosPassed / 1000u;
}

uint32_t micros(void)
{
    return (uint32_t)(simitlMicrosPassed & 0xFFFFFFFFu);
}

uint32_t millis(void)
{
    return (uint32_t)((simitlMicrosPassed / 1000u) & 0xFFFFFFFFu);
}

uint64_t nanos64_real(void)
{
    return simitlMicrosPassed * 1000u;
}

uint64_t micros64_real(void)
{
    return simitlMicrosPassed;
}

uint64_t millis64_real(void)
{
    return simitlMicrosPassed / 1000u;
}

void delayMicroseconds(uint32_t usec)
{
    if (isInitializing) {
        simitlMicrosPassed += usec;
    } else {
        // Assign (not accumulate) so spin-wait loops like waitForSerialPortToFinishTransmitting()
        // calling delay(10) never inflate simitlSleepTimer unboundedly.
        if ((int64_t)usec > simitlSleepTimer) {
            simitlSleepTimer = (int64_t)usec;
        }
        delayOccurred = true;
    }
}

void delayMicroseconds_real(uint32_t usec)
{
    delayMicroseconds(usec);
}

void delay(uint32_t ms)
{
    delayMicroseconds(ms * 1000u);
}

// ============================================================================
// System lifecycle & soft reboot
// ============================================================================

void systemInit(void)
{
    SystemCoreClock = 500 * 1000000;
    // Keep simitlMicrosPassed monotonic across soft reboots!
    // Only reset sleep countdown and beeper state.
    simitlSleepTimer = 0;
    beeperState = false;
}

void systemReset(void)
{
    printf("[system] Reset!\n");
    if (resetJmpBuf != NULL) {
        // Unwind pure-C Betaflight frames cleanly back to bf_bridge_step()
        // so callers like mspRebootFn() never enter `while (true);`.
        longjmp(*resetJmpBuf, 1);
    }
    systemInit();
    initPhase1();
    initPhase2();
    initPhase3();
}

void systemResetToBootloader(bootloaderRequestType_e requestType)
{
    UNUSED(requestType);
    printf("[system] ResetToBootloader (ignored in SimITL)\n");
    if (resetJmpBuf != NULL) {
        longjmp(*resetJmpBuf, 1);
    }
}

void failureMode(failureMode_e mode)
{
    printf("[failureMode]!!! %d\n", mode);
}

void indicateFailure(failureMode_e mode, int repeatCount)
{
    UNUSED(repeatCount);
    printf("Failure LED flash for: [failureMode]!!! %d\n", mode);
}

int lockMainPID(void)
{
    return 0;
}

int targetParseArgs(int argc, char *argv[])
{
    UNUSED(argc);
    UNUSED(argv);
    return 0;
}

const char *targetGetConfigFile(void)
{
    return NULL;
}

// ============================================================================
// Platform beeper PWM hooks (called by unmodified drivers/sound_beeper.c)
// ============================================================================

void pwmWriteBeeper(bool on)
{
    beeperState = on;
}

void pwmToggleBeeper(void)
{
    beeperState = !beeperState;
}

void beeperPwmInit(const ioTag_t tag, uint16_t frequency)
{
    UNUSED(tag);
    UNUSED(frequency);
    beeperState = false;
}

// ============================================================================
// PWM motor & servo virtual outputs
// ============================================================================

static pwmOutputPort_t servos[MAX_SUPPORTED_SERVOS];
static int16_t servosPwm[MAX_SUPPORTED_SERVOS];
static int16_t idlePulse;

void servoDevInit(const servoDevConfig_t *servoConfig)
{
    UNUSED(servoConfig);
    for (uint8_t servoIndex = 0; servoIndex < MAX_SUPPORTED_SERVOS; servoIndex++) {
        servos[servoIndex].enabled = true;
    }
}

void pwmWriteServo(uint8_t index, float value)
{
    if (index < MAX_SUPPORTED_SERVOS) {
        servosPwm[index] = (int16_t)value;
    }
}

pwmOutputPort_t *pwmGetMotors(void)
{
    return pwmMotors;
}

static float pwmConvertFromExternal(uint16_t externalValue)
{
    return (float)externalValue;
}

static uint16_t pwmConvertToExternal(float motorValue)
{
    return (uint16_t)motorValue;
}

static void pwmDisableMotors(void)
{
}

static void pwmWriteMotor(uint8_t index, float value)
{
    if (index < MAX_SUPPORTED_MOTORS) {
        simitlMotorsPwm[index] = (int16_t)(value - idlePulse);
    }
}

static void pwmWriteMotorInt(uint8_t index, uint16_t value)
{
    pwmWriteMotor(index, (float)value);
}

static void pwmShutdownPulsesForAllMotors(void)
{
    for (int i = 0; i < MAX_SUPPORTED_MOTORS; i++) {
        simitlMotorsPwm[i] = 0;
    }
}

static void pwmCompleteMotorUpdate(void)
{
}

static const motorVTable_t pwmVTable = {
    .postInit = motorPostInitNull,
    .convertExternalToMotor = pwmConvertFromExternal,
    .convertMotorToExternal = pwmConvertToExternal,
    .enable = pwmEnableMotors,
    .disable = pwmDisableMotors,
    .isMotorEnabled = pwmIsMotorEnabled,
    .decodeTelemetry = motorDecodeTelemetryNull,
    .write = pwmWriteMotor,
    .writeInt = pwmWriteMotorInt,
    .updateComplete = pwmCompleteMotorUpdate,
    .shutdown = pwmShutdownPulsesForAllMotors,
    .requestTelemetry = NULL,
    .isMotorIdle = NULL,
    .getMotorIO = NULL,
};

bool motorPwmDevInit(motorDevice_t *device, const motorDevConfig_t *motorConfig, uint16_t _idlePulse)
{
    UNUSED(motorConfig);
    if (!device) {
        return false;
    }

    device->vTable = &pwmVTable;
    pwmMotorCount = device->count;
    idlePulse = (int16_t)_idlePulse;

    for (int motorIndex = 0; motorIndex < MAX_SUPPORTED_MOTORS && motorIndex < pwmMotorCount; motorIndex++) {
        pwmMotors[motorIndex].enabled = true;
    }

    printf("Initialized PWM motor count %d\n", pwmMotorCount);
    return true;
}

// ============================================================================
// Virtual EEPROM file backing
// ============================================================================

static FILE *eepromFd = NULL;

bool loadEEPROMFromFile(void)
{
    if (eepromFd != NULL) {
        fclose(eepromFd);
        eepromFd = NULL;
    }

    eepromFd = fopen(EEPROM_FILENAME, "rb+");
    if (eepromFd != NULL) {
        fseek(eepromFd, 0, SEEK_END);
        long lSize = ftell(eepromFd);
        rewind(eepromFd);

        size_t n = fread(eepromData, 1, sizeof(eepromData), eepromFd);
        if (lSize >= 0 && n == (size_t)lSize) {
            printf("[FLASH_Unlock] loaded '%s', size = %zu / %zu\n",
                   EEPROM_FILENAME, n, sizeof(eepromData));
        } else {
            fprintf(stderr, "[FLASH_Unlock] failed to load '%s', %zu < %ld\n",
                    EEPROM_FILENAME, n, lSize);
            return false;
        }
    } else {
        printf("[FLASH_Unlock] created '%s', size = %zu\n", EEPROM_FILENAME, sizeof(eepromData));
        if ((eepromFd = fopen(EEPROM_FILENAME, "wb+")) == NULL) {
            fprintf(stderr, "[FLASH_Unlock] failed to create '%s'\n", EEPROM_FILENAME);
            return false;
        }
        if (fwrite(eepromData, sizeof(eepromData), 1, eepromFd) != 1) {
            fprintf(stderr, "[FLASH_Unlock] write failed: %s\n", strerror(errno));
            return false;
        }
    }
    return true;
}

void configUnlock(void)
{
    loadEEPROMFromFile();
}

configStreamerResult_e configLock(void)
{
    if (eepromFd == NULL) {
        fprintf(stderr, "[FLASH_Lock] eeprom is not unlocked\n");
        return CONFIG_RESULT_FAILURE;
    }

    const bool writeOk = fseek(eepromFd, 0, SEEK_SET) == 0 &&
        fwrite(eepromData, 1, sizeof(eepromData), eepromFd) == sizeof(eepromData);
    const int closeResult = fclose(eepromFd);
    eepromFd = NULL;

    if (!writeOk || closeResult != 0) {
        fprintf(stderr, "[FLASH_Lock] failed to save '%s'\n", EEPROM_FILENAME);
        return CONFIG_RESULT_FAILURE;
    }

    printf("[FLASH_Lock] saved '%s'\n", EEPROM_FILENAME);
    return CONFIG_RESULT_SUCCESS;
}

configStreamerResult_e configWriteWord(uintptr_t address, config_streamer_buffer_type_t *buffer)
{
    STATIC_ASSERT(CONFIG_STREAMER_BUFFER_SIZE == sizeof(uint32_t),
                  "CONFIG_STREAMER_BUFFER_SIZE does not match written size");

    if ((address >= (uintptr_t)eepromData) &&
        (address + sizeof(uint32_t) <= (uintptr_t)ARRAYEND(eepromData))) {
        memcpy((void *)address, buffer, sizeof(config_streamer_buffer_type_t));
    } else {
        printf("[FLASH_ProgramWord] %p out of range!\n", (void *)address);
        return CONFIG_RESULT_ADDRESS_INVALID;
    }
    return CONFIG_RESULT_SUCCESS;
}

// ============================================================================
// Hardware/peripheral stubs required by Betaflight SIMULATOR build
// ============================================================================

void timerInit(void) {}
void timerStart(const timerHardware_t *timHw) { UNUSED(timHw); }

void IOConfigGPIO(IO_t io, ioConfig_t cfg) { UNUSED(io); UNUSED(cfg); }
bool IORead(IO_t io) { UNUSED(io); return false; }
void IOWrite(IO_t io, bool hi) { UNUSED(io); UNUSED(hi); }
void IOHi(IO_t io) { UNUSED(io); }
void IOLo(IO_t io) { UNUSED(io); }
void IOToggle(IO_t io) { UNUSED(io); }
void IOInitGlobal(void) {}
IO_t IOGetByTag(ioTag_t tag) { UNUSED(tag); return NULL; }
int IO_GPIOPortIdx(IO_t io) { UNUSED(io); return -1; }

void EXTIInit(void) {}
void uartPinConfigure(const serialPinConfig_t *pSerialPinConfig) { UNUSED(pSerialPinConfig); }

bool usbCableIsInserted(void) { return false; }
bool usbCableIsActive(void) { return false; }

void spektrumBind(rxConfig_t *rxConfig) { UNUSED(rxConfig); }
void debugInit(void) {}
void unusedPinsInit(void) {}

// Stub required by unmodified pg/max7456.c when USE_MAX7456 is enabled without SPI
spiDevice_e spiDeviceByInstance(const spiResource_t *instance)
{
    UNUSED(instance);
    return SPIINVALID;
}

// ============================================================================
// Windows / MinGW compatibility helpers (avoids overriding common/string_light.c)
// ============================================================================

#ifdef _WIN32
char *strsep(char **stringp, const char *delim)
{
    char *rv = *stringp;
    if (rv) {
        *stringp += strcspn(*stringp, delim);
        if (**stringp) {
            *(*stringp)++ = '\0';
        } else {
            *stringp = 0;
        }
    }
    return rv;
}

char *strcasestr(const char *haystack, const char *needle)
{
    size_t nLen = strlen(needle);
    if (nLen == 0) {
        return (char *)haystack;
    }
    do {
        if (strncasecmp(haystack, needle, nLen) == 0) {
            return (char *)haystack;
        }
        haystack++;
    } while (*haystack);
    return NULL;
}
#endif
