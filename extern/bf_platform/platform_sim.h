#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <setjmp.h>

#include "pg/motor.h"

// Monotonic simulated clock and sleep countdown (microseconds)
extern uint64_t simitlMicrosPassed;
extern int64_t simitlSleepTimer;

// Motor outputs in [0..1000] scale (written by PWM or DShot virtual driver)
extern int16_t simitlMotorsPwm[MAX_SUPPORTED_MOTORS];

// Dynamic EEPROM file path (referenced via EEPROM_FILENAME macro in target.h)
extern char *simitlEepromFilename;

void simitlSetEepromFileName(const char *filename);
bool simitlGetBeeperState(void);
void simitlSetInitializing(bool initializing);
bool simitlConsumeDelayOccurred(void);

// Soft-reboot unwind boundary: allows systemReset() to unwind pure-C
// Betaflight frames back to bf_bridge_step() instead of hitting `while (true);`
void simitlSetResetJmpBuf(jmp_buf *env);
