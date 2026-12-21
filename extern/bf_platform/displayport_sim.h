#pragma once

#include <stdint.h>

#define SIMITL_OSD_ROWS 16
#define SIMITL_OSD_COLS 30

extern uint8_t simitlOsdScreen[SIMITL_OSD_ROWS][SIMITL_OSD_COLS];

void simitlOsdReset(void);
