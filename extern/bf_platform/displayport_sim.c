/*
 * Virtual MAX7456-compatible DisplayPort driver for SimITL.
 *
 * Implements max7456DisplayPortInit() (replacing io/displayport_max7456.c)
 * so Betaflight reports OSD_FLAGS_OSD_HARDWARE_MAX_7456 + DEVICE_DETECTED and
 * boardType = 2 to Betaflight Configurator, while rendering into a 16x30
 * dual-layer character framebuffer for the game client.
 *
 * Compiles cleanly against unmodified upstream cli/settings.c and pg/max7456.c.
 */

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "platform.h"

#ifdef USE_MAX7456

#include "common/utils.h"
#include "drivers/display.h"
#include "io/displayport_max7456.h"
#include "pg/vcd.h"

#include "displayport_sim.h"

uint8_t simitlOsdScreen[SIMITL_OSD_ROWS][SIMITL_OSD_COLS];

static uint8_t osdBackBuffer[SIMITL_OSD_ROWS][SIMITL_OSD_COLS];
static uint8_t osdForeground[SIMITL_OSD_ROWS][SIMITL_OSD_COLS];
static uint8_t osdBackground[SIMITL_OSD_ROWS][SIMITL_OSD_COLS];
static uint8_t currentLayer = 0; // 0 foreground, 1 background

static displayPort_t simDisplayPort;

extern unsigned int resumeRefreshAt;

void simitlOsdReset(void)
{
    memset(simitlOsdScreen, 0, sizeof(simitlOsdScreen));
    memset(osdBackBuffer, 0, sizeof(osdBackBuffer));
    memset(osdForeground, 0, sizeof(osdForeground));
    memset(osdBackground, 0, sizeof(osdBackground));
    currentLayer = 0;
}

static int grab(displayPort_t *displayPort)
{
    UNUSED(displayPort);
#ifdef USE_OSD
    resumeRefreshAt = 0;
#endif
    return 0;
}

static int release(displayPort_t *displayPort)
{
    UNUSED(displayPort);
    return 0;
}

static int clearScreen(displayPort_t *displayPort, displayClearOption_e options)
{
    UNUSED(displayPort);
    UNUSED(options);
    memset(osdBackBuffer, 0, sizeof(osdBackBuffer));
    if (currentLayer == 1) {
        memset(osdBackground, 0, sizeof(osdBackground));
    } else {
        memset(osdForeground, 0, sizeof(osdForeground));
    }
    return 0;
}

static bool drawScreen(displayPort_t *displayPort)
{
    UNUSED(displayPort);
    memcpy(osdBackBuffer, osdBackground, sizeof(osdBackBuffer));
    const uint8_t *src = (const uint8_t *)osdForeground;
    uint8_t *dst = (uint8_t *)osdBackBuffer;
    for (int i = 0; i < (SIMITL_OSD_ROWS * SIMITL_OSD_COLS); i++) {
        if (src[i] != 0) {
            dst[i] = src[i];
        }
    }
    memcpy(simitlOsdScreen, osdBackBuffer, sizeof(simitlOsdScreen));
    return false;
}

static int screenSize(const displayPort_t *displayPort)
{
    UNUSED(displayPort);
    return SIMITL_OSD_ROWS * SIMITL_OSD_COLS;
}

static int writeSys(displayPort_t *displayPort, uint8_t x, uint8_t y, displayPortSystemElement_e systemElement)
{
    UNUSED(displayPort);
    UNUSED(x);
    UNUSED(y);
    UNUSED(systemElement);
    return 0;
}

static int writeString(displayPort_t *displayPort, uint8_t x, uint8_t y, uint8_t attr, const char *s)
{
    UNUSED(displayPort);
    UNUSED(attr);
    if (!s || y >= SIMITL_OSD_ROWS) {
        return 0;
    }

    uint8_t *target = (currentLayer == 1) ? (uint8_t *)osdBackground : (uint8_t *)osdForeground;
    for (int i = 0; s[i] && (x + i) < SIMITL_OSD_COLS; i++) {
        target[(y * SIMITL_OSD_COLS) + (x + i)] = (uint8_t)s[i];
    }
    return 0;
}

static int writeChar(displayPort_t *displayPort, uint8_t x, uint8_t y, uint8_t attr, uint8_t c)
{
    UNUSED(displayPort);
    UNUSED(attr);
    if (x >= SIMITL_OSD_COLS || y >= SIMITL_OSD_ROWS) {
        return 0;
    }

    uint8_t *target = (currentLayer == 1) ? (uint8_t *)osdBackground : (uint8_t *)osdForeground;
    target[(y * SIMITL_OSD_COLS) + x] = c;
    return 0;
}

static bool isTransferInProgress(const displayPort_t *displayPort)
{
    UNUSED(displayPort);
    return false;
}

static bool isSynced(const displayPort_t *displayPort)
{
    UNUSED(displayPort);
    return true;
}

static int heartbeat(displayPort_t *displayPort)
{
    UNUSED(displayPort);
    return 0;
}

static void redraw(displayPort_t *displayPort)
{
    drawScreen(displayPort);
}

static uint32_t txBytesFree(const displayPort_t *displayPort)
{
    UNUSED(displayPort);
    return UINT32_MAX;
}

static bool layerSupported(displayPort_t *displayPort, displayPortLayer_e layer)
{
    UNUSED(displayPort);
    return (layer == DISPLAYPORT_LAYER_FOREGROUND || layer == DISPLAYPORT_LAYER_BACKGROUND);
}

static bool layerSelect(displayPort_t *displayPort, displayPortLayer_e layer)
{
    UNUSED(displayPort);
    switch (layer) {
    case DISPLAYPORT_LAYER_FOREGROUND:
        currentLayer = 0;
        return true;
    case DISPLAYPORT_LAYER_BACKGROUND:
        currentLayer = 1;
        return true;
    default:
        return false;
    }
}

static bool layerCopy(displayPort_t *displayPort, displayPortLayer_e destLayer, displayPortLayer_e sourceLayer)
{
    UNUSED(displayPort);
    if (sourceLayer == DISPLAYPORT_LAYER_FOREGROUND && destLayer == DISPLAYPORT_LAYER_BACKGROUND) {
        memcpy(osdBackground, osdForeground, sizeof(osdBackground));
        return true;
    }
    if (sourceLayer == DISPLAYPORT_LAYER_BACKGROUND && destLayer == DISPLAYPORT_LAYER_FOREGROUND) {
        memcpy(osdForeground, osdBackground, sizeof(osdForeground));
        return true;
    }
    return false;
}

static bool writeFontCharacter(displayPort_t *instance, uint16_t addr, const struct osdCharacter_s *chr)
{
    UNUSED(instance);
    UNUSED(addr);
    UNUSED(chr);
    return true;
}

static void fontUpdateCompletion(displayPort_t *displayPort)
{
    UNUSED(displayPort);
}

static bool checkReady(displayPort_t *displayPort, bool rescan)
{
    UNUSED(displayPort);
    UNUSED(rescan);
    return true;
}

static void beginTransaction(displayPort_t *displayPort, displayTransactionOption_e opts)
{
    UNUSED(displayPort);
    UNUSED(opts);
}

static void commitTransaction(displayPort_t *displayPort)
{
    UNUSED(displayPort);
}

static bool getCanvas(struct displayCanvas_s *canvas, const displayPort_t *displayPort)
{
    UNUSED(canvas);
    UNUSED(displayPort);
    return false;
}

static void setBackgroundType(displayPort_t *displayPort, displayPortBackground_e backgroundType)
{
    UNUSED(displayPort);
    UNUSED(backgroundType);
}

static const displayPortVTable_t simDispVTable = {
    .grab = grab,
    .release = release,
    .clearScreen = clearScreen,
    .drawScreen = drawScreen,
    .screenSize = screenSize,
    .writeSys = writeSys,
    .writeString = writeString,
    .writeChar = writeChar,
    .isTransferInProgress = isTransferInProgress,
    .heartbeat = heartbeat,
    .redraw = redraw,
    .isSynced = isSynced,
    .txBytesFree = txBytesFree,
    .layerSupported = layerSupported,
    .layerSelect = layerSelect,
    .layerCopy = layerCopy,
    .writeFontCharacter = writeFontCharacter,
    .checkReady = checkReady,
    .beginTransaction = beginTransaction,
    .commitTransaction = commitTransaction,
    .getCanvas = getCanvas,
    .setBackgroundType = setBackgroundType,
    .fontUpdateCompletion = fontUpdateCompletion,
};

bool max7456DisplayPortInit(const vcdProfile_t *vcdProfile, displayPort_t **displayPort)
{
    UNUSED(vcdProfile);

    simitlOsdReset();
    simDisplayPort.rows = SIMITL_OSD_ROWS;
    simDisplayPort.cols = SIMITL_OSD_COLS;
    displayInit(&simDisplayPort, &simDispVTable, DISPLAYPORT_DEVICE_TYPE_MAX7456);

    *displayPort = &simDisplayPort;
    return true;
}

#endif // USE_MAX7456
