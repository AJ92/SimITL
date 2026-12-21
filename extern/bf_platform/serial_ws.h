#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef _WIN32
#include <windows.h>
#else
#include <pthread.h>
#endif

#include "io/serial.h"

#define WS_LWS_PRE_PADDING 64
#define RX_BUFFER_SIZE     4096
#define TX_BUFFER_SIZE     4096

typedef struct {
    serialPort_t port;

    uint8_t rxBuffer[RX_BUFFER_SIZE];
    uint8_t txBuffer[TX_BUFFER_SIZE];

    // Dedicated staging buffer with LWS_PRE headroom so lws_write() never
    // overwrites live bytes in txBuffer[].
    uint8_t txStageBuf[WS_LWS_PRE_PADDING + TX_BUFFER_SIZE];

    struct lws_context *context;
    struct lws *wsi;

#ifdef _WIN32
    CRITICAL_SECTION lock;
#else
    pthread_mutex_t lock;
#endif
    bool lockInitialized;

    bool connected;
    uint16_t clientCount;
    uint8_t id;
} wsPort_t;

void wsUpdate(void);
void wsStop(void);
