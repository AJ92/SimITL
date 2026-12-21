/*
 * WebSocket UART transport for SimITL.
 *
 * Implements Betaflight's platform uartOpen() contract directly so upstream
 * io/serial.c runs completely unmodified (replacing drivers/serial_tcp.c).
 *
 * Thread-safe between the Betaflight scheduler thread (wsWrite/wsRead/uartOpen)
 * and SimITL's wsUpdateThread (lws_service callbacks).
 */

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "platform.h"

#include "build/build_config.h"
#include "common/utils.h"
#include "drivers/serial_uart.h"
#include "io/serial.h"

#include "serial_ws.h"

#if !defined(LWS_PLUGIN_STATIC)
#define LWS_DLL
#define LWS_INTERNAL
#include <libwebsockets.h>
#endif

#define BASE_PORT 5760

static const struct serialPortVTable wsVTable; // Forward
static wsPort_t wsSerialPorts[SERIAL_PORT_COUNT];
static bool wsPortInitialized[SERIAL_PORT_COUNT];
static struct lws_protocols wsPortProtocols[SERIAL_PORT_COUNT][2];

static void wsLockInit(wsPort_t *s)
{
    if (s->lockInitialized) {
        return;
    }
#ifdef _WIN32
    InitializeCriticalSection(&s->lock);
#else
    pthread_mutex_init(&s->lock, NULL);
#endif
    s->lockInitialized = true;
}

static void wsLock(wsPort_t *s)
{
    if (!s->lockInitialized) {
        return;
    }
#ifdef _WIN32
    EnterCriticalSection(&s->lock);
#else
    pthread_mutex_lock(&s->lock);
#endif
}

static void wsUnlock(wsPort_t *s)
{
    if (!s->lockInitialized) {
        return;
    }
#ifdef _WIN32
    LeaveCriticalSection(&s->lock);
#else
    pthread_mutex_unlock(&s->lock);
#endif
}

static uint32_t wsTxBytesWaitingLocked(const wsPort_t *s)
{
    if (s->port.txBufferHead >= s->port.txBufferTail) {
        return s->port.txBufferHead - s->port.txBufferTail;
    }
    return s->port.txBufferSize + s->port.txBufferHead - s->port.txBufferTail;
}

static int callback_minimal(struct lws *wsi, enum lws_callback_reasons reason, void *user, void *in, size_t len)
{
    UNUSED(user);
    if (!wsi) {
        return 0;
    }

    const struct lws_protocols *proto = lws_get_protocol(wsi);
    if (!proto || !proto->name || strcmp(proto->name, "binary") != 0) {
        return 0;
    }

    wsPort_t *wsPort = (wsPort_t *)proto->user;
    if (!wsPort) {
        return 0;
    }

    switch (reason) {
    case LWS_CALLBACK_ESTABLISHED:
        wsLock(wsPort);
        wsPort->wsi = wsi;
        wsPort->connected = true;
        wsPort->clientCount++;
        // Clear any stale unread/unsent bytes on a fresh connection
        wsPort->port.rxBufferHead = wsPort->port.rxBufferTail = 0;
        wsPort->port.txBufferHead = wsPort->port.txBufferTail = 0;
        fprintf(stderr, "New WebSocket connection on UART%u (clients=%u)\n",
                (unsigned)(wsPort->id + 1), (unsigned)wsPort->clientCount);
        wsUnlock(wsPort);
        break;

    case LWS_CALLBACK_CLOSED:
        wsLock(wsPort);
        if (wsPort->clientCount > 0) {
            wsPort->clientCount--;
        }
        if (wsPort->wsi == wsi) {
            wsPort->wsi = NULL;
        }
        if (wsPort->clientCount == 0) {
            wsPort->connected = false;
            wsPort->port.txBufferTail = wsPort->port.txBufferHead;
        }
        wsUnlock(wsPort);
        break;

    case LWS_CALLBACK_SERVER_WRITEABLE: {
        // Copy out into a dedicated LWS_PRE-padded staging buffer under lock
        // and perform at most ONE lws_write() per writable callback.
        size_t chunk = 0;
        bool moreData = false;

        wsLock(wsPort);
        if (wsPort->wsi == wsi && wsPort->connected) {
            const uint32_t avail = wsTxBytesWaitingLocked(wsPort);
            if (avail > 0) {
                const uint32_t maxChunk = TX_BUFFER_SIZE - 1;
                chunk = (avail > maxChunk) ? maxChunk : avail;

                uint8_t *dst = &wsPort->txStageBuf[LWS_PRE];
                uint32_t tail = wsPort->port.txBufferTail;
                const uint32_t size = wsPort->port.txBufferSize;

                const uint32_t firstPart = (tail + chunk <= size) ? (uint32_t)chunk : (size - tail);
                memcpy(dst, (const void *)&wsPort->port.txBuffer[tail], firstPart);
                if (firstPart < chunk) {
                    memcpy(dst + firstPart, (const void *)&wsPort->port.txBuffer[0], chunk - firstPart);
                }

                wsPort->port.txBufferTail = (tail + (uint32_t)chunk) % size;
                moreData = (wsTxBytesWaitingLocked(wsPort) > 0);
            }
        }
        wsUnlock(wsPort);

        if (chunk > 0) {
            int m = lws_write(wsi, &wsPort->txStageBuf[LWS_PRE], chunk, LWS_WRITE_BINARY);
            if (m < 0) {
                lwsl_err("ERROR %d writing to ws\n", m);
                return -1;
            }
            if (moreData) {
                lws_callback_on_writable(wsi);
            }
        }
        break;
    }

    case LWS_CALLBACK_RECEIVE: {
        const uint8_t *data = (const uint8_t *)in;
        wsLock(wsPort);
        if (wsPort->wsi == wsi && wsPort->connected && data && len > 0) {
            for (size_t i = 0; i < len; i++) {
                uint32_t nextHead = wsPort->port.rxBufferHead + 1;
                if (nextHead >= wsPort->port.rxBufferSize) {
                    nextHead = 0;
                }
                if (nextHead == wsPort->port.rxBufferTail) {
                    // RX buffer full; drop excess to avoid corrupting unread bytes
                    break;
                }
                wsPort->port.rxBuffer[wsPort->port.rxBufferHead] = data[i];
                wsPort->port.rxBufferHead = nextHead;
            }
        }
        wsUnlock(wsPort);
        break;
    }

    default:
        break;
    }

    return 0;
}

static wsPort_t *wsReconfigure(wsPort_t *s, int id)
{
    if (wsPortInitialized[id]) {
        return s;
    }

    wsLockInit(s);
    wsLock(s);
    s->connected = false;
    s->clientCount = 0;
    s->wsi = NULL;
    s->id = (uint8_t)id;

    // Each UART gets its own protocol entry so multiple ports don't clobber `user`
    memset(wsPortProtocols[id], 0, sizeof(wsPortProtocols[id]));
    wsPortProtocols[id][0].name = "binary";
    wsPortProtocols[id][0].callback = callback_minimal;
    wsPortProtocols[id][0].user = (void *)s;
    wsUnlock(s);

    struct lws_context_creation_info info;
    lws_set_log_level(LLL_USER | LLL_ERR | LLL_WARN | LLL_NOTICE, NULL);
    memset(&info, 0, sizeof(info));
    info.port = BASE_PORT + id + 1;
    info.mounts = NULL;
    info.protocols = wsPortProtocols[id];
    info.vhost_name = "localhost";
    info.options = LWS_SERVER_OPTION_HTTP_HEADERS_SECURITY_BEST_PRACTICES_ENFORCE;

    s->context = lws_create_context(&info);
    if (!s->context) {
        fprintf(stderr, "init port %u for UART%u failed!!\n",
                (unsigned)BASE_PORT + id + 1, (unsigned)id + 1);
        return NULL;
    }

    fprintf(stderr, "init port %u for UART%u\n",
            (unsigned)BASE_PORT + id + 1, (unsigned)id + 1);
    wsPortInitialized[id] = true;
    return s;
}

serialPort_t *uartOpen(serialPortIdentifier_e identifier,
                       serialReceiveCallbackPtr rxCallback,
                       void *rxCallbackData,
                       uint32_t baudRate,
                       portMode_e mode,
                       portOptions_e options)
{
    wsPort_t *s = NULL;

    int id = findSerialPortIndexByIdentifier(identifier);
    fprintf(stderr, "[ws-serial] opening websocket '%d'...\n", id);
    if (id >= 0 && id < (int)ARRAYLEN(wsSerialPorts)) {
        s = wsReconfigure(&wsSerialPorts[id], id);
    }

    if (!s) {
        return NULL;
    }

    wsLock(s);
    s->port.vTable = &wsVTable;
    s->port.rxBufferHead = s->port.rxBufferTail = 0;
    s->port.txBufferHead = s->port.txBufferTail = 0;
    s->port.rxBufferSize = RX_BUFFER_SIZE;
    s->port.txBufferSize = TX_BUFFER_SIZE;
    s->port.rxBuffer = s->rxBuffer;
    s->port.txBuffer = s->txBuffer;

    s->port.rxCallback = rxCallback;
    s->port.rxCallbackData = rxCallbackData;
    s->port.mode = mode;
    s->port.baudRate = baudRate;
    s->port.options = options;
    wsUnlock(s);

    return (serialPort_t *)s;
}

static uint32_t wsTotalRxBytesWaiting(const serialPort_t *instance)
{
    wsPort_t *s = (wsPort_t *)instance;
    wsLock(s);
    uint32_t count;
    if (s->port.rxBufferHead >= s->port.rxBufferTail) {
        count = s->port.rxBufferHead - s->port.rxBufferTail;
    } else {
        count = s->port.rxBufferSize + s->port.rxBufferHead - s->port.rxBufferTail;
    }
    wsUnlock(s);
    return count;
}

static uint32_t wsTotalTxBytesFree(const serialPort_t *instance)
{
    wsPort_t *s = (wsPort_t *)instance;
    wsLock(s);
    uint32_t bytesUsed = wsTxBytesWaitingLocked(s);
    uint32_t bytesFree = (s->port.txBufferSize - 1) - bytesUsed;
    wsUnlock(s);
    return bytesFree;
}

static bool isWsTransmitBufferEmpty(const serialPort_t *instance)
{
    wsPort_t *s = (wsPort_t *)instance;
    wsLock(s);
    bool empty = (!s->connected || s->wsi == NULL || s->port.txBufferTail == s->port.txBufferHead);
    wsUnlock(s);
    return empty;
}

static uint8_t wsRead(serialPort_t *instance)
{
    wsPort_t *s = (wsPort_t *)instance;
    wsLock(s);
    uint8_t ch = 0;
    if (s->port.rxBufferTail != s->port.rxBufferHead) {
        ch = s->port.rxBuffer[s->port.rxBufferTail];
        if (s->port.rxBufferTail + 1 >= s->port.rxBufferSize) {
            s->port.rxBufferTail = 0;
        } else {
            s->port.rxBufferTail++;
        }
    }
    wsUnlock(s);
    return ch;
}

static void wsWrite(serialPort_t *instance, uint8_t ch)
{
    wsPort_t *s = (wsPort_t *)instance;
    struct lws_context *ctxToWake = NULL;

    wsLock(s);
    if (!s->connected || s->wsi == NULL) {
        // Drop TX bytes when no client is connected so callers never block
        s->port.txBufferTail = s->port.txBufferHead;
        wsUnlock(s);
        return;
    }

    uint32_t nextHead = s->port.txBufferHead + 1;
    if (nextHead >= s->port.txBufferSize) {
        nextHead = 0;
    }
    if (nextHead != s->port.txBufferTail) {
        s->port.txBuffer[s->port.txBufferHead] = ch;
        s->port.txBufferHead = nextHead;
    }
    ctxToWake = s->context;
    wsUnlock(s);

    if (ctxToWake) {
        lws_cancel_service(ctxToWake);
    }
}

void wsUpdate(void)
{
    for (int i = 0; i < SERIAL_PORT_COUNT; i++) {
        if (wsPortInitialized[i] && wsSerialPorts[i].context) {
            wsPort_t *ws = &wsSerialPorts[i];

            wsLock(ws);
            struct lws *wsi = (ws->connected && wsTxBytesWaitingLocked(ws) > 0) ? ws->wsi : NULL;
            wsUnlock(ws);

            if (wsi) {
                lws_callback_on_writable(wsi);
            }

            // Short timeout so TX wakes promptly and shutdown stays responsive
            int n = lws_service(ws->context, 10);
            if (n < 0) {
                fprintf(stderr, "service port %u for UART%u failed!!\n",
                        (unsigned)BASE_PORT + ws->id + 1, (unsigned)ws->id + 1);
            }
        }
    }
}

void wsStop(void)
{
    for (int i = 0; i < SERIAL_PORT_COUNT; i++) {
        if (wsPortInitialized[i]) {
            wsPortInitialized[i] = false;
            wsPort_t *ws = &wsSerialPorts[i];
            if (ws->context) {
                lws_context_destroy(ws->context);
                ws->context = NULL;
            }
        }
    }
}

static const struct serialPortVTable wsVTable = {
    .serialWrite = wsWrite,
    .serialTotalRxWaiting = wsTotalRxBytesWaiting,
    .serialTotalTxFree = wsTotalTxBytesFree,
    .serialRead = wsRead,
    .serialSetBaudRate = NULL,
    .isSerialTransmitBufferEmpty = isWsTransmitBufferEmpty,
    .setMode = NULL,
    .setCtrlLineStateCb = NULL,
    .setBaudRateCb = NULL,
    .writeBuf = NULL,
    .beginWrite = NULL,
    .endWrite = NULL,
};
