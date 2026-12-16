#include <stdbool.h>
#include <stdint.h>

#include "platform.h"

#include "common/crc.h"
#include "msp/msp_serial.h"
#include "io/serial_usb_mux.h"

#define USB_MUX_RX_QUEUE_SIZE 512U
#define USB_MUX_RX_QUEUE_MASK (USB_MUX_RX_QUEUE_SIZE - 1U)
#define USB_MUX_POLL_BUDGET 160U
#define USB_MUX_FRAME_TIMEOUT_US 50000
#define USB_MUX_MAVLINK_SIGNED 1U
#define USB_MUX_MAVLINK_SIGNATURE_SIZE 13U
#define USB_MUX_MAX_FRAME_SIZE (255U + 12U + USB_MUX_MAVLINK_SIGNATURE_SIZE)
#define USB_MUX_MSP_TX_RESERVE (MSP_PORT_OUTBUF_SIZE + 16U)

static serialPort_t *physicalPort;
static uint8_t mspRxQueue[USB_MUX_RX_QUEUE_SIZE];
static uint8_t mavlinkRxQueue[USB_MUX_RX_QUEUE_SIZE];
static uint8_t frame[USB_MUX_MAX_FRAME_SIZE];
static unsigned frameSize;
static unsigned expectedSize;
static timeUs_t lastByteTime;
static serialPort_t *frameDestination;
static serialPort_t mavlinkPort;

static void writeByte(serialPort_t *port, uint8_t byte)
{
    UNUSED(port);
    serialWrite(physicalPort, byte);
}

static void writeBuffer(serialPort_t *port, const void *data, int size)
{
    UNUSED(port);
    serialWriteBufNoFlush(physicalPort, data, size);
}

static void beginWrite(serialPort_t *port)
{
    UNUSED(port);
    serialBeginWrite(physicalPort);
}

static void endWrite(serialPort_t *port)
{
    UNUSED(port);
    serialEndWrite(physicalPort);
}

static bool transmitEmpty(const serialPort_t *port)
{
    UNUSED(port);
    return isSerialTransmitBufferEmpty(physicalPort);
}

static uint32_t txFree(const serialPort_t *port)
{
    const uint32_t free = serialTxBytesFree(physicalPort);
    if (port == &mavlinkPort) {
        return free > USB_MUX_MSP_TX_RESERVE ? free - USB_MUX_MSP_TX_RESERVE : 0;
    }
    return free;
}

static uint32_t rxWaiting(const serialPort_t *port)
{
    return (port->rxBufferHead - port->rxBufferTail) & USB_MUX_RX_QUEUE_MASK;
}

static uint8_t readByte(serialPort_t *port)
{
    const uint8_t byte = port->rxBuffer[port->rxBufferTail];
    port->rxBufferTail = (port->rxBufferTail + 1U) & USB_MUX_RX_QUEUE_MASK;
    return byte;
}

static const struct serialPortVTable muxVTable = {
    .serialWrite = writeByte,
    .serialTotalRxWaiting = rxWaiting,
    .serialTotalTxFree = txFree,
    .serialRead = readByte,
    .isSerialTransmitBufferEmpty = transmitEmpty,
    .writeBuf = writeBuffer,
    .beginWrite = beginWrite,
    .endWrite = endWrite,
};

static serialPort_t mspPort = {
    .vTable = &muxVTable,
    .mode = MODE_RXTX,
    .rxBuffer = mspRxQueue,
    .rxBufferSize = sizeof(mspRxQueue),
};

static serialPort_t mavlinkPort = {
    .vTable = &muxVTable,
    .mode = MODE_RXTX,
    .rxBuffer = mavlinkRxQueue,
    .rxBufferSize = sizeof(mavlinkRxQueue),
};

static void resetFrame(void)
{
    frameSize = 0;
    expectedSize = 0;
    frameDestination = NULL;
}

void ariesUsbMuxSetPhysicalPort(serialPort_t *port)
{
    physicalPort = port;
    if (port) {
        mspPort.identifier = mavlinkPort.identifier = port->identifier;
        mspPort.baudRate = mavlinkPort.baudRate = port->baudRate;
    }
    mspPort.rxBufferHead = mspPort.rxBufferTail = 0;
    mavlinkPort.rxBufferHead = mavlinkPort.rxBufferTail = 0;
    resetFrame();
}

serialPort_t *ariesUsbMuxView(serialPortFunction_e function)
{
    return function == FUNCTION_MSP ? &mspPort : &mavlinkPort;
}

static void startFrame(uint8_t byte)
{
    if (byte == '$') {
        frameDestination = &mspPort;
    } else if (byte == 0xfe || byte == 0xfd) {
        frameDestination = &mavlinkPort;
    } else {
        return;
    }
    frame[0] = byte;
    frameSize = 1;
}

static bool parseHeader(void)
{
    if (frameDestination == &mspPort) {
        if (frameSize == 2 && frame[1] != 'M' && frame[1] != 'X') {
            return false;
        }
        if (frameSize == 3 && frame[2] != '<' && frame[2] != '>') {
            return false;
        }
        if (frame[1] == 'M' && frameSize == 5) {
            expectedSize = 6U + frame[3];
            return frame[3] <= MSP_PORT_INBUF_SIZE + (frame[4] == 255U ? 6U : 0U);
        }
        if (frame[1] == 'X' && frameSize == 8) {
            const unsigned payloadSize = frame[6] | (frame[7] << 8U);
            expectedSize = 9U + payloadSize;
            return payloadSize <= MSP_PORT_INBUF_SIZE;
        }
    } else if (frame[0] == 0xfe && frameSize == 2) {
        expectedSize = 8U + frame[1];
    } else if (frame[0] == 0xfd && frameSize == 3) {
        expectedSize = 12U + frame[1];
        if (frame[2] & USB_MUX_MAVLINK_SIGNED) {
            expectedSize += USB_MUX_MAVLINK_SIGNATURE_SIZE;
        }
        return (frame[2] & ~USB_MUX_MAVLINK_SIGNED) == 0;
    }
    return true;
}

static bool mspChecksumValid(void)
{
    if (frame[1] == 'M' && frame[4] == 255U) {
        if (frame[3] < 6U || (unsigned)(frame[8] | (frame[9] << 8U)) + 6U != frame[3]) {
            return false;
        }
    }
    uint8_t checksum = 0;
    for (unsigned i = 3; i < frameSize - 1U; i++) {
        checksum = frame[1] == 'M' ? checksum ^ frame[i] : crc8_dvb_s2(checksum, frame[i]);
    }
    return checksum == frame[frameSize - 1U];
}

static void receiveByte(uint8_t byte)
{
    if (!frameDestination) {
        startFrame(byte);
        return;
    }

    frame[frameSize++] = byte;
    if (expectedSize == 0 && !parseHeader()) {
        resetFrame();
        startFrame(byte);
        return;
    }
    if (frameSize != expectedSize) {
        return;
    }

    serialPort_t *destination = frameDestination;
    // Each downstream parser receives complete frames. MAVLink validates its
    // message-specific CRC and optional signature in the original parser.
    if ((destination != &mspPort || mspChecksumValid())
        && USB_MUX_RX_QUEUE_MASK - rxWaiting(destination) >= frameSize) {
        unsigned head = destination->rxBufferHead;
        for (unsigned i = 0; i < frameSize; i++) {
            destination->rxBuffer[head] = frame[i];
            head = (head + 1U) & USB_MUX_RX_QUEUE_MASK;
        }
        destination->rxBufferHead = head;
    }
    resetFrame();
}

void ariesUsbMuxPoll(timeUs_t now)
{
    if (!physicalPort) {
        return;
    }

    if (frameSize && cmpTimeUs(now, lastByteTime) >= USB_MUX_FRAME_TIMEOUT_US) {
        resetFrame();
    }
    unsigned waiting = serialRxBytesWaiting(physicalPort);
    if (waiting > USB_MUX_POLL_BUDGET) {
        waiting = USB_MUX_POLL_BUDGET;
    }
    while (waiting--) {
        lastByteTime = now;
        receiveByte(serialRead(physicalPort));
    }
}
