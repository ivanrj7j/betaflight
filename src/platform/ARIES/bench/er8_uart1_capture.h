#pragma once

#include <stddef.h>
#include <stdint.h>

namespace er8_bench {

constexpr unsigned rxCapacity = 2048;

struct Counters {
    uint32_t rxBytes;
    uint32_t overrunEvents;
    uint32_t parityErrors;
    uint32_t framingErrors;
    uint32_t breakEvents;
    uint32_t droppedBytes;
};

class Capture {
public:
    constexpr Capture() = default;

    template<class Uarts>
    void begin(Uarts &io)
    {
        configure(io, 0, 11);  // USB bridge logging, host requests 576000.
        configure(io, 1, 15);  // ER8 CRSF, nominal 420000.
        bootPending = true;
    }

    template<class Uarts>
    void poll(Uarts &io, uint32_t now)
    {
        serviceReceiver(io);

        if (txOffset == txSize) {
            if (bootPending) {
                queueRecord(io, 0, now, 0);
                bootPending = false;
            } else {
                queueNext(io, now);
            }
        }

        if (txOffset < txSize && (io.read(0, lsr) & thre)) {
            io.write(0, data, tx[txOffset++]);
        }
    }

    template<class Uarts>
    void reportTrap(Uarts &io, uint32_t cause, uint32_t pc, uint32_t value, uint32_t ra)
    {
        configure(io, 0, 11);
        writeWord(body + headerSize, cause);
        writeWord(body + headerSize + 4, pc);
        writeWord(body + headerSize + 8, value);
        writeWord(body + headerSize + 12, ra);
        finishRecord(4, 0, 16, [] {});

        // Terminate any previous partial record before sending the trap.
        if (!writeTrapByte(io, 0)) {
            return;
        }
        for (unsigned index = 0; index < txSize; ++index) {
            if (!writeTrapByte(io, tx[index])) {
                break;
            }
        }
    }

    const Counters &counters() const { return counts; }

private:
    static constexpr unsigned data = 0x00;
    static constexpr unsigned ier = 0x04;
    static constexpr unsigned fcr = 0x08;
    static constexpr unsigned lcr = 0x0c;
    static constexpr unsigned lsr = 0x14;
    static constexpr uint8_t thre = 0x20;
    static constexpr unsigned ringMask = rxCapacity - 1;
    static constexpr unsigned maxPayload = 256;
    static constexpr unsigned headerSize = 12;
    static constexpr unsigned bodySize = headerSize + maxPayload + 2;

    struct Sample {
        uint8_t value;
        bool gapBefore;
    };

    Sample ring[rxCapacity]{};
    uint8_t body[bodySize]{};
    uint8_t tx[bodySize + bodySize / 254 + 2]{};
    Counters counts{};
    uint32_t head = 0;
    uint32_t tail = 0;
    uint32_t sequence = 0;
    uint32_t lastCounters = 0;
    uint32_t lastRaw = 0;
    unsigned queuedGaps = 0;
    unsigned txOffset = 0;
    unsigned txSize = 0;
    bool gapPending = false;
    bool bootPending = false;

    template<class Uarts>
    static void configure(Uarts &io, unsigned port, uint8_t divisor)
    {
        io.write(port, lcr, 0x03);
        io.write(port, ier, 0);
        io.write(port, lcr, 0x83);
        io.write(port, data, divisor);
        io.write(port, ier, 0);
        io.write(port, lcr, 0x03);
        io.write(port, fcr, 0);
    }

    template<class Uarts>
    void serviceReceiver(Uarts &io)
    {
        // Reading LSR clears its error bits. Use the same read for DR and errors.
        const uint8_t status = io.read(1, lsr);
        if ((status & 0x02) != 0) {
            ++counts.overrunEvents;
            gapPending = true;
        }
        counts.parityErrors += (status >> 2) & 1U;
        counts.framingErrors += (status >> 3) & 1U;
        counts.breakEvents += (status >> 4) & 1U;
        if ((status & 1U) == 0) {
            return;
        }

        const uint8_t value = io.read(1, data);
        ++counts.rxBytes;
        if (head - tail == rxCapacity) {
            ++counts.droppedBytes;
            gapPending = true;
            return;
        }

        ring[head++ & ringMask] = {value, gapPending};
        if (gapPending) {
            ++queuedGaps;
            gapPending = false;
        }
    }

    template<class Uarts>
    void queueNext(Uarts &io, uint32_t now)
    {
        const uint32_t available = head - tail;
        if (available && ring[tail & ringMask].gapBefore) {
            ring[tail & ringMask].gapBefore = false;
            --queuedGaps;
            queueCounters(io, 3, now);
        } else if (!available && gapPending) {
            gapPending = false;
            queueCounters(io, 3, now);
        } else if (!queuedGaps && !gapPending && now - lastCounters >= 500) {
            queueCounters(io, 2, now);
        } else if (available && (available >= maxPayload || queuedGaps || gapPending || now - lastRaw >= 20)) {
            unsigned length = 0;
            while (length < available && length < maxPayload && !ring[tail & ringMask].gapBefore) {
                body[headerSize + length++] = ring[tail++ & ringMask].value;
                serviceReceiver(io);
            }
            queueRecord(io, 1, now, length);
            lastRaw = now;
        }
    }

    template<class Uarts>
    void queueCounters(Uarts &io, uint8_t kind, uint32_t now)
    {
        const uint32_t values[] = {counts.rxBytes, counts.overrunEvents, counts.parityErrors,
                                   counts.framingErrors, counts.breakEvents, counts.droppedBytes};
        for (unsigned index = 0; index < sizeof(values) / sizeof(values[0]); ++index) {
            writeWord(body + headerSize + 4 * index, values[index]);
        }
        queueRecord(io, kind, now, sizeof(values));
        lastCounters = now;
    }

    static void writeWord(uint8_t *destination, uint32_t value)
    {
        for (unsigned index = 0; index < 4; ++index) {
            destination[index] = static_cast<uint8_t>(value);
            value >>= 8;
        }
    }

    template<class Uarts>
    void queueRecord(Uarts &io, uint8_t kind, uint32_t now, unsigned length)
    {
        finishRecord(kind, now, length, [&] { serviceReceiver(io); });
    }

    template<class Service>
    void finishRecord(uint8_t kind, uint32_t now, unsigned length, Service service)
    {
        body[0] = 1;
        body[1] = kind;
        writeWord(body + 2, sequence++);
        writeWord(body + 6, now);
        body[10] = static_cast<uint8_t>(length);
        body[11] = static_cast<uint8_t>(length >> 8);

        const unsigned end = headerSize + length;
        uint16_t crc = 0xffff;
        for (unsigned index = 0; index < end; ++index) {
            crc ^= static_cast<uint16_t>(body[index]) << 8;
            for (unsigned bit = 0; bit < 8; ++bit) {
                crc = static_cast<uint16_t>((crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0));
            }
            service();
        }
        body[end] = static_cast<uint8_t>(crc);
        body[end + 1] = static_cast<uint8_t>(crc >> 8);

        unsigned block = 0;
        unsigned position = 1;
        for (unsigned index = 0; index < end + 2; ++index) {
            if (body[index] == 0) {
                tx[block] = static_cast<uint8_t>(position - block);
                block = position++;
            } else {
                tx[position++] = body[index];
                if (position - block == 255) {
                    tx[block] = 255;
                    block = position++;
                }
            }
            service();
        }
        tx[block] = static_cast<uint8_t>(position - block);
        tx[position++] = 0;
        txOffset = 0;
        txSize = position;
    }

    template<class Uarts>
    static bool writeTrapByte(Uarts &io, uint8_t value)
    {
        for (unsigned wait = 0; wait < 10000; ++wait) {
            if (io.read(0, lsr) & thre) {
                io.write(0, data, value);
                return true;
            }
        }
        return false;
    }
};

}  // namespace er8_bench
