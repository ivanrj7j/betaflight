#include "er8_uart1_capture.h"

#include "platform/bsp_thejas32.h"

namespace {

struct Uarts {
    uint8_t read(unsigned port, unsigned offset) const
    {
        return static_cast<uint8_t>(reg(port, offset));
    }

    void write(unsigned port, unsigned offset, uint8_t value) const
    {
        reg(port, offset) = value;
        asm volatile("fence iorw, iorw" ::: "memory");
    }

private:
    static volatile uint32_t &reg(unsigned port, unsigned offset)
    {
        return *reinterpret_cast<volatile uint32_t *>(THEJAS32_UART_BASE + (port << 8) + offset);
    }
};

Uarts io;
er8_bench::Capture receiver{};

uint32_t readCycles()
{
    uint32_t cycles;
    asm volatile("csrr %0, mcycle" : "=r"(cycles));
    return cycles;
}

}  // namespace

extern "C" int main()
{
    // This image polls both UARTs and requires no interrupt sources.
    asm volatile("csrci mstatus, 8\n\tcsrw mie, zero" ::: "memory");
    receiver.begin(io);

    constexpr uint32_t cyclesPerMs = 100000;
    uint32_t origin = readCycles();
    uint32_t milliseconds = 0;
    for (;;) {
        if (readCycles() - origin >= cyclesPerMs) {
            origin += cyclesPerMs;
            ++milliseconds;
        }
        receiver.poll(io, milliseconds);
    }
}

extern "C" [[noreturn]] uint32_t handle_trap(uint32_t cause, uint32_t pc, const uint32_t *frame)
{
    uint32_t value;
    asm volatile("csrr %0, mtval" : "=r"(value));
    receiver.reportTrap(io, cause, pc, value, frame[1]);
    for (;;) {
        asm volatile("wfi");
    }
}
