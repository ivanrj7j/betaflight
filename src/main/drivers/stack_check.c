/*
 * This file is part of Cleanflight and Betaflight.
 *
 * Cleanflight and Betaflight are free software. You can redistribute
 * this software and/or modify this software under the terms of the
 * GNU General Public License as published by the Free Software
 * Foundation, either version 3 of the License, or (at your option)
 * any later version.
 *
 * Cleanflight and Betaflight are distributed in the hope that they
 * will be useful, but WITHOUT ANY WARRANTY; without even the implied
 * warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "platform.h"

#include "build/debug.h"

#include "common/utils.h"

#include "drivers/stack_check.h"

#define STACK_FILL_CHAR 0xa5
#define STACK_FILL_WORD 0xa5a5a5a5U
// Must strictly exceed the 304 B UART1+CRSF RX interrupt frame chain on ARIESV3 (RT7-01)
#define STACK_LOW_MARGIN_BYTES 512U
// Bound each 10 Hz watermark pass to 512 B (128 words) so it fits inside a 125 us gyro slot (RT7-03)
#define STACK_SCAN_BYTES_PER_TICK 512U

extern char _estack; // end of stack, declared in .LD file
extern char _Min_Stack_Size; // declared in .LD file

/*
 * The ARM processor uses a full descending stack. This means the stack pointer holds the address
 * of the last stacked item in memory. When the processor pushes a new item onto the stack,
 * it decrements the stack pointer and then writes the item to the new memory location.
 *
 *
 * RAM layout is generally as below, although some targets vary
 *
 * F1 Boards
 * RAM is origin 0x20000000 length 20K that is:
 * 0x20000000 to 0x20005000
 *
 * F3 Boards
 * RAM is origin 0x20000000 length 40K that is:
 * 0x20000000 to 0x2000a000
 *
 * F4 Boards
 * RAM is origin 0x20000000 length 128K that is:
 * 0x20000000 to 0x20020000
 *
 * See the linker scripts for actual stack configuration.
 */

#ifdef USE_STACK_CHECK

static volatile uint32_t usedStackSize;
static volatile uint32_t freeStackMargin;
static volatile bool stackLowWater;

void taskStackCheck(timeUs_t currentTimeUs)
{
    UNUSED(currentTimeUs);

    char * const stackHighMem = &_estack;
    const uint32_t stackSize = (uint32_t)(uintptr_t)&_Min_Stack_Size;
    char * const stackLowMem = stackHighMem - stackSize;
    const char * const stackCurrent = (char *)&stackLowMem;
    const char * const scanLimit =
        ((uintptr_t)stackCurrent >= (uintptr_t)stackLowMem && (uintptr_t)stackCurrent <= (uintptr_t)stackHighMem)
            ? stackCurrent
            : stackHighMem;

    static char *trackedLowMem;
    static char *trackedHighMem;
    static char *lowWaterPtr;
    static char *scanCursor;

    if (trackedLowMem != stackLowMem || trackedHighMem != stackHighMem) {
        trackedLowMem = stackLowMem;
        trackedHighMem = stackHighMem;
        lowWaterPtr = stackHighMem;
        scanCursor = stackLowMem;
    }

    if (scanLimit < lowWaterPtr) {
        lowWaterPtr = (char *)scanLimit;
    }

    if (scanCursor < stackLowMem || scanCursor >= lowWaterPtr) {
        scanCursor = stackLowMem;
    }

    const size_t remainingSlice = (size_t)(lowWaterPtr - scanCursor);
    const size_t sliceBytes = (remainingSlice > STACK_SCAN_BYTES_PER_TICK) ? STACK_SCAN_BYTES_PER_TICK : remainingSlice;
    char * const chunkEnd = scanCursor + sliceBytes;
    char *p = scanCursor;
    bool foundModified = false;

    while (p < chunkEnd && ((uintptr_t)p & 3U) != 0U) {
        if (*p != (char)STACK_FILL_CHAR) {
            foundModified = true;
            break;
        }
        ++p;
    }

    while (!foundModified && (size_t)(chunkEnd - p) >= sizeof(uint32_t)) {
        uint32_t word = 0U;
        memcpy(&word, p, sizeof(word));
        if (word != STACK_FILL_WORD) {
            for (size_t i = 0; i < sizeof(uint32_t); i++) {
                if (p[i] != (char)STACK_FILL_CHAR) {
                    p += i;
                    foundModified = true;
                    break;
                }
            }
            break;
        }
        p += sizeof(uint32_t);
    }

    while (!foundModified && p < chunkEnd) {
        if (*p != (char)STACK_FILL_CHAR) {
            foundModified = true;
            break;
        }
        ++p;
    }

    if (foundModified) {
        lowWaterPtr = p;
        scanCursor = stackLowMem;
    } else {
        scanCursor = (chunkEnd >= lowWaterPtr) ? stackLowMem : chunkEnd;
    }

    const uint32_t used = (uint32_t)(stackHighMem - lowWaterPtr);
    const uint32_t remaining = (uint32_t)(lowWaterPtr - stackLowMem);
    usedStackSize = (used > stackSize) ? stackSize : used;
    freeStackMargin = remaining;
    if (remaining < STACK_LOW_MARGIN_BYTES) {
        stackLowWater = true;
    }

    DEBUG_SET(DEBUG_STACK, 0, (uint32_t)(uintptr_t)stackHighMem & 0xffff);  //!< Stack High Address
    DEBUG_SET(DEBUG_STACK, 1, (uint32_t)(uintptr_t)stackLowMem & 0xffff);   //!< Stack Low Address
    DEBUG_SET(DEBUG_STACK, 2, (uint32_t)(uintptr_t)stackCurrent & 0xffff);  //!< Current Stack Pointer
    DEBUG_SET(DEBUG_STACK, 3, (uint32_t)(uintptr_t)lowWaterPtr & 0xffff);   //!< Lowest Untouched Address
}

uint32_t stackUsedSize(void)
{
    return usedStackSize;
}

uint32_t stackFreeSize(void)
{
    return freeStackMargin;
}

bool stackCheckIsLow(void)
{
    return stackLowWater;
}
#endif

uint32_t stackTotalSize(void)
{
    return (uint32_t)(intptr_t)&_Min_Stack_Size;
}

uint32_t stackHighMem(void)
{
    return (uint32_t)(intptr_t)&_estack;
}
