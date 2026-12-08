#pragma once

#include "aries_host_mmio.h"

// Opt-in host instrumentation at the real drivers' MMIO ordering boundaries.
#undef THEJAS32_MEMORY_FENCE
#define THEJAS32_MEMORY_FENCE() do {                          \
    thejas32_host_fence_count++;                              \
    __atomic_thread_fence(__ATOMIC_SEQ_CST);                  \
    if (thejas32_host_fence_observer) {                       \
        thejas32_host_fence_observer();                       \
    }                                                        \
} while (0)
