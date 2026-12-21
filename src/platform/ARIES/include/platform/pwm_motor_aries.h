#pragma once

#include <stdint.h>

// Latest scheduled pulse command in microseconds. Zero denotes a disabled output.
uint16_t ariesPwmMotorCommandUs(unsigned index);
