#pragma once

#include "common/time.h"
#include "drivers/serial.h"
#include "io/serial.h"

void ariesUsbMuxSetPhysicalPort(serialPort_t *port);
serialPort_t *ariesUsbMuxView(serialPortFunction_e function);
void ariesUsbMuxPoll(timeUs_t now);
