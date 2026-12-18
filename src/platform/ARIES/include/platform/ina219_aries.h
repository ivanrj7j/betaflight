#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "common/time.h"

#define ARIES_INA219_ADDRESS 0x40U
#define ARIES_INA219_CONFIG_REG 0x00U
#define ARIES_INA219_BUS_VOLTAGE_REG 0x02U

typedef enum {
    ARIES_INA219_WAITING,
    ARIES_INA219_READY,
    ARIES_INA219_NOT_READY,
    ARIES_INA219_I2C_ERROR,
    ARIES_INA219_INVALID,
    ARIES_INA219_STALE,
} ariesIna219Status_e;

typedef struct {
    timeUs_t sampledAt;
    uint32_t reads;
    uint16_t raw;
    uint16_t millivolts;
    ariesIna219Status_e status;
    uint16_t configWord;
    bool configValid;
} ariesIna219Sample_t;

void ariesIna219Init(void);
void ariesIna219Update(timeUs_t now);
void ariesIna219RequestConfig(void);
ariesIna219Sample_t ariesIna219GetSample(timeUs_t now);
