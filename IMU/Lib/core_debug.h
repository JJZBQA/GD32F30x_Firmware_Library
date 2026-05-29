#pragma once
#include "gd32f30x.h"
#include <stdint.h>

#define DWT_CYCCNT_PER_US   ((uint32_t)(SystemCoreClock / 1000000UL))

void dwt_init(void);
uint32_t dwt_cycles(void);
uint64_t dwt_timestamp_us(void);
