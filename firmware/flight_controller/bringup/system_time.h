#ifndef SYSTEM_TIME_H
#define SYSTEM_TIME_H

#include <stdint.h>

void SYSTEM_TIME_Init(void);
uint32_t SYSTEM_TIME_GetCycles(void);
uint32_t SYSTEM_TIME_CyclesFromMs(uint32_t milliseconds);

#endif
