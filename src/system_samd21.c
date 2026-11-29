/* system_samd21.c -- CMSIS system core clock definition for SAMD21. */
#include "samd21.h"

#define __SYSTEM_CLOCK (48000000u)

uint32_t SystemCoreClock = 1000000u;

void SystemInit(void)
{
	SystemCoreClock = 1000000u;
}

void SystemCoreClockUpdate(void)
{
	SystemCoreClock = __SYSTEM_CLOCK;
}
