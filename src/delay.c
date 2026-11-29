/* delay.c -- SysTick 1 ms free-running timer + cycle-accurate microsecond wait. */
#include "board.h"
#include "delay.h"

static volatile uint32_t g_millis;

void delay_init(void)
{
	SysTick->LOAD = (F_CPU / 1000u) - 1u;
	SysTick->VAL  = 0u;
	SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_TICKINT_Msk
	                | SysTick_CTRL_ENABLE_Msk;
}

void SysTick_Handler(void)
{
	g_millis++;
}

uint32_t millis(void)
{
	return g_millis;
}

uint32_t micros(void)
{
	uint32_t ms, val, pend;

	do {
		ms   = g_millis;
		val  = SysTick->VAL;
		pend = SCB->ICSR & SCB_ICSR_PENDSTSET_Msk;
	} while (ms != g_millis);

	if (pend && val > SysTick->LOAD / 2u) {
		ms++;
	}
	return ms * 1000u + (SysTick->LOAD - val) / (F_CPU / 1000000u);
}

void delay_ms(uint32_t ms)
{
	uint32_t start = g_millis;
	while ((uint32_t)(g_millis - start) < ms) {
	}
}

void delay_us(uint32_t us)
{
	uint32_t target  = us * (F_CPU / 1000000u);
	uint32_t elapsed = 0u;
	uint32_t last    = SysTick->VAL;

	while (elapsed < target) {
		uint32_t now = SysTick->VAL;
		elapsed += (last >= now) ? (last - now)
		                         : (last + SysTick->LOAD + 1u - now);
		last = now;
	}
}
