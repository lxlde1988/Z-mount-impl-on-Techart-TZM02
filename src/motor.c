/* motor.c -- TCC0 dual H-bridge PWM driver matched to TZM-02 coil polarity. */
#include "board.h"
#include "clock.h"
#include "motor.h"

static void tcc0_sync_cc(void)
{
	while (TCC0->SYNCBUSY.reg & 0x0F00u) {
	}
}

static void tcc0_sync_all(void)
{
	while (TCC0->SYNCBUSY.reg) {
	}
}

void motor_attach_pins(void)
{
	PORT->Group[0].PINCFG[MOTOR_PIN_WO0].reg = PORT_PINCFG_PMUXEN;
	PORT->Group[0].PINCFG[MOTOR_PIN_WO1].reg = PORT_PINCFG_PMUXEN;
	PORT->Group[0].PMUX[MOTOR_PIN_WO0 / 2u].reg =
	        PORT_PMUX_PMUXE(MOTOR_MUX_WO01) | PORT_PMUX_PMUXO(MOTOR_MUX_WO01);

	PORT->Group[0].PINCFG[MOTOR_PIN_WO2].reg = PORT_PINCFG_PMUXEN;
	PORT->Group[0].PINCFG[MOTOR_PIN_WO3].reg = PORT_PINCFG_PMUXEN;
	PORT->Group[0].PMUX[MOTOR_PIN_WO2 / 2u].reg =
	        PORT_PMUX_PMUXE(MOTOR_MUX_WO23) | PORT_PMUX_PMUXO(MOTOR_MUX_WO23);
}

static void pair_a(uint16_t cc0, uint16_t cc1)
{
	TCC0->CC[1].reg = cc1;
	tcc0_sync_cc();
	TCC0->CC[0].reg = cc0;
	tcc0_sync_cc();
}

static void pair_b(uint16_t cc2, uint16_t cc3)
{
	TCC0->CC[2].reg = cc2;
	tcc0_sync_cc();
	TCC0->CC[3].reg = cc3;
	tcc0_sync_cc();
}

void motor_init(void)
{
	clock_enable_peripheral(GCLK_CLKCTRL_ID_TCC0_TCC1_Val, PM_APBCMASK_TCC0);
	motor_attach_pins();

	TCC0->CTRLA.reg = TCC_CTRLA_SWRST;
	while (TCC0->CTRLA.bit.SWRST || TCC0->SYNCBUSY.bit.SWRST) {
	}

	TCC0->CTRLA.reg = MOTOR_TCC_CTRLA_STOCK
	                  | TCC_CTRLA_PRESCALER(MOTOR_PWM_PRESCALER);
	TCC0->WAVE.reg  = TCC_WAVE_WAVEGEN_NPWM;
	tcc0_sync_all();

	TCC0->PER.reg = MOTOR_PWM_PERIOD;
	tcc0_sync_all();

	pair_a(0u, 0u);
	pair_b(0u, 0u);

	TCC0->CTRLA.reg |= TCC_CTRLA_ENABLE;
	tcc0_sync_all();
}

void motor_brake(void)
{
	motor_attach_pins();
	pair_a(0u, 0u);
	pair_b(0u, 0u);
}

void motor_release(void)
{
	pair_a(0u, 0u);
	pair_b(0u, 0u);

	PORT->Group[0].PINCFG[MOTOR_PIN_WO0].bit.PMUXEN = 0u;
	PORT->Group[0].PINCFG[MOTOR_PIN_WO1].bit.PMUXEN = 0u;
	PORT->Group[0].PINCFG[MOTOR_PIN_WO2].bit.PMUXEN = 0u;
	PORT->Group[0].PINCFG[MOTOR_PIN_WO3].bit.PMUXEN = 0u;
	PORT_IOBUS->Group[0].OUTSET.reg = (1u << MOTOR_PIN_WO0) | (1u << MOTOR_PIN_WO1)
	                                  | (1u << MOTOR_PIN_WO2) | (1u << MOTOR_PIN_WO3);
}

void motor_drive(int16_t duty)
{
	uint16_t mag;

	if (duty > MOTOR_DUTY_MAX) {
		duty = MOTOR_DUTY_MAX;
	} else if (duty < -MOTOR_DUTY_MAX) {
		duty = -MOTOR_DUTY_MAX;
	}

	motor_attach_pins();

	/* TZM-02 stock wiring: +duty drives CC1 (PA09) and CC2 (PA18);
	 * -duty drives CC0 (PA08) and CC3 (PA19). */
	if (duty >= 0) {
		mag = (uint16_t)duty;
		pair_a(0u, mag);
		pair_b(mag, 0u);
	} else {
		mag = (uint16_t)(-duty);
		pair_a(mag, 0u);
		pair_b(0u, mag);
	}
}
