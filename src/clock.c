/* clock.c -- SAMD21 clock initialization for TZM-02 (DFLL48M -> 48 MHz). */
#include "board.h"
#include "clock.h"

#define NVM_CAL_WORD1        (*(volatile uint32_t *)0x00806024u)
#define NVM_DFLL_COARSE_POS  26u
#define NVM_DFLL_COARSE_MASK 0x3Fu

static void gclk_sync(void)
{
	while (GCLK->STATUS.bit.SYNCBUSY) {
	}
}

void clock_init(void)
{
	/* One Flash wait state is required at 48 MHz. */
	NVMCTRL->CTRLB.bit.RWS = 1u;

	/* Enable 8 MHz internal RC (div=1) and move GCLK0 onto it while updating DFLL. */
	SYSCTRL->OSC8M.reg = (SYSCTRL->OSC8M.reg & 0xCFFF0000u) | SYSCTRL_OSC8M_ENABLE;
	while (!SYSCTRL->PCLKSR.bit.OSC8MRDY) {
	}

	GCLK->GENDIV.reg = GCLK_GENDIV_ID(2u) | GCLK_GENDIV_DIV(1u);
	gclk_sync();
	GCLK->GENCTRL.reg = GCLK_GENCTRL_ID(2u) | GCLK_GENCTRL_SRC_OSC8M | GCLK_GENCTRL_GENEN;
	gclk_sync();

	GCLK->GENDIV.reg = GCLK_GENDIV_ID(0u) | GCLK_GENDIV_DIV(1u);
	gclk_sync();
	GCLK->GENCTRL.reg = GCLK_GENCTRL_ID(0u) | GCLK_GENCTRL_SRC_OSC8M | GCLK_GENCTRL_GENEN;
	gclk_sync();

	/* Enable OSC32K on GCLK3; clear ONDEMAND (left set by bootloader) before waiting for RDY. */
	SYSCTRL->OSC32K.reg = (SYSCTRL->OSC32K.reg & SYSCTRL_OSC32K_CALIB_Msk)
	                    | SYSCTRL_OSC32K_EN32K
	                    | SYSCTRL_OSC32K_ENABLE;
	while (!SYSCTRL->PCLKSR.bit.OSC32KRDY) {
	}

	GCLK->GENDIV.reg = GCLK_GENDIV_ID(3u) | GCLK_GENDIV_DIV(1u);
	gclk_sync();
	GCLK->GENCTRL.reg = GCLK_GENCTRL_ID(3u) | GCLK_GENCTRL_SRC_OSC32K | GCLK_GENCTRL_GENEN;
	gclk_sync();

	/* DFLL48M open-loop from factory OTP COARSE calibration (errata-safe ONDEMAND clear). */
	SYSCTRL->DFLLCTRL.reg = SYSCTRL_DFLLCTRL_ENABLE;
	while (!SYSCTRL->PCLKSR.bit.DFLLRDY) {
	}

	SYSCTRL->DFLLMUL.reg = SYSCTRL_DFLLMUL_CSTEP(1u) | SYSCTRL_DFLLMUL_FSTEP(1u);

	uint32_t coarse = (NVM_CAL_WORD1 >> NVM_DFLL_COARSE_POS) & NVM_DFLL_COARSE_MASK;
	if (coarse == NVM_DFLL_COARSE_MASK) {
		coarse = 0x1Fu;
	}
	SYSCTRL->DFLLVAL.reg = SYSCTRL_DFLLVAL_COARSE(coarse) | SYSCTRL_DFLLVAL_FINE(512u);

	SYSCTRL->DFLLCTRL.reg = SYSCTRL_DFLLCTRL_ENABLE;
	while (!SYSCTRL->PCLKSR.bit.DFLLRDY) {
	}

	/* Route GCLK0 to DFLL48M (48 MHz). */
	GCLK->GENDIV.reg = GCLK_GENDIV_ID(0u) | GCLK_GENDIV_DIV(1u);
	gclk_sync();
	GCLK->GENCTRL.reg = GCLK_GENCTRL_ID(0u) | GCLK_GENCTRL_SRC_DFLL48M | GCLK_GENCTRL_GENEN;
	gclk_sync();
}

void clock_enable_peripheral(uint8_t gclk_id, uint32_t apbc_mask)
{
	PM->APBCMASK.reg |= apbc_mask;
	GCLK->CLKCTRL.reg = GCLK_CLKCTRL_ID(gclk_id) | GCLK_CLKCTRL_GEN_GCLK0 | GCLK_CLKCTRL_CLKEN;
	gclk_sync();
}
