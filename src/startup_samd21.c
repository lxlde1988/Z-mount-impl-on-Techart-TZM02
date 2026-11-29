/* startup_samd21.c -- Cortex-M0+ startup and vector table for SAMD21E17A at 0x5000. */
#include "samd21.h"

extern uint32_t _sfixed;
extern uint32_t _etext;
extern uint32_t _srelocate;
extern uint32_t _erelocate;
extern uint32_t _szero;
extern uint32_t _ezero;
extern uint32_t _estack;

int main(void);
void Dummy_Handler(void);
void Reset_Handler(void);

void NMI_Handler(void)       __attribute__((weak, alias("Dummy_Handler")));
void HardFault_Handler(void) __attribute__((weak, alias("Dummy_Handler")));
void SVC_Handler(void)       __attribute__((weak, alias("Dummy_Handler")));
void PendSV_Handler(void)    __attribute__((weak, alias("Dummy_Handler")));
void SysTick_Handler(void)   __attribute__((weak, alias("Dummy_Handler")));

void PM_Handler(void)        __attribute__((weak, alias("Dummy_Handler")));
void SYSCTRL_Handler(void)   __attribute__((weak, alias("Dummy_Handler")));
void WDT_Handler(void)       __attribute__((weak, alias("Dummy_Handler")));
void RTC_Handler(void)       __attribute__((weak, alias("Dummy_Handler")));
void EIC_Handler(void)       __attribute__((weak, alias("Dummy_Handler")));
void NVMCTRL_Handler(void)   __attribute__((weak, alias("Dummy_Handler")));
void DMAC_Handler(void)      __attribute__((weak, alias("Dummy_Handler")));
#ifdef ID_USB
void USB_Handler(void)       __attribute__((weak, alias("Dummy_Handler")));
#endif
void EVSYS_Handler(void)     __attribute__((weak, alias("Dummy_Handler")));
void SERCOM0_Handler(void)   __attribute__((weak, alias("Dummy_Handler")));
void SERCOM1_Handler(void)   __attribute__((weak, alias("Dummy_Handler")));
void SERCOM2_Handler(void)   __attribute__((weak, alias("Dummy_Handler")));
void SERCOM3_Handler(void)   __attribute__((weak, alias("Dummy_Handler")));
void TCC0_Handler(void)      __attribute__((weak, alias("Dummy_Handler")));
void TCC1_Handler(void)      __attribute__((weak, alias("Dummy_Handler")));
void TCC2_Handler(void)      __attribute__((weak, alias("Dummy_Handler")));
void TC3_Handler(void)       __attribute__((weak, alias("Dummy_Handler")));
void TC4_Handler(void)       __attribute__((weak, alias("Dummy_Handler")));
void TC5_Handler(void)       __attribute__((weak, alias("Dummy_Handler")));
void ADC_Handler(void)       __attribute__((weak, alias("Dummy_Handler")));
void AC_Handler(void)        __attribute__((weak, alias("Dummy_Handler")));
void DAC_Handler(void)       __attribute__((weak, alias("Dummy_Handler")));
void PTC_Handler(void)       __attribute__((weak, alias("Dummy_Handler")));
void I2S_Handler(void)       __attribute__((weak, alias("Dummy_Handler")));

__attribute__((section(".vectors"), used))
const DeviceVectors exception_table = {
	.pvStack               = (void *)(&_estack),
	.pfnReset_Handler      = (void *)Reset_Handler,
	.pfnNMI_Handler        = (void *)NMI_Handler,
	.pfnHardFault_Handler  = (void *)HardFault_Handler,
	.pfnSVC_Handler        = (void *)SVC_Handler,
	.pfnPendSV_Handler     = (void *)PendSV_Handler,
	.pfnSysTick_Handler    = (void *)SysTick_Handler,

	.pfnPM_Handler         = (void *)PM_Handler,
	.pfnSYSCTRL_Handler    = (void *)SYSCTRL_Handler,
	.pfnWDT_Handler        = (void *)WDT_Handler,
	.pfnRTC_Handler        = (void *)RTC_Handler,
	.pfnEIC_Handler        = (void *)EIC_Handler,
	.pfnNVMCTRL_Handler    = (void *)NVMCTRL_Handler,
	.pfnDMAC_Handler       = (void *)DMAC_Handler,
#ifdef ID_USB
	.pfnUSB_Handler        = (void *)USB_Handler,
#else
	.pvReserved7           = (void *)0UL,
#endif
	.pfnEVSYS_Handler      = (void *)EVSYS_Handler,
	.pfnSERCOM0_Handler    = (void *)SERCOM0_Handler,
	.pfnSERCOM1_Handler    = (void *)SERCOM1_Handler,
	.pfnSERCOM2_Handler    = (void *)SERCOM2_Handler,
	.pfnSERCOM3_Handler    = (void *)SERCOM3_Handler,
	.pfnReserved13         = (void *)0UL,
	.pfnReserved14         = (void *)0UL,
	.pfnTCC0_Handler       = (void *)TCC0_Handler,
	.pfnTCC1_Handler       = (void *)TCC1_Handler,
	.pfnTCC2_Handler       = (void *)TCC2_Handler,
	.pfnTC3_Handler        = (void *)TC3_Handler,
	.pfnTC4_Handler        = (void *)TC4_Handler,
	.pfnTC5_Handler        = (void *)TC5_Handler,
	.pfnReserved21         = (void *)0UL,
	.pfnReserved22         = (void *)0UL,
	.pfnADC_Handler        = (void *)ADC_Handler,
	.pfnAC_Handler         = (void *)AC_Handler,
	.pfnDAC_Handler        = (void *)DAC_Handler,
	.pfnPTC_Handler        = (void *)PTC_Handler,
	.pfnI2S_Handler        = (void *)I2S_Handler,
	.pfnReserved28         = (void *)0UL
};

void Reset_Handler(void)
{
	uint32_t *pSrc, *pDest;

	pSrc  = &_etext;
	pDest = &_srelocate;
	if (pSrc != pDest) {
		while (pDest < &_erelocate) {
			*pDest++ = *pSrc++;
		}
	}

	for (pDest = &_szero; pDest < &_ezero;) {
		*pDest++ = 0;
	}

	SCB->VTOR = ((uint32_t)&_sfixed & SCB_VTOR_TBLOFF_Msk);

	SBMATRIX->SFR[SBMATRIX_SLAVE_HMCRAMC0].reg = 2;
#ifdef ID_USB
	USB->DEVICE.QOSCTRL.bit.CQOS = 2;
	USB->DEVICE.QOSCTRL.bit.DQOS = 2;
#endif
	DMAC->QOSCTRL.bit.DQOS   = 2;
	DMAC->QOSCTRL.bit.FQOS   = 2;
	DMAC->QOSCTRL.bit.WRBQOS = 2;

	NVMCTRL->CTRLB.bit.MANW = 1;

	main();

	for (;;) {
	}
}

void Dummy_Handler(void)
{
	for (;;) {
	}
}
