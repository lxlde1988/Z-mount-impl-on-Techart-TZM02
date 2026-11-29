/* z_spi.c -- Nikon Z dual-SPI hardware driver (SERCOM0 DMAC + SERCOM1 IRQ). */
#include "board.h"
#include "clock.h"
#include "delay.h"
#include "z_spi.h"

/* DMAC descriptor memory (ch0 = SERCOM0 TX, ch1 = SERCOM0 RX). */
static DmacDescriptor g_dmac_desc[2] __attribute__((aligned(16)));
static DmacDescriptor g_dmac_wrb[2]  __attribute__((aligned(16)));

static uint8_t        g_tx0_buf[264] __attribute__((aligned(4)));
static volatile uint8_t g_rx0_ready;

static const uint8_t *volatile g_tx1_ptr;
static volatile uint16_t       g_tx1_rem;
static volatile uint8_t        g_tx1_busy;

#ifndef TZM_NO_LOG
static volatile uint32_t g_dbg_dma_rx;
static volatile uint32_t g_dbg_dma_tx;
static volatile uint32_t g_dbg_spi1_tx;
static volatile uint16_t g_dbg_dma_err;
#endif

uint8_t z_checksum(const uint8_t *buf, uint16_t len)
{
	uint8_t  sum = 0u;
	uint16_t i;

	for (i = 0u; i + 1u < len; i++) {
		sum = (uint8_t)(sum + buf[i]);
	}
	return (uint8_t)(0u - sum);
}

static void spi_sync(Sercom *s)
{
	while (s->SPI.SYNCBUSY.reg) {
	}
}

static void dmac_init(void)
{
	uint32_t flags;

	PM->AHBMASK.reg  |= PM_AHBMASK_DMAC;
	PM->APBBMASK.reg |= PM_APBBMASK_DMAC;

	DMAC->CTRL.bit.DMAENABLE = 0u;
	DMAC->CTRL.bit.SWRST     = 1u;
	while (DMAC->CTRL.bit.SWRST) {
	}

	DMAC->BASEADDR.reg = (uint32_t)g_dmac_desc;
	DMAC->WRBADDR.reg  = (uint32_t)g_dmac_wrb;
	DMAC->DBGCTRL.bit.DBGRUN = 0u;
	DMAC->PRICTRL0.reg = 0u;

	irq_disable_save(&flags);
	/* Channel 0: SERCOM0 TX (mem -> SERCOM0.DATA). */
	DMAC->CHID.reg    = Z_DMAC_CH_TX;
	DMAC->CHCTRLB.reg = DMAC_CHCTRLB_TRIGACT_BEAT
	                    | DMAC_CHCTRLB_TRIGSRC(Z_DMAC_TRIG_SERCOM0_TX);
	DMAC->CHINTENSET.reg = DMAC_CHINTENSET_TCMPL;
	g_dmac_desc[Z_DMAC_CH_TX].BTCTRL.reg =
	        DMAC_BTCTRL_SRCINC | DMAC_BTCTRL_BEATSIZE_BYTE | DMAC_BTCTRL_VALID;
	g_dmac_desc[Z_DMAC_CH_TX].DSTADDR.reg  = (uint32_t)&Z_SPI0_SERCOM->SPI.DATA.reg;
	g_dmac_desc[Z_DMAC_CH_TX].DESCADDR.reg = 0u;

	/* Channel 1: SERCOM0 RX (SERCOM0.DATA -> mem). */
	DMAC->CHID.reg    = Z_DMAC_CH_RX;
	DMAC->CHCTRLB.reg = DMAC_CHCTRLB_TRIGACT_BEAT
	                    | DMAC_CHCTRLB_TRIGSRC(Z_DMAC_TRIG_SERCOM0_RX);
	DMAC->CHINTENSET.reg = DMAC_CHINTENSET_TCMPL;
	g_dmac_desc[Z_DMAC_CH_RX].BTCTRL.reg =
	        DMAC_BTCTRL_DSTINC | DMAC_BTCTRL_BEATSIZE_BYTE | DMAC_BTCTRL_VALID;
	g_dmac_desc[Z_DMAC_CH_RX].SRCADDR.reg  = (uint32_t)&Z_SPI0_SERCOM->SPI.DATA.reg;
	g_dmac_desc[Z_DMAC_CH_RX].DESCADDR.reg = 0u;
	irq_restore(flags);

	DMAC->CTRL.reg = DMAC_CTRL_LVLEN(0xFu) | DMAC_CTRL_DMAENABLE;

	NVIC_SetPriority(DMAC_IRQn, 1u);
	NVIC_ClearPendingIRQ(DMAC_IRQn);
	NVIC_EnableIRQ(DMAC_IRQn);
}

static void spi0_init(void)
{
	clock_enable_peripheral(GCLK_CLKCTRL_ID_SERCOM0_CORE_Val, PM_APBCMASK_SERCOM0);

	/* PA04=DI, PA05=_SS, PA07=SCK inputs; PA06=DO output, all Mux D. */
	PORT->Group[0].DIRCLR.reg = (1u << Z_SPI0_PIN_DI) | (1u << Z_SPI0_PIN_SS)
	                            | (1u << Z_SPI0_PIN_SCK);
	PORT->Group[0].OUTCLR.reg = (1u << Z_SPI0_PIN_DO);
	PORT->Group[0].DIRSET.reg = (1u << Z_SPI0_PIN_DO);

	PORT->Group[0].PINCFG[Z_SPI0_PIN_DI].reg  = PORT_PINCFG_INEN | PORT_PINCFG_PMUXEN;
	PORT->Group[0].PINCFG[Z_SPI0_PIN_SS].reg  = PORT_PINCFG_INEN | PORT_PINCFG_PMUXEN;
	PORT->Group[0].PINCFG[Z_SPI0_PIN_DO].reg  = PORT_PINCFG_PMUXEN;
	PORT->Group[0].PINCFG[Z_SPI0_PIN_SCK].reg = PORT_PINCFG_INEN | PORT_PINCFG_PMUXEN;

	PORT->Group[0].PMUX[Z_SPI0_PIN_DI / 2u].reg =
	        PORT_PMUX_PMUXE(Z_SPI0_MUX) | PORT_PMUX_PMUXO(Z_SPI0_MUX);
	PORT->Group[0].PMUX[Z_SPI0_PIN_DO / 2u].reg =
	        PORT_PMUX_PMUXE(Z_SPI0_MUX) | PORT_PMUX_PMUXO(Z_SPI0_MUX);

	Z_SPI0_SERCOM->SPI.CTRLA.reg = SERCOM_SPI_CTRLA_SWRST;
	while (Z_SPI0_SERCOM->SPI.CTRLA.bit.SWRST || Z_SPI0_SERCOM->SPI.SYNCBUSY.bit.SWRST) {
	}

	Z_SPI0_SERCOM->SPI.CTRLA.reg = Z_SPI0_CTRLA & ~SERCOM_SPI_CTRLA_ENABLE;
	spi_sync(Z_SPI0_SERCOM);
	Z_SPI0_SERCOM->SPI.CTRLB.reg = Z_SPI0_CTRLB;
	spi_sync(Z_SPI0_SERCOM);
	Z_SPI0_SERCOM->SPI.ADDR.reg  = 0u;

	Z_SPI0_SERCOM->SPI.CTRLA.reg |= SERCOM_SPI_CTRLA_ENABLE;
	spi_sync(Z_SPI0_SERCOM);
}

static void spi1_init(void)
{
	clock_enable_peripheral(GCLK_CLKCTRL_ID_SERCOM1_CORE_Val, PM_APBCMASK_SERCOM1);

	/* PA00=DO (PMUX toggled per packet), PA01=SCK, PA30=DI, Mux D. */
	PORT->Group[0].OUTCLR.reg = (1u << Z_SPI1_PIN_DO) | (1u << Z_SPI1_PIN_SCK);
	PORT->Group[0].DIRSET.reg = (1u << Z_SPI1_PIN_DO) | (1u << Z_SPI1_PIN_SCK);
	PORT->Group[0].DIRCLR.reg = (1u << Z_SPI1_PIN_DI);

	PORT->Group[0].PINCFG[Z_SPI1_PIN_DO].reg  = 0u; /* idle LOW until TX */
	PORT->Group[0].PINCFG[Z_SPI1_PIN_SCK].reg = PORT_PINCFG_PMUXEN;
	PORT->Group[0].PINCFG[Z_SPI1_PIN_DI].reg  = PORT_PINCFG_INEN | PORT_PINCFG_PMUXEN;

	PORT->Group[0].PMUX[Z_SPI1_PIN_DO / 2u].reg =
	        PORT_PMUX_PMUXE(Z_SPI1_MUX) | PORT_PMUX_PMUXO(Z_SPI1_MUX);
	PORT->Group[0].PMUX[Z_SPI1_PIN_DI / 2u].bit.PMUXE = Z_SPI1_MUX;

	Z_SPI1_SERCOM->SPI.CTRLA.reg = SERCOM_SPI_CTRLA_SWRST;
	while (Z_SPI1_SERCOM->SPI.CTRLA.bit.SWRST || Z_SPI1_SERCOM->SPI.SYNCBUSY.bit.SWRST) {
	}

	Z_SPI1_SERCOM->SPI.CTRLA.reg = Z_SPI1_CTRLA & ~SERCOM_SPI_CTRLA_ENABLE;
	spi_sync(Z_SPI1_SERCOM);
	Z_SPI1_SERCOM->SPI.CTRLB.reg = Z_SPI1_CTRLB;
	spi_sync(Z_SPI1_SERCOM);
	Z_SPI1_SERCOM->SPI.BAUD.reg  = Z_SPI1_BAUD;

	Z_SPI1_SERCOM->SPI.CTRLA.reg |= SERCOM_SPI_CTRLA_ENABLE;
	spi_sync(Z_SPI1_SERCOM);

	NVIC_SetPriority(SERCOM1_IRQn, 2u);
	NVIC_ClearPendingIRQ(SERCOM1_IRQn);
	NVIC_EnableIRQ(SERCOM1_IRQn);
}

void z_spi_init(void)
{
	g_rx0_ready = 0u;
	g_tx1_busy  = 0u;
	dmac_init();
	spi0_init();
	spi1_init();
}

void z_spi0_xfer(const uint8_t *tx_data, uint8_t *rx_buf, uint16_t len)
{
	uint16_t i;
	uint32_t flags;

	if (len == 0u || len > sizeof(g_tx0_buf)) {
		return;
	}

	for (i = 0u; i + 1u < len; i++) {
		g_tx0_buf[i] = tx_data ? tx_data[i] : 0u;
	}
	g_tx0_buf[len - 1u] = z_checksum(g_tx0_buf, len);

	/* Flush any stale RX byte before asserting HREQ. */
	while (Z_SPI0_SERCOM->SPI.INTFLAG.bit.RXC) {
		(void)Z_SPI0_SERCOM->SPI.DATA.reg;
	}
	g_rx0_ready = 0u;

	PORT_IOBUS->Group[0].OUTSET.reg = (1u << Z_PIN_HREQ);
	delay_us(1u);

	irq_disable_save(&flags);
	DMAC->CHID.reg               = Z_DMAC_CH_RX;
	DMAC->CHCTRLA.bit.ENABLE     = 0u;
	while (DMAC->CHCTRLA.bit.ENABLE) {
	}
	g_dmac_desc[Z_DMAC_CH_RX].BTCNT.reg   = len;
	g_dmac_desc[Z_DMAC_CH_RX].DSTADDR.reg = (uint32_t)rx_buf + len;
	g_dmac_desc[Z_DMAC_CH_RX].BTCTRL.bit.VALID = 1u;
	DMAC->CHINTFLAG.reg          = DMAC_CHINTFLAG_TCMPL | DMAC_CHINTFLAG_TERR;
	DMAC->CHCTRLA.bit.ENABLE     = 1u;

	DMAC->CHID.reg               = Z_DMAC_CH_TX;
	DMAC->CHCTRLA.bit.ENABLE     = 0u;
	while (DMAC->CHCTRLA.bit.ENABLE) {
	}
	g_dmac_desc[Z_DMAC_CH_TX].BTCNT.reg   = len;
	g_dmac_desc[Z_DMAC_CH_TX].SRCADDR.reg = (uint32_t)g_tx0_buf + len;
	g_dmac_desc[Z_DMAC_CH_TX].BTCTRL.bit.VALID = 1u;
	DMAC->CHINTFLAG.reg          = DMAC_CHINTFLAG_TCMPL | DMAC_CHINTFLAG_TERR;
	DMAC->CHCTRLA.bit.ENABLE     = 1u;
	irq_restore(flags);

	delay_us(1u);
	PORT_IOBUS->Group[0].OUTCLR.reg = (1u << Z_PIN_HREQ);
}

uint8_t z_spi0_rx_ready(void)
{
	return g_rx0_ready;
}

void z_spi0_rx_clear(void)
{
	g_rx0_ready = 0u;
}

void z_spi1_send(uint8_t *buf, uint16_t len)
{
	uint32_t flags;

	if (len < 2u || g_tx1_busy) {
		return;
	}
	buf[1]       = (uint8_t)(buf[1] + 1u);
	buf[len - 1] = z_checksum(buf, len);

	/* Enable PMUX on PA00 while shifting out telemetry frame. */
	PORT->Group[0].PINCFG[Z_SPI1_PIN_DO].reg = PORT_PINCFG_PMUXEN;
	PORT->Group[0].PMUX[Z_SPI1_PIN_DO / 2u].bit.PMUXE = Z_SPI1_MUX;

	irq_disable_save(&flags);
	g_tx1_ptr  = buf;
	g_tx1_rem  = len;
	g_tx1_busy = 1u;
#ifndef TZM_NO_LOG
	g_dbg_spi1_tx++;
#endif
	Z_SPI1_SERCOM->SPI.INTENSET.reg = SERCOM_SPI_INTENSET_DRE;
	irq_restore(flags);
}

uint8_t z_spi1_busy(void)
{
	return g_tx1_busy;
}

void z_spi1_bus_idle(void)
{
	uint32_t flags;

	irq_disable_save(&flags);
	Z_SPI1_SERCOM->SPI.INTENCLR.reg = SERCOM_SPI_INTENCLR_DRE | SERCOM_SPI_INTENCLR_TXC;
	g_tx1_busy = 0u;
	g_tx1_rem  = 0u;
	irq_restore(flags);

	PORT->Group[0].PINCFG[Z_SPI1_PIN_DO].bit.PMUXEN = 0u;
	PORT->Group[0].PINCFG[Z_SPI1_PIN_DI].bit.PMUXEN = 0u;
	PORT->Group[0].DIRSET.reg = (1u << Z_SPI1_PIN_DI);
	PORT->Group[0].OUTCLR.reg = (1u << Z_SPI1_PIN_DI) | (1u << Z_SPI1_PIN_DO);
}

void DMAC_Handler(void)
{
	uint8_t prev = DMAC->CHID.reg;
	uint8_t ch   = (uint8_t)(DMAC->INTPEND.reg & 0x0Fu);
	uint8_t flg;

	DMAC->CHID.reg = ch;
	flg = DMAC->CHINTFLAG.reg;
	DMAC->CHINTFLAG.reg = flg;

	if ((flg & DMAC_CHINTFLAG_TCMPL) && ch == Z_DMAC_CH_RX) {
		g_rx0_ready = 1u;
#ifndef TZM_NO_LOG
		g_dbg_dma_rx++;
	} else if ((flg & DMAC_CHINTFLAG_TCMPL) && ch == Z_DMAC_CH_TX) {
		g_dbg_dma_tx++;
	}
	if (flg & DMAC_CHINTFLAG_TERR) {
		g_dbg_dma_err++;
#endif
	}
	DMAC->CHID.reg = prev;
}

#ifndef TZM_NO_LOG
void z_spi_get_counters(uint32_t *dma_rx, uint32_t *dma_tx,
                        uint32_t *spi1_tx, uint16_t *dma_err)
{
	if (dma_rx) {
		*dma_rx = g_dbg_dma_rx;
	}
	if (dma_tx) {
		*dma_tx = g_dbg_dma_tx;
	}
	if (spi1_tx) {
		*spi1_tx = g_dbg_spi1_tx;
	}
	if (dma_err) {
		*dma_err = g_dbg_dma_err;
	}
}
#endif

void SERCOM1_Handler(void)
{
	uint8_t flg = Z_SPI1_SERCOM->SPI.INTFLAG.reg;

	if ((flg & SERCOM_SPI_INTFLAG_DRE) && (Z_SPI1_SERCOM->SPI.INTENSET.reg & SERCOM_SPI_INTENSET_DRE)) {
		if (g_tx1_rem > 0u) {
			Z_SPI1_SERCOM->SPI.DATA.reg = *g_tx1_ptr++;
			g_tx1_rem--;
		}
		if (g_tx1_rem == 0u) {
			Z_SPI1_SERCOM->SPI.INTENCLR.reg = SERCOM_SPI_INTENCLR_DRE;
			Z_SPI1_SERCOM->SPI.INTENSET.reg = SERCOM_SPI_INTENSET_TXC;
		}
	}

	if ((flg & SERCOM_SPI_INTFLAG_TXC) && (Z_SPI1_SERCOM->SPI.INTENSET.reg & SERCOM_SPI_INTENSET_TXC)) {
		Z_SPI1_SERCOM->SPI.INTENCLR.reg = SERCOM_SPI_INTENCLR_TXC;
		Z_SPI1_SERCOM->SPI.INTFLAG.reg  = SERCOM_SPI_INTFLAG_TXC;
		/* Release PA00 back to GPIO LOW as in stock 0x5dd0. */
		PORT->Group[0].PINCFG[Z_SPI1_PIN_DO].bit.PMUXEN = 0u;
		g_tx1_busy = 0u;
	}
}
