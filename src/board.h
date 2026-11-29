/* board.h -- Techart TZM-02 (SAMD21E17A) hardware pinout and constants. */
#ifndef BOARD_H
#define BOARD_H

#include <stdint.h>
#include "sam.h"

/* Clock: GCLK0 = DFLL48M open loop (48 MHz), GCLK2 = OSC8M (8 MHz). */
#define F_CPU                    48000000u

/* Motor: TCC0, four outputs, two parallel H-bridges.
 * PA08 = WO[0] (CC0), PA09 = WO[1] (CC1) -> bridge A (Mux E)
 * PA18 = WO[2] (CC2), PA19 = WO[3] (CC3) -> bridge B (Mux F)
 * Stock TZM-02 polarity (from 0x8af0..0x8c90):
 *   +duty -> CC1 = mag (PA09), CC2 = mag (PA18), CC0 = 0, CC3 = 0
 *   -duty -> CC0 = mag (PA08), CC3 = mag (PA19), CC1 = 0, CC2 = 0
 */
#define MOTOR_PIN_WO0            8u
#define MOTOR_PIN_WO1            9u
#define MOTOR_PIN_WO2            18u
#define MOTOR_PIN_WO3            19u
#define MOTOR_MUX_WO01           MUX_PA08E_TCC0_WO0
#define MOTOR_MUX_WO23           MUX_PA18F_TCC0_WO2

#define MOTOR_PWM_PERIOD         2560u
#define MOTOR_PWM_PRESCALER      TCC_CTRLA_PRESCALER_DIV1_Val
#define MOTOR_PWM_HZ             (F_CPU / MOTOR_PWM_PERIOD)
#define MOTOR_TCC_CTRLA_STOCK    0x0F000000u

/* Magnetic absolute encoder (14-bit, GPIO bit-banged SPI). */
#define ENC_PIN_MOSI             10u
#define ENC_PIN_MISO             11u
#define ENC_PIN_SCK              14u
#define ENC_PIN_CS1              15u
#define ENC_PIN_CS2              17u
#define ENC_COUNTS               16384
#define ENC_COUNTS_MASK          (ENC_COUNTS - 1)

/* Virtual Nikon Z travel units (cur_pos = delta_raw >> 2). */
#define Z_FOCUS_MIN              32
#define Z_FOCUS_MAX              1632

/* Control/status GPIO pins matching stock 0x6628 board init. */
#define Z_PIN_HREQ               2u
#define Z_PIN_BUSY               3u
#define PIN_PWR_CTRL             16u
#define PIN_LED_AUX              22u

/* Nikon Z SERCOM0 (SPI Slave + DMAC) command/response channel.
 * PA04 = PAD[0] (DI/MOSI), PA05 = PAD[1] (_SS),
 * PA06 = PAD[2] (DO/MISO), PA07 = PAD[3] (SCK), Mux D.
 * CTRLA = 0x70010008 (Slave, Mode 3, DORD=1, DOPO=1, DIPO=0).
 */
#define Z_SPI0_SERCOM            SERCOM0
#define Z_SPI0_PIN_DI            4u
#define Z_SPI0_PIN_SS            5u
#define Z_SPI0_PIN_DO            6u
#define Z_SPI0_PIN_SCK           7u
#define Z_SPI0_MUX               3u
#define Z_SPI0_CTRLA             0x70010008u
#define Z_SPI0_CTRLB             0x00020240u /* RXEN | SSDE | PLOADEN (stock 0x7b0c) */
#define Z_DMAC_CH_TX             0u
#define Z_DMAC_CH_RX             1u
#define Z_DMAC_TRIG_SERCOM0_RX   0x01u
#define Z_DMAC_TRIG_SERCOM0_TX   0x02u

/* Nikon Z SERCOM1 (SPI Master, 1.5 MHz) 1 ms status stream.
 * PA00 = PAD[0] (DO/MOSI), PA01 = PAD[1] (SCK), PA30 = PAD[2] (DI/MISO), Mux D.
 * CTRLA = 0x7020000c (Master, Mode 3, DORD=1, DOPO=0, DIPO=2).
 */
#define Z_SPI1_SERCOM            SERCOM1
#define Z_SPI1_PIN_DO            0u
#define Z_SPI1_PIN_SCK           1u
#define Z_SPI1_PIN_DI            30u
#define Z_SPI1_MUX               3u
#define Z_SPI1_CTRLA             0x7020000Cu
#define Z_SPI1_CTRLB             0x00020000u
#define Z_SPI1_BAUD              15u

/* Flash layout (128 KB SAMD21E17A). */
#define FACTORY_CAL_ADDR         0x00004100u
#define FACTORY_ENC_ZERO_ADDR    0x00004108u
#define NVM_ROW_SIZE             256u
#define NVM_PAGE_SIZE            64u
#define NVM_LOG_BASE             0x00016000u
#define NVM_LOG_END              0x0001C000u
#define NVM_CFG_BASE             0x0001C000u
#define NVM_CFG_END              0x00020000u

static inline void irq_disable_save(uint32_t *flags)
{
	*flags = __get_PRIMASK();
	__disable_irq();
}

static inline void irq_restore(uint32_t flags)
{
	__set_PRIMASK(flags);
}

void board_init_pins(void);

#endif
