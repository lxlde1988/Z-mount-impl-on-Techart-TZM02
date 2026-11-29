/* abs_encoder.c -- 14-bit magnetic encoder over GPIO bit-bang SPI (TZM-02). */
#include "board.h"
#include "abs_encoder.h"

static uint16_t g_enc_zero;
static int32_t  g_track;

static inline void enc_bit_delay(void)
{
	/* ~250 ns half-period at 48 MHz (~2 MHz bit-bang SCK). */
	__NOP(); __NOP(); __NOP(); __NOP();
	__NOP(); __NOP(); __NOP(); __NOP();
	__NOP(); __NOP(); __NOP(); __NOP();
}

static uint16_t read_channel(uint8_t ch)
{
	uint32_t cs_mask = (ch == 1u) ? (1u << ENC_PIN_CS1) : (1u << ENC_PIN_CS2);
	uint32_t sck_mask = (1u << ENC_PIN_SCK);
	uint32_t mosi_mask = (1u << ENC_PIN_MOSI);
	uint32_t flags;
	uint16_t val = 0u;
	int      bit;

	irq_disable_save(&flags);
	PORT_IOBUS->Group[0].OUTCLR.reg = cs_mask | mosi_mask;
	enc_bit_delay();

	for (bit = 0; bit < 16; bit++) {
		PORT_IOBUS->Group[0].OUTCLR.reg = sck_mask;
		enc_bit_delay();
		PORT_IOBUS->Group[0].OUTSET.reg = sck_mask;
		enc_bit_delay();
		/* Match stock 0x8cea: sample PA11 via synchronized APB PORT->IN on SCK HIGH. */
		val = (uint16_t)((val << 1)
		                 | ((PORT->Group[0].IN.reg >> ENC_PIN_MISO) & 1u));
	}

	PORT_IOBUS->Group[0].OUTSET.reg = cs_mask | mosi_mask;
	irq_restore(flags);

	return (uint16_t)(val >> 2);
}

void abs_encoder_init(void)
{
	PORT->Group[0].DIRSET.reg = (1u << ENC_PIN_MOSI) | (1u << ENC_PIN_SCK)
	                            | (1u << ENC_PIN_CS1) | (1u << ENC_PIN_CS2);
	PORT->Group[0].OUTSET.reg = (1u << ENC_PIN_MOSI) | (1u << ENC_PIN_SCK)
	                            | (1u << ENC_PIN_CS1) | (1u << ENC_PIN_CS2);
	PORT->Group[0].DIRCLR.reg = (1u << ENC_PIN_MISO);
	PORT->Group[0].PINCFG[ENC_PIN_MISO].reg = PORT_PINCFG_INEN;
	PORT->Group[0].CTRL.reg |= (1u << ENC_PIN_MISO);

	abs_encoder_set_zero(0u);
}

uint16_t abs_encoder_raw(void)
{
	return read_channel(1u);
}

int32_t abs_encoder_delta(uint16_t to, uint16_t from)
{
	int32_t d = (int32_t)((to - from) & ENC_COUNTS_MASK);
	return d >= (ENC_COUNTS / 2) ? d - ENC_COUNTS : d;
}

void abs_encoder_set_zero(uint16_t enc_zero)
{
	g_enc_zero = (uint16_t)(enc_zero & ENC_COUNTS_MASK);
	abs_encoder_track_sync();
}

uint16_t abs_encoder_get_zero(void)
{
	return g_enc_zero;
}

void abs_encoder_track_sync(void)
{
	uint16_t now = abs_encoder_raw();
	int32_t  d   = (int32_t)((now - g_enc_zero) & ENC_COUNTS_MASK);

	/* Single-turn stroke (~7400 counts) maps to [-4096..+12287] with zero wrap drift. */
	if (d >= (3 * ENC_COUNTS) / 4) {
		d -= ENC_COUNTS;
	}
	g_track = d;
}

int32_t abs_encoder_track(void)
{
	abs_encoder_track_sync();
	return g_track;
}

uint16_t abs_encoder_zpos(int32_t raw_pos)
{
	int32_t z = (raw_pos + 2) >> 2;
	if (z < 0) {
		z = 0;
	} else if (z > 2500) {
		z = 2500;
	}
	return (uint16_t)z;
}
