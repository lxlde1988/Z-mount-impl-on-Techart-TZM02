/* board.c -- GPIO reset defaults matching TZM-02 1.3.0 hardware. */
#include "board.h"

void board_init_pins(void)
{
	/* Match 0x6628 initial pin directions and output latches before buses start. */
	PORT->Group[0].PINCFG[Z_PIN_HREQ].reg   = 0;
	PORT->Group[0].DIRSET.reg               = (1u << Z_PIN_HREQ);
	PORT->Group[0].OUTCLR.reg               = (1u << Z_PIN_HREQ);

	PORT->Group[0].PINCFG[Z_PIN_BUSY].reg   = 0;
	PORT->Group[0].DIRSET.reg               = (1u << Z_PIN_BUSY);
	PORT->Group[0].OUTSET.reg               = (1u << Z_PIN_BUSY);

	PORT->Group[0].PINCFG[ENC_PIN_MOSI].reg = 0;
	PORT->Group[0].DIRSET.reg               = (1u << ENC_PIN_MOSI);
	PORT->Group[0].OUTSET.reg               = (1u << ENC_PIN_MOSI);

	PORT->Group[0].PINCFG[ENC_PIN_MISO].reg = PORT_PINCFG_INEN;
	PORT->Group[0].DIRCLR.reg               = (1u << ENC_PIN_MISO);

	PORT->Group[0].PINCFG[ENC_PIN_SCK].reg  = 0;
	PORT->Group[0].DIRSET.reg               = (1u << ENC_PIN_SCK);
	PORT->Group[0].OUTSET.reg               = (1u << ENC_PIN_SCK);

	PORT->Group[0].PINCFG[ENC_PIN_CS1].reg  = 0;
	PORT->Group[0].DIRSET.reg               = (1u << ENC_PIN_CS1);
	PORT->Group[0].OUTSET.reg               = (1u << ENC_PIN_CS1);

	PORT->Group[0].PINCFG[PIN_PWR_CTRL].reg = 0;
	PORT->Group[0].DIRSET.reg               = (1u << PIN_PWR_CTRL);
	PORT->Group[0].OUTCLR.reg               = (1u << PIN_PWR_CTRL);

	PORT->Group[0].PINCFG[ENC_PIN_CS2].reg  = 0;
	PORT->Group[0].DIRSET.reg               = (1u << ENC_PIN_CS2);
	PORT->Group[0].OUTSET.reg               = (1u << ENC_PIN_CS2);

	PORT->Group[0].PINCFG[PIN_LED_AUX].reg  = 0;
	PORT->Group[0].DIRSET.reg               = (1u << PIN_LED_AUX);
	PORT->Group[0].OUTSET.reg               = (1u << PIN_LED_AUX);
}
