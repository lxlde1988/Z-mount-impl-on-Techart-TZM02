/* trail.c -- structured Flash diagnostic pages for bench analysis. */
#include "trail.h"
#include "diag.h"
#include "servo.h"

static uint32_t g_boot_word;

void trail_set_boot(uint32_t noinit_boot, uint32_t flash_boot)
{
	g_boot_word = ((flash_boot & 0xFFFFu) << 16) | (noinit_boot & 0xFFFFu);
}

void trail_boot(uint32_t page, uint16_t enc_zero, uint16_t raw_boot,
                uint16_t focal_mm10, uint8_t lens_idx)
{
	uint32_t w[8] = {
		Z_DIAG_MAGIC,
		(Z_DIAG_FORMAT << 16),
		TAG_BOOT,
		g_boot_word,
		((uint32_t)enc_zero << 16) | raw_boot,
		((uint32_t)lens_idx << 16) | focal_mm10,
		0u,
		0u,
	};
	diag_page(page, w, 8u);
}

void trail_zdat(uint32_t page, const struct zmount_hw_snap *s)
{
	uint32_t w[16];

	if (!s) {
		return;
	}
	w[0]  = Z_DIAG_MAGIC;
	w[1]  = (Z_DIAG_FORMAT << 16);
	w[2]  = TAG_ZDAT;
	w[3]  = g_boot_word;
	w[4]  = s->rx_count;
	w[5]  = s->move_count;
	w[6]  = s->last_cmd;
	w[7]  = ((uint32_t)s->sercom0_status << 24) | ((uint32_t)s->sercom0_intflag << 16)
	        | ((uint32_t)s->state << 8) | s->aperture_av;
	w[8]  = s->spi0_ctrlb;
	w[9]  = s->port_in;
	w[10] = s->dma_rx_cnt;
	w[11] = s->dma_tx_cnt;
	w[12] = s->spi1_cnt;
	w[13] = s->unmatched_cmd;
	w[14] = ((uint32_t)s->dma_err_cnt << 16) | s->unmatched_cnt;
	w[15] = 0u;
	diag_page(page, w, 16u);
}

void trail_zlog(uint32_t page, uint8_t seq_base, uint8_t count,
                const struct zmount_trace_ev *ev)
{
	uint32_t w[16];
	uint32_t i;

	if (!ev || count == 0u) {
		return;
	}
	if (count > 3u) {
		count = 3u;
	}
	w[0] = Z_DIAG_MAGIC;
	w[1] = (Z_DIAG_FORMAT << 16);
	w[2] = TAG_ZLOG;
	w[3] = g_boot_word ^ (((uint32_t)seq_base << 24) | ((uint32_t)count << 16));
	/* Preserve g_boot_word in w[3] low 16 bits? Keep w[3] standard & put seq in w[1] low! */
	w[1] = (Z_DIAG_FORMAT << 16) | ((uint32_t)count << 8) | seq_base;
	w[3] = g_boot_word;
	for (i = 0u; i < 3u; i++) {
		uint32_t base = 4u + i * 4u;
		if (i < count) {
			w[base + 0u] = ((uint32_t)ev[i].ms << 16) | ((uint32_t)ev[i].state << 8)
			               | ev[i].tx_len;
			w[base + 1u] = ev[i].rx0;
			w[base + 2u] = ev[i].rx1;
			w[base + 3u] = ev[i].tx0;
		} else {
			w[base + 0u] = 0u;
			w[base + 1u] = 0u;
			w[base + 2u] = 0u;
			w[base + 3u] = 0u;
		}
	}
	diag_page(page, w, 16u);
}

void trail_focus(uint32_t page, const struct servo_result *r)
{
	uint32_t w[16];
	uint32_t i;

	if (!r) {
		return;
	}
	w[0] = Z_DIAG_MAGIC;
	w[1] = (Z_DIAG_FORMAT << 16);
	w[2] = TAG_FOCS;
	w[3] = g_boot_word;
	w[4] = (uint32_t)r->start;
	w[5] = (uint32_t)r->target;
	w[6] = (uint32_t)r->end;
	w[7] = ((uint32_t)r->outcome << 24) | ((uint32_t)r->retargets << 16)
	       | (uint32_t)r->ms;
	w[8] = ((uint32_t)r->duty_peak << 16) | (uint32_t)r->duty_first;
	w[9] = (uint32_t)r->peak_overshoot;

	for (i = 0u; i < 6u; i++) {
		uint16_t a = (2u * i < r->trace_n) ? r->trace[2u * i] : 0u;
		uint16_t b = (2u * i + 1u < r->trace_n) ? r->trace[2u * i + 1u] : 0u;
		w[10u + i] = ((uint32_t)b << 16) | a;
	}
	diag_page(page, w, 16u);
}
