/* zmount.c -- Nikon Z protocol dispatcher and 1 ms encoder telemetry stream.
 *
 * Implements all Nikon Z handshake, EXIF, lens identity, focus target,
 * aperture dial, and shutdown commands recovered from TZM-02 v1.3.0, while
 * preserving active lens focal length when stopping down (fixing stock IBIS drift).
 */
#include <string.h>
#include "board.h"
#include "abs_encoder.h"
#include "cfg.h"
#include "delay.h"
#include "diag.h"
#include "lens_cfg.h"
#include "trail.h"
#include "z_spi.h"
#include "zmount.h"
#include "zmount_packets.h"

#define Z_RX_BUF_LEN    264u
#define Z_TELEM_US      1000u
#define Z_CHAL_DELAY_US 2000u
#define Z_CTRL_DWELL_US 500000u

static uint8_t  g_rx_buf[Z_RX_BUF_LEN] __attribute__((aligned(4)));
static uint8_t  g_zero_4[4];

static uint8_t  g_state;
static uint8_t  g_cmd07_first;
static uint8_t  g_1601_first;
static uint8_t  g_1501_cnt;
static uint8_t  g_7601_cnt;
static uint8_t  g_5101_cnt;
static uint8_t  g_telem_enabled;
static uint8_t  g_telem_arm_pending;
static uint32_t g_telem_arm_us;

static uint8_t  g_shutdown_req;
static uint8_t  g_shutdown_armed;
static uint8_t  g_shutdown_done;
static uint32_t g_shutdown_us;

static int32_t  g_target_raw;
static uint16_t g_target_z;
static uint8_t  g_target_dirty;
static uint8_t  g_home_req;
static uint8_t  g_macro_active;

static uint8_t  g_last_av;
static uint8_t  g_ctrl_ap_latched;
static uint8_t  g_ctrl_pend_av;
static uint32_t g_ctrl_pend_us;

static uint32_t g_rx_count;
static uint32_t g_move_count;
static uint32_t g_last_cmd;
static uint32_t g_last_telem_us;
static uint16_t g_cur_zpos;
static uint8_t  g_telem_locked;

static const uint8_t *g_dbg_tx;
static uint16_t       g_dbg_len;

#ifndef TZM_NO_LOG
#define Z_DBG_MAX_EV  27u
#define Z_DBG_TALLY_N 48u
static struct zmount_trace_ev g_dbg_ev[Z_DBG_MAX_EV];
static uint16_t g_dbg_tally[Z_DBG_TALLY_N];
static uint8_t  g_dbg_tally_w;
static uint8_t  g_dbg_tally_r;
static uint16_t g_dbg_04_prev;
static uint8_t  g_dbg_ev_n;
static uint8_t  g_dbg_ev_flushed;
static uint8_t  g_dbg_page_off;
static uint32_t g_unmatched_cmd;
static uint16_t g_unmatched_cnt;
static uint32_t g_dbg_last_rx0;
static uint8_t  g_dbg_last_len;
static uint8_t  g_dbg_last_state;
#endif

static void send_reply(const uint8_t *buf, uint16_t len)
{
	g_dbg_tx  = buf;
	g_dbg_len = len;
	z_spi0_xfer(buf, g_rx_buf, len);
}

static int32_t clamp_z(int32_t v)
{
	if (v < Z_FOCUS_MIN) {
		return Z_FOCUS_MIN;
	}
	if (v > Z_FOCUS_MAX) {
		return Z_FOCUS_MAX;
	}
	return v;
}

static void latch_focus_from_rx(const uint8_t *rx)
{
	int16_t raw16;
	int32_t tgt;

	if (g_state != Z_STATE_AF || g_macro_active) {
		return;
	}
	raw16 = (int16_t)((uint16_t)rx[5] | ((uint16_t)rx[6] << 8));
	tgt   = clamp_z((int32_t)raw16);

	g_target_z     = (uint16_t)tgt;
	g_target_raw   = tgt << 2;
	g_target_dirty = 1u;
	g_move_count++;
}

static void handle_aperture_av(uint8_t av)
{
	uint8_t macro = (av <= 0x02u) ? 1u : 0u;

	/* Reserved aperture dial shortcuts (dwell + edge-triggered to spare Flash).
	 * Nikon Z body sends av in 1/24 EV steps down from CMD 0x2C [0x1E],
	 * via sub=0x03 on live dial turns and sub=0x02 at boot/exposure.
	 * With fixed f/1.0..f/8.0 range ([0x1E]=0x00, [0x18]=0x48):
	 *   <= 0x02 : f/1.0 (dedicated manual +4.5 mm macro mode, RAM state)
	 * 0x03..0x78: f/1.1 ~ f/5.6 (normal shooting / EXIF, re-arms shortcuts)
	 *      0x80 : f/6.3 (hold 0.5 s: toggle MF infinity park)
	 *      0x88 : f/7.1 / f/7.0 (hold 0.5 s: manual infinity re-homing)
	 * 0x8E..0x90: f/8.0 (hold 0.5 s: cycle active lens preset slot)
	 */
	if (macro && !g_macro_active) {
		g_target_dirty = 0u;
	}
	g_macro_active = macro;

	if (av <= 0x78u) {
		g_ctrl_ap_latched = 0u;
		g_ctrl_pend_av    = 0u;
	} else if (!g_ctrl_ap_latched) {
		if (av != g_ctrl_pend_av) {
			g_ctrl_pend_av = av;
			g_ctrl_pend_us = micros();
		}
	}
}

static void service_aperture_shortcuts(uint32_t now)
{
	uint8_t  av;
	uint32_t flags;

	if (g_shutdown_req || g_ctrl_ap_latched || g_ctrl_pend_av == 0u
	    || z_spi1_busy() || (uint32_t)(now - g_ctrl_pend_us) < Z_CTRL_DWELL_US) {
		return;
	}

	av             = g_ctrl_pend_av;
	g_ctrl_pend_av = 0u;

	if (av == 0x80u) {
		/* f/6.3: toggle MF return-to-infinity preference. */
		flags = CFG_FLAGS_DEFAULT;
		(void)cfg_read(CFG_TYPE_FLAGS, &flags);
		flags ^= CFG_FLAG_MF_PARK;
		cfg_write(CFG_TYPE_FLAGS, flags);
		g_ctrl_ap_latched = 1u;
	} else if (av == 0x88u) {
		/* f/7.1 (f/7.0): request manual infinity re-homing. */
		g_home_req        = 1u;
		g_ctrl_ap_latched = 1u;
	} else if (av >= 0x8Eu && av <= 0x90u) {
		/* f/8.0: cycle active lens preset slot. */
		lens_cfg_cycle_next();
		g_ctrl_ap_latched = 1u;
	}
}

static void handle_cmd_04(const uint8_t *rx)
{
	uint8_t sub = rx[4];
	uint8_t av;
	uint8_t sum;

	switch (sub) {
	case 0x00u:
		send_reply(z_pkt_04_sub0, sizeof(z_pkt_04_sub0));
		break;
	case 0xFFu:
		send_reply(z_pkt_04_subff, sizeof(z_pkt_04_subff));
		break;
	case 0x03u:
		av = rx[7];
		g_last_av = av;
		handle_aperture_av(av);
		z_pkt_7601_4[5]  = av;
		z_pkt_04_sub2[5] = 0x86u;
		send_reply(z_pkt_04_sub2, sizeof(z_pkt_04_sub2));
		break;
	case 0x02u:
		av = rx[7];
		g_last_av = av;
		sum = (uint8_t)(z_pkt_2c_exif[0x1Eu] + (av >> 1));
		z_pkt_04_sub2[5] = (sum > 0x3Cu) ? 0x1Eu : 0x13u;
		handle_aperture_av(av);
		z_pkt_7601_4[5] = av;
		send_reply(z_pkt_04_sub2, sizeof(z_pkt_04_sub2));
		break;
	default:
		send_reply(z_pkt_04_def, sizeof(z_pkt_04_def));
		break;
	}
}

static void handle_cmd_01(const uint8_t *rx)
{
	uint8_t sub = rx[4];

	if (sub == 0x54u) {
		send_reply(z_pkt_01_sub54, sizeof(z_pkt_01_sub54));
	} else if (sub == 0x00u || sub == 0x03u || sub == 0x50u || sub == 0x51u
	           || sub == 0x53u || sub == 0x70u || sub == 0xC3u) {
		send_reply(z_pkt_01_common, sizeof(z_pkt_01_common));
	} else {
		send_reply(z_pkt_startup_8, sizeof(z_pkt_startup_8));
	}
}

static void handle_cmd_7001(const uint8_t *rx)
{
	uint8_t sub = rx[4];

	switch (sub) {
	case 0x40u:
		send_reply(z_pkt_7001_40, sizeof(z_pkt_7001_40));
		break;
	case 0xD2u:
	case 0xD5u:
		send_reply(z_pkt_01_d8, sizeof(z_pkt_01_d8));
		break;
	case 0xD1u:
	case 0xD3u:
	case 0xE7u:
	case 0xEAu:
		send_reply(z_pkt_04_def, sizeof(z_pkt_04_def));
		break;
	case 0xE3u:
		send_reply(z_pkt_ff, sizeof(z_pkt_ff));
		break;
	default:
		send_reply(z_pkt_04_sub0, sizeof(z_pkt_04_sub0));
		break;
	}
}

static void handle_cmd_7e01(const uint8_t *rx)
{
	uint8_t prev = g_state;

	switch (rx[4]) {
	case 0x06u:
		g_state = Z_STATE_HANDSH;
		send_reply(z_pkt_7e01_06, sizeof(z_pkt_7e01_06));
		break;
	case 0x02u:
		g_state = Z_STATE_AF;
		send_reply(z_pkt_7e01_02, sizeof(z_pkt_7e01_02));
		break;
	case 0x03u:
		g_state = Z_STATE_MF;
		send_reply(z_pkt_7e01_03, sizeof(z_pkt_7e01_03));
		break;
	default:
		g_state = Z_STATE_IDLE;
		send_reply(z_pkt_ff, sizeof(z_pkt_ff));
		break;
	}
	if (g_state != prev) {
		g_target_dirty = 0u;
		if (g_state != Z_STATE_AF) {
			g_telem_locked = 0u;
		}
	}
}

static void handle_cmd_7601(void)
{
	const uint8_t *pkt;

	if (g_7601_cnt <= 4u) {
		pkt = z_pkt_7601_0;
	} else if (g_7601_cnt <= 7u) {
		pkt = z_pkt_7601_1;
	} else if (g_7601_cnt <= 10u) {
		pkt = z_pkt_7601_2;
	} else if (g_7601_cnt == 11u) {
		pkt = z_pkt_7601_3;
	} else {
		pkt = z_pkt_7601_4;
	}
	if (g_7601_cnt <= 11u) {
		g_7601_cnt++;
	}
	send_reply(pkt, 12u);
}

static void handle_cmd_5101(void)
{
	if (g_5101_cnt <= 0x31u) {
		g_5101_cnt++;
		z_pkt_5101_poll[1] = 0x81u;
	} else {
		z_pkt_5101_poll[1] = 0x01u;
		g_telem_enabled    = 0u;
	}
	send_reply(z_pkt_5101_poll, sizeof(z_pkt_5101_poll));
}

static void dispatch_rx(const uint8_t *rx)
{
	uint8_t  cmd8  = rx[2];
	uint16_t cmd16 = (uint16_t)rx[2] | ((uint16_t)rx[3] << 8);

	switch (cmd8) {
	case 0x00u:
		if (rx[1] == 0xFFu) {
			send_reply(z_pkt_00_ff, sizeof(z_pkt_00_ff));
		} else {
			send_reply(z_pkt_startup_8, sizeof(z_pkt_startup_8));
		}
		return;
	case 0x02u:
		send_reply(z_pkt_02, sizeof(z_pkt_02));
		return;
	case 0x03u:
		if (rx[4] == 0x03u) {
			send_reply(z_pkt_03_sub3, sizeof(z_pkt_03_sub3));
		} else {
			send_reply(z_pkt_startup_8, sizeof(z_pkt_startup_8));
		}
		return;
	case 0x04u:
		handle_cmd_04(rx);
		return;
	case 0x07u:
		if (g_cmd07_first) {
			g_cmd07_first = 0u;
			send_reply(z_pkt_07_flag1, sizeof(z_pkt_07_flag1));
		} else {
			send_reply(z_pkt_07_flag0, sizeof(z_pkt_07_flag0));
		}
		return;
	case 0x08u:
		if (rx[1] == 0x06u || rx[1] == 0x0Eu) {
			send_reply((g_state == Z_STATE_AF && !g_macro_active) ? z_pkt_08_move_hi : z_pkt_08_move_lo, 6u);
			latch_focus_from_rx(rx);
		} else if (rx[3] == 0x00u) {
			send_reply(z_pkt_08_info, sizeof(z_pkt_08_info));
		} else if (rx[3] == 0xA0u || rx[3] == 0x8Au || rx[3] == 0x8Fu) {
			send_reply(z_pkt_startup_8, sizeof(z_pkt_startup_8));
		}
		return;
	case 0x09u:
	case 0x19u:
		if (rx[1] == 0x06u || rx[1] == 0x0Eu) {
			send_reply((g_state == Z_STATE_AF && !g_macro_active) ? z_pkt_08_move_hi : z_pkt_08_move_lo, 6u);
			latch_focus_from_rx(rx);
			return;
		}
		/* Fall through into 0x0C reply when not a move sub-op (0x5770). */
		send_reply(z_pkt_0c, sizeof(z_pkt_0c));
		latch_focus_from_rx(rx);
		return;
	case 0x0Cu:
		send_reply(z_pkt_0c, sizeof(z_pkt_0c));
		latch_focus_from_rx(rx);
		return;
	case 0x2Cu:
		send_reply(z_pkt_2c_exif, sizeof(z_pkt_2c_exif));
		return;
	case 0xFFu:
		send_reply(z_pkt_ff, sizeof(z_pkt_ff));
		return;
	default:
		break;
	}

	switch (cmd16) {
	case 0x0001u:
		handle_cmd_01(rx);
		break;
	case 0x0004u:
		send_reply(z_pkt_01_d8, sizeof(z_pkt_01_d8));
		break;
	case 0x1001u:
		if (rx[5] == 0x0Du) {
			send_reply(z_pkt_1001_0d, sizeof(z_pkt_1001_0d));
		} else {
			send_reply(z_pkt_1001_a, sizeof(z_pkt_1001_a));
		}
		break;
	case 0x1101u:
		send_reply(z_pkt_1101_name, sizeof(z_pkt_1101_name));
		break;
	case 0x1301u:
		if (rx[5] == 0x06u) {
			send_reply(z_pkt_1301_06, sizeof(z_pkt_1301_06));
		} else {
			send_reply(z_pkt_ff, sizeof(z_pkt_ff));
		}
		break;
	case 0x1501u:
		if (g_1501_cnt <= 9u) {
			g_1501_cnt++;
			send_reply(z_pkt_1501_init, sizeof(z_pkt_1501_init));
		} else {
			send_reply(z_pkt_04_sub0, sizeof(z_pkt_04_sub0));
		}
		break;
	case 0x1601u:
		if (g_1601_first) {
			g_1601_first        = 0u;
			g_telem_arm_pending = 1u;
			g_telem_arm_us      = micros();
		}
		z_pkt_1601_chal[1] = 0xFFu;
		send_reply(z_pkt_1601_chal, sizeof(z_pkt_1601_chal));
		break;
	case 0x2001u:
		send_reply(z_pkt_2001, sizeof(z_pkt_2001));
		break;
	case 0x5001u:
	case 0x7801u:
		send_reply(z_pkt_ff, sizeof(z_pkt_ff));
		break;
	case 0x5101u:
		handle_cmd_5101();
		break;
	case 0x7001u:
		handle_cmd_7001(rx);
		break;
	case 0x7401u:
		send_reply(z_pkt_7401, sizeof(z_pkt_7401));
		break;
	case 0x7501u:
		send_reply(z_pkt_04_def, sizeof(z_pkt_04_def));
		break;
	case 0x7601u:
		handle_cmd_7601();
		break;
	case 0x7901u:
		send_reply(g_zero_4, sizeof(g_zero_4));
		g_shutdown_req   = 1u;
		g_shutdown_armed = 1u;
		g_shutdown_us    = micros();
		break;
	case 0x7E01u:
		handle_cmd_7e01(rx);
		break;
	case 0xF301u:
		send_reply(z_pkt_f301, sizeof(z_pkt_f301));
		break;
	default:
#ifndef TZM_NO_LOG
		g_unmatched_cnt++;
		g_unmatched_cmd = g_last_cmd;
#endif
		break;
	}
}

void zmount_process_rx(const uint8_t *rx)
{
#ifndef TZM_NO_LOG
	uint32_t rx0_le = (uint32_t)rx[0] | ((uint32_t)rx[1] << 8)
	                  | ((uint32_t)rx[2] << 16) | ((uint32_t)rx[3] << 24);
	uint32_t rx1_le = (uint32_t)rx[4] | ((uint32_t)rx[5] << 8)
	                  | ((uint32_t)rx[6] << 16) | ((uint32_t)rx[7] << 24);
#endif

	g_rx_count++;
	g_last_cmd = ((uint32_t)rx[0] << 24) | ((uint32_t)rx[1] << 16)
	             | ((uint32_t)rx[2] << 8) | (uint32_t)rx[3];
	g_dbg_tx   = 0;
	g_dbg_len  = 0u;

	dispatch_rx(rx);

#ifndef TZM_NO_LOG
	{
		uint8_t ev_logged = 0u;
		if (rx[2] == 0x04u && rx[4] != 0x00u && rx[4] != 0xFFu) {
			uint16_t pair = (uint16_t)(((0x40u | (rx[4] & 0x0Fu)) << 8) | rx[7]);
			if (pair != g_dbg_04_prev) {
				g_dbg_04_prev = pair;
				if (g_dbg_tally_w < Z_DBG_TALLY_N) {
					g_dbg_tally[g_dbg_tally_w++] = pair;
				}
				if (g_dbg_ev_n < Z_DBG_MAX_EV) {
					struct zmount_trace_ev *e = &g_dbg_ev[g_dbg_ev_n++];
					uint32_t ms = millis();
					e->ms     = (ms > 0xFFFFu) ? 0xFFFFu : (uint16_t)ms;
					e->state  = g_state;
					e->tx_len = (g_dbg_len > 255u) ? 255u : (uint8_t)g_dbg_len;
					e->rx0    = rx0_le;
					e->rx1    = rx1_le;
					e->tx0    = (g_dbg_tx && g_dbg_len >= 4u)
					            ? ((uint32_t)g_dbg_tx[0] | ((uint32_t)g_dbg_tx[1] << 8)
					               | ((uint32_t)g_dbg_tx[2] << 16) | ((uint32_t)g_dbg_tx[3] << 24))
					            : 0u;
					ev_logged = 1u;
				}
			}
		}
		if (g_state != g_dbg_last_state) {
			g_dbg_last_state = g_state;
			if (g_dbg_tally_w < Z_DBG_TALLY_N) {
				g_dbg_tally[g_dbg_tally_w++] = (uint16_t)((0x7Eu << 8) | g_state);
			}
		}
		if (!ev_logged && g_dbg_ev_n < 9u) {
			struct zmount_trace_ev *e = &g_dbg_ev[g_dbg_ev_n++];
			uint32_t ms = millis();
			e->ms     = (ms > 0xFFFFu) ? 0xFFFFu : (uint16_t)ms;
			e->state  = g_state;
			e->tx_len = (g_dbg_len > 255u) ? 255u : (uint8_t)g_dbg_len;
			e->rx0    = rx0_le;
			e->rx1    = rx1_le;
			e->tx0    = (g_dbg_tx && g_dbg_len >= 4u)
			            ? ((uint32_t)g_dbg_tx[0] | ((uint32_t)g_dbg_tx[1] << 8)
			               | ((uint32_t)g_dbg_tx[2] << 16) | ((uint32_t)g_dbg_tx[3] << 24))
			            : 0u;
			g_dbg_last_rx0 = rx0_le;
			g_dbg_last_len = e->tx_len;
		}
	}
#endif
}

void zmount_init(void)
{
	memset(g_rx_buf, 0, sizeof(g_rx_buf));
	memset(g_zero_4, 0, sizeof(g_zero_4));

	g_state             = Z_STATE_IDLE;
	g_cmd07_first       = 1u;
	g_1601_first        = 1u;
	g_1501_cnt          = 0u;
	g_7601_cnt          = 0u;
	g_5101_cnt          = 0u;
	g_telem_enabled     = 0u;
	g_telem_arm_pending = 0u;
	g_shutdown_req      = 0u;
	g_shutdown_armed    = 0u;
	g_shutdown_done     = 0u;
	g_target_dirty      = 0u;
	g_home_req          = 0u;
	g_macro_active      = 0u;
	g_last_av           = 0x18u;
	g_ctrl_ap_latched   = 0u;
	g_ctrl_pend_av      = 0u;
	g_ctrl_pend_us      = 0u;
	g_rx_count          = 0u;
	g_move_count        = 0u;
	g_last_cmd          = 0u;
#ifndef TZM_NO_LOG
	g_dbg_tally_w       = 0u;
	g_dbg_tally_r       = 0u;
	g_dbg_04_prev       = 0xFFFFu;
	g_dbg_ev_n          = 0u;
	g_dbg_ev_flushed    = 0u;
	g_dbg_page_off      = 0u;
	g_unmatched_cmd     = 0u;
	g_unmatched_cnt     = 0u;
	g_dbg_last_rx0      = 0u;
	g_dbg_last_len      = 0u;
	g_dbg_last_state    = 0u;
#endif
	g_cur_zpos          = abs_encoder_zpos(abs_encoder_track());
	g_telem_locked      = 0u;
	g_last_telem_us     = micros();

	z_pkt_1601_chal[1]  = 0x8Bu;
	z_pkt_5101_poll[1]  = 0x81u;

	delay_ms(8u);
	PORT_IOBUS->Group[0].OUTCLR.reg = (1u << Z_PIN_BUSY);

	z_spi0_xfer(z_pkt_startup_8, g_rx_buf, sizeof(z_pkt_startup_8));
}

void zmount_poll(int32_t raw_pos)
{
	uint32_t now = micros();

	if (g_telem_locked) {
		int32_t diff = raw_pos - ((int32_t)g_cur_zpos << 2);
		if (diff >= 5 || diff <= -5) {
			g_cur_zpos = abs_encoder_zpos(raw_pos);
		}
	} else {
		g_cur_zpos = abs_encoder_zpos(raw_pos);
	}
	z_pkt_telem_1ms[2] = (uint8_t)(g_cur_zpos & 0xFFu);
	z_pkt_telem_1ms[3] = (uint8_t)(g_cur_zpos >> 8);

	if (z_spi0_rx_ready()) {
		z_spi0_rx_clear();
		PORT_IOBUS->Group[0].OUTSET.reg = (1u << Z_PIN_BUSY);
		zmount_process_rx(g_rx_buf);
		PORT_IOBUS->Group[0].OUTCLR.reg = (1u << Z_PIN_BUSY);
	}

	now = micros();
	service_aperture_shortcuts(now);
	if (g_telem_arm_pending && (uint32_t)(now - g_telem_arm_us) >= Z_CHAL_DELAY_US) {
		g_telem_arm_pending = 0u;
		g_telem_enabled     = 1u;
		g_last_telem_us     = now - Z_TELEM_US;
	}

	if (g_shutdown_armed && !g_shutdown_done && (uint32_t)(now - g_shutdown_us) >= 1000u) {
		g_shutdown_done = 1u;
		g_telem_enabled = 0u;
		z_spi1_bus_idle();
	}

	if (g_telem_enabled && !g_shutdown_done && !z_spi1_busy()
	    && (uint32_t)(now - g_last_telem_us) >= Z_TELEM_US) {
		g_last_telem_us = now;
		z_spi1_send(z_pkt_telem_1ms, sizeof(z_pkt_telem_1ms));
	}
}

uint8_t zmount_state(void)
{
	return g_state;
}

uint8_t zmount_is_af(void)
{
	return (uint8_t)(g_state == Z_STATE_AF);
}

uint8_t zmount_is_mf(void)
{
	return (uint8_t)(g_state == Z_STATE_MF);
}

uint8_t zmount_is_macro(void)
{
	return g_macro_active;
}

uint8_t zmount_shutdown_pending(void)
{
	return g_shutdown_req;
}

uint8_t zmount_take_target(int32_t *out_target_raw)
{
	if (!g_target_dirty) {
		return 0u;
	}
	g_target_dirty = 0u;
	if (out_target_raw) {
		*out_target_raw = g_target_raw;
	}
	return 1u;
}

uint8_t zmount_peek_target(int32_t *out_target_raw)
{
	if (!g_target_dirty) {
		return 0u;
	}
	if (out_target_raw) {
		*out_target_raw = g_target_raw;
	}
	return 1u;
}

uint8_t zmount_take_home_req(void)
{
	if (!g_home_req) {
		return 0u;
	}
	g_home_req = 0u;
	return 1u;
}

void zmount_set_locked(uint8_t locked)
{
	g_telem_locked = locked ? 1u : 0u;
}

void zmount_get_diag(struct zmount_diag_info *out)
{
	if (!out) {
		return;
	}
	out->rx_count    = g_rx_count;
	out->move_count  = g_move_count;
	out->last_cmd    = g_last_cmd;
	out->state       = g_state;
	out->aperture_av = g_last_av;
}

const uint8_t *zmount_last_tx(uint16_t *out_len)
{
	if (out_len) {
		*out_len = g_dbg_len;
	}
	return g_dbg_tx;
}

#ifndef TZM_NO_LOG
void zmount_get_hw_snap(struct zmount_hw_snap *out)
{
	if (!out) {
		return;
	}
	out->rx_count        = g_rx_count;
	out->move_count      = g_move_count;
	out->last_cmd        = g_last_cmd;
	out->spi0_ctrlb      = Z_SPI0_SERCOM->SPI.CTRLB.reg;
	out->port_in         = PORT->Group[0].IN.reg;
	out->unmatched_cmd   = g_unmatched_cmd;
	out->unmatched_cnt   = g_unmatched_cnt;
	out->state           = g_state;
	out->aperture_av     = g_last_av;
	out->sercom0_intflag = Z_SPI0_SERCOM->SPI.INTFLAG.reg;
	out->sercom0_status  = (uint8_t)Z_SPI0_SERCOM->SPI.STATUS.reg;
	z_spi_get_counters(&out->dma_rx_cnt, &out->dma_tx_cnt,
	                   &out->spi1_cnt, &out->dma_err_cnt);
}

void zmount_dbg_flush(uint32_t page_base, uint32_t max_pages, uint8_t allow_partial)
{
	while (g_dbg_tally_r < g_dbg_tally_w) {
		uint16_t ev = g_dbg_tally[g_dbg_tally_r++];
		diag_tally_mark((uint8_t)(ev >> 8), (uint8_t)(ev & 0xFFu));
	}
	while (g_dbg_page_off < max_pages && g_dbg_ev_flushed < g_dbg_ev_n) {
		uint8_t rem = (uint8_t)(g_dbg_ev_n - g_dbg_ev_flushed);
		if (rem < 3u && !allow_partial) {
			break;
		}
		if (rem > 3u) {
			rem = 3u;
		}
		trail_zlog(page_base + g_dbg_page_off, g_dbg_ev_flushed,
		           rem, &g_dbg_ev[g_dbg_ev_flushed]);
		g_dbg_ev_flushed = (uint8_t)(g_dbg_ev_flushed + rem);
		g_dbg_page_off++;
	}
}
#endif
