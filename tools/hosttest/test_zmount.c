/* hosttest/test_zmount.c -- Nikon Z protocol & Helios-44 lens config tests. */
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include "board.h"
#include "cfg.h"
#include "lens_cfg.h"
#include "z_spi.h"
#include "zmount.h"
#include "zmount_packets.h"

extern uint8_t  host_spi0_tx[][264];
extern uint16_t host_spi0_len[];
extern int      host_spi0_n;
extern uint8_t  host_spi1_tx[][64];
extern uint16_t host_spi1_len[];
extern int      host_spi1_n;
extern uint8_t  host_spi1_idle_called;
extern uint32_t host_us;
extern int32_t  host_track_pos;

void host_reset_all(void);
void host_inject_spi0_cmd(const uint8_t *cmd, uint16_t len);

static int failures;

static void fail(const char *fmt, ...)
{
	va_list ap;
	printf("FAIL: ");
	va_start(ap, fmt);
	vprintf(fmt, ap);
	va_end(ap);
	putchar('\n');
	failures++;
}

static void assert_chk(const char *name, const uint8_t *pkt, uint16_t len)
{
	uint8_t sum = 0u;
	uint16_t i;
	for (i = 0u; i < len; i++) {
		sum = (uint8_t)(sum + pkt[i]);
	}
	if (sum != 0u) {
		fail("%s checksum sum=0x%02X (expected 0)", name, sum);
	}
}

static void send_and_pump(const uint8_t *cmd, uint16_t len)
{
	host_inject_spi0_cmd(cmd, len);
	zmount_poll(host_track_pos);
}

static void advance_ms(uint32_t ms)
{
	host_us += ms * 1000u;
	zmount_poll(host_track_pos);
}

static void test_fixed_checksums(void)
{
	assert_chk("00_ff", z_pkt_00_ff, sizeof(z_pkt_00_ff));
	assert_chk("02", z_pkt_02, sizeof(z_pkt_02));
	assert_chk("03_sub3", z_pkt_03_sub3, sizeof(z_pkt_03_sub3));
	assert_chk("04_sub0", z_pkt_04_sub0, sizeof(z_pkt_04_sub0));
	assert_chk("04_subff", z_pkt_04_subff, sizeof(z_pkt_04_subff));
	assert_chk("04_def", z_pkt_04_def, sizeof(z_pkt_04_def));
	assert_chk("07_flag0", z_pkt_07_flag0, sizeof(z_pkt_07_flag0));
	assert_chk("07_flag1", z_pkt_07_flag1, sizeof(z_pkt_07_flag1));
	assert_chk("0c", z_pkt_0c, sizeof(z_pkt_0c));
	assert_chk("ff", z_pkt_ff, sizeof(z_pkt_ff));
	assert_chk("01_common", z_pkt_01_common, sizeof(z_pkt_01_common));
	assert_chk("01_sub54", z_pkt_01_sub54, sizeof(z_pkt_01_sub54));
	assert_chk("01_d8", z_pkt_01_d8, sizeof(z_pkt_01_d8));
	assert_chk("1301_06", z_pkt_1301_06, sizeof(z_pkt_1301_06));
	assert_chk("1501_init", z_pkt_1501_init, sizeof(z_pkt_1501_init));
	assert_chk("2001", z_pkt_2001, sizeof(z_pkt_2001));
	assert_chk("7001_40", z_pkt_7001_40, sizeof(z_pkt_7001_40));
	assert_chk("7401", z_pkt_7401, sizeof(z_pkt_7401));
	assert_chk("7601_0", z_pkt_7601_0, sizeof(z_pkt_7601_0));
	assert_chk("7601_1", z_pkt_7601_1, sizeof(z_pkt_7601_1));
	assert_chk("7601_2", z_pkt_7601_2, sizeof(z_pkt_7601_2));
	assert_chk("7601_3", z_pkt_7601_3, sizeof(z_pkt_7601_3));
	assert_chk("7601_4", z_pkt_7601_4, sizeof(z_pkt_7601_4));
	assert_chk("f301", z_pkt_f301, sizeof(z_pkt_f301));
}

static void test_helios44_and_exif(void)
{
	uint8_t cmd_2c[8]   = { 0x00, 0x00, 0x2C, 0x00, 0x00, 0x00, 0x00, 0x00 };
	uint8_t cmd_1101[8] = { 0x00, 0x00, 0x01, 0x11, 0x00, 0x00, 0x00, 0x00 };
	int     idx;

	host_reset_all();
	lens_cfg_boot();
	zmount_init();

	if (lens_cfg_current() != 0u || lens_cfg_current_focal_mm10() != 580u) {
		fail("default lens not Slot 0 Helios-44 58mm (idx=%u focal=%u)",
		     lens_cfg_current(), lens_cfg_current_focal_mm10());
	}

	send_and_pump(cmd_2c, sizeof(cmd_2c));
	idx = host_spi0_n - 1;
	if (host_spi0_len[idx] != 50u) {
		fail("CMD 0x2C len=%u expected 50", host_spi0_len[idx]);
	}
	assert_chk("rx_2c_helios", host_spi0_tx[idx], 50u);
	if (host_spi0_tx[idx][0x15] != 85u || host_spi0_tx[idx][0x2F] != 85u
	    || host_spi0_tx[idx][0x26] != 0x4Au) {
		fail("Helios-44 EXIF wrong: fidx=%u/%u pupil=0x%02X",
		     host_spi0_tx[idx][0x15], host_spi0_tx[idx][0x2F], host_spi0_tx[idx][0x26]);
	}

	send_and_pump(cmd_1101, sizeof(cmd_1101));
	idx = host_spi0_n - 1;
	if (host_spi0_len[idx] != 74u) {
		fail("CMD 0x1101 len=%u expected 74", host_spi0_len[idx]);
	}
	assert_chk("rx_1101_helios", host_spi0_tx[idx], 74u);
	if (strcmp((const char *)&host_spi0_tx[idx][1], "Helios-44 58mm f/2") != 0) {
		fail("CMD 0x1101 name '%s' mismatch", (const char *)&host_spi0_tx[idx][1]);
	}
}

static void test_aperture_ibis_fix_and_shortcuts(void)
{
	uint8_t cmd_7e_af[8]  = { 0x00, 0x00, 0x01, 0x7E, 0x02, 0x00, 0x00, 0x00 };
	uint8_t cmd_08_hi[8]  = { 0x00, 0x06, 0x08, 0x00, 0x00, 0xD0, 0x07, 0x00 };
	uint8_t cmd_04_f10[8] = { 0x00, 0x00, 0x04, 0x00, 0x02, 0x00, 0x00, 0x00 };
	uint8_t cmd_04_f10b[8] = { 0x00, 0x00, 0x04, 0x00, 0x02, 0x00, 0x00, 0x02 };
	uint8_t cmd_04_f11[8] = { 0x00, 0x00, 0x04, 0x00, 0x02, 0x00, 0x00, 0x08 };
	uint8_t cmd_04_s3_f10[8] = { 0x00, 0x00, 0x04, 0x00, 0x03, 0x40, 0x06, 0x00 };
	uint8_t cmd_04_s3_f11[8] = { 0x00, 0x00, 0x04, 0x00, 0x03, 0x40, 0x06, 0x08 };
	uint8_t cmd_04_s3_f20[8] = { 0x00, 0x00, 0x04, 0x00, 0x03, 0x40, 0x06, 0x30 };
	uint8_t cmd_04_s3_f63[8] = { 0x00, 0x00, 0x04, 0x00, 0x03, 0x40, 0x06, 0x80 };
	uint8_t cmd_04_s3_f71[8] = { 0x00, 0x00, 0x04, 0x00, 0x03, 0x40, 0x06, 0x88 };
	uint8_t cmd_04_s3_f80[8] = { 0x00, 0x00, 0x04, 0x00, 0x03, 0x40, 0x06, 0x90 };
	uint8_t cmd_7901[8]      = { 0x00, 0x00, 0x01, 0x79, 0x00, 0x00, 0x00, 0x00 };
	uint8_t cmd_04_f20[8] = { 0x00, 0x00, 0x04, 0x00, 0x02, 0x00, 0x00, 0x30 };
	uint8_t cmd_04_f28[8] = { 0x00, 0x00, 0x04, 0x00, 0x02, 0x00, 0x00, 0x48 };
	uint8_t cmd_04_f56[8] = { 0x00, 0x00, 0x04, 0x00, 0x02, 0x00, 0x00, 0x78 };
	uint8_t cmd_04_f63[8] = { 0x00, 0x00, 0x04, 0x00, 0x02, 0x00, 0x00, 0x80 };
	uint8_t cmd_04_f71[8] = { 0x00, 0x00, 0x04, 0x00, 0x02, 0x00, 0x00, 0x88 };
	uint8_t cmd_04_f80[8] = { 0x00, 0x00, 0x04, 0x00, 0x02, 0x00, 0x00, 0x8E };
	uint8_t cmd_04_f80b[8] = { 0x00, 0x00, 0x04, 0x00, 0x02, 0x00, 0x00, 0x90 };
	int32_t target = 0;
	uint32_t flags = CFG_FLAGS_DEFAULT;

	host_reset_all();
	lens_cfg_boot();
	zmount_init();

	if (zmount_is_macro()) {
		fail("macro active unexpectedly on boot");
	}

	/* f/1.0 (0x00..0x02) activates manual macro, clears pending AF target,
	 * suppresses AF focus commands even while body is in AF, and restores on >= f/1.1. */
	send_and_pump(cmd_7e_af, sizeof(cmd_7e_af));
	send_and_pump(cmd_08_hi, sizeof(cmd_08_hi));
	send_and_pump(cmd_04_f10, sizeof(cmd_04_f10));
	if (!zmount_is_macro() || zmount_take_target(&target)) {
		fail("f/1.0 did not enter macro and clear pending AF target");
	}
	send_and_pump(cmd_08_hi, sizeof(cmd_08_hi));
	if (zmount_take_target(&target) || host_spi0_tx[host_spi0_n - 1][2] != z_pkt_08_move_lo[2]) {
		fail("macro mode failed to suppress AF target or return move_lo");
	}
	send_and_pump(cmd_04_f10b, sizeof(cmd_04_f10b));
	if (!zmount_is_macro()) {
		fail("f/1.0 tolerance (0x02) failed to stay in macro");
	}
	send_and_pump(cmd_04_f11, sizeof(cmd_04_f11));
	if (zmount_is_macro()) {
		fail("f/1.1 did not exit macro mode");
	}

	/* Live View aperture dial turns on Nikon Zf arrive via CMD 0x04 sub=0x03. */
	send_and_pump(cmd_04_s3_f10, sizeof(cmd_04_s3_f10));
	if (!zmount_is_macro() || host_spi0_tx[host_spi0_n - 1][5] != 0x86u) {
		fail("sub=0x03 f/1.0 did not enter macro or keep 0x86 reply");
	}
	send_and_pump(cmd_04_s3_f11, sizeof(cmd_04_s3_f11));
	if (zmount_is_macro()) {
		fail("sub=0x03 f/1.1 did not exit macro mode");
	}
	send_and_pump(cmd_08_hi, sizeof(cmd_08_hi));
	if (!zmount_take_target(&target) || host_spi0_tx[host_spi0_n - 1][2] != z_pkt_08_move_hi[2]) {
		fail("AF move_hi or target did not resume after leaving f/1.0 via sub=0x03");
	}
	/* Live View scroll-through test via sub=0x03: scrolling f/5.6 -> f/6.3 (120ms)
	 * -> f/7.1 (120ms) -> f/8.0 (hold 500ms) MUST NOT accidentally fire f/6.3 or f/7.1,
	 * and scrolling back f/8.0 -> f/7.1 (600ms) -> f/6.3 (600ms) stays latched until <= f/5.6. */
	cfg_write(CFG_TYPE_FLAGS, CFG_FLAG_MF_PARK);
	send_and_pump(cmd_04_s3_f20, sizeof(cmd_04_s3_f20));
	send_and_pump(cmd_04_s3_f63, sizeof(cmd_04_s3_f63));
	advance_ms(120u);
	send_and_pump(cmd_04_s3_f71, sizeof(cmd_04_s3_f71));
	advance_ms(120u);
	send_and_pump(cmd_04_s3_f80, sizeof(cmd_04_s3_f80));
	advance_ms(400u);
	if (lens_cfg_current() != 0u) {
		fail("f/8.0 fired before 500 ms dwell elapsed");
	}
	advance_ms(150u);
	(void)cfg_read(CFG_TYPE_FLAGS, &flags);
	if (lens_cfg_current() != 1u || !(flags & CFG_FLAG_MF_PARK) || zmount_take_home_req()) {
		fail("scroll-through f/6.3->f/7.1->f/8.0 misbehaved: idx=%u flags=0x%02X",
		     lens_cfg_current(), (unsigned)flags);
	}
	/* Scroll back through f/7.1 and f/6.3 slowly: latch MUST suppress both. */
	send_and_pump(cmd_04_s3_f71, sizeof(cmd_04_s3_f71));
	advance_ms(600u);
	send_and_pump(cmd_04_s3_f63, sizeof(cmd_04_s3_f63));
	advance_ms(600u);
	(void)cfg_read(CFG_TYPE_FLAGS, &flags);
	if (!(flags & CFG_FLAG_MF_PARK) || zmount_take_home_req()) {
		fail("latch failed to block reverse scroll through f/7.1 and f/6.3");
	}
	/* Re-arm via f/2.0, then hold sub=0x03 f/6.3 for 500ms -> toggles MF_PARK off. */
	send_and_pump(cmd_04_s3_f20, sizeof(cmd_04_s3_f20));
	send_and_pump(cmd_04_s3_f63, sizeof(cmd_04_s3_f63));
	advance_ms(550u);
	(void)cfg_read(CFG_TYPE_FLAGS, &flags);
	if (flags & CFG_FLAG_MF_PARK) {
		fail("sub=0x03 f/6.3 hold did not toggle MF_PARK off");
	}
	/* Reset back to Slot 0 and re-arm latch for subsequent checks. */
	lens_cfg_select(0u);
	send_and_pump(cmd_04_f56, sizeof(cmd_04_f56));

	/* Normal stopping down (f/2.0, f/2.8, f/5.6) MUST NOT change focal length (580). */
	send_and_pump(cmd_04_f20, sizeof(cmd_04_f20));
	send_and_pump(cmd_04_f28, sizeof(cmd_04_f28));
	send_and_pump(cmd_04_f56, sizeof(cmd_04_f56));
	if (z_pkt_2c_exif[0x15] != 85u || lens_cfg_current() != 0u) {
		fail("IBIS bug regressed: stopping down altered fidx=%u", z_pkt_2c_exif[0x15]);
	}

	/* f/8.0 (0x8E..0x90) cycles +1 lens only once while held, without entering macro. */
	send_and_pump(cmd_04_f80, sizeof(cmd_04_f80));
	advance_ms(550u);
	send_and_pump(cmd_04_f80b, sizeof(cmd_04_f80b));
	advance_ms(550u);
	if (lens_cfg_current() != 1u || lens_cfg_current_focal_mm10() != 500u || zmount_is_macro()) {
		fail("f/8.0 cycle failed: idx=%u focal=%u macro=%u",
		     lens_cfg_current(), lens_cfg_current_focal_mm10(), zmount_is_macro());
	}

	/* Re-arm via normal aperture (f/5.6), then f/6.3 toggles MF park flag preserving ALT_BANK. */
	cfg_write(CFG_TYPE_FLAGS, CFG_FLAG_MF_PARK | CFG_FLAG_ALT_BANK);
	send_and_pump(cmd_04_f56, sizeof(cmd_04_f56));
	send_and_pump(cmd_04_f63, sizeof(cmd_04_f63));
	advance_ms(550u);
	send_and_pump(cmd_04_f63, sizeof(cmd_04_f63));
	advance_ms(550u);
	(void)cfg_read(CFG_TYPE_FLAGS, &flags);
	if ((flags & (CFG_FLAG_MF_PARK | CFG_FLAG_ALT_BANK)) != CFG_FLAG_ALT_BANK) {
		fail("f/6.3 toggle off failed: flags=0x%02X", (unsigned)flags);
	}
	send_and_pump(cmd_04_f56, sizeof(cmd_04_f56));
	send_and_pump(cmd_04_f63, sizeof(cmd_04_f63));
	advance_ms(550u);
	(void)cfg_read(CFG_TYPE_FLAGS, &flags);
	if ((flags & (CFG_FLAG_MF_PARK | CFG_FLAG_ALT_BANK))
	    != (CFG_FLAG_MF_PARK | CFG_FLAG_ALT_BANK)) {
		fail("f/6.3 toggle on failed: flags=0x%02X", (unsigned)flags);
	}

	/* Re-arm via f/2.8, then f/7.1 requests manual homing after dwell. */
	send_and_pump(cmd_04_f28, sizeof(cmd_04_f28));
	send_and_pump(cmd_04_f71, sizeof(cmd_04_f71));
	advance_ms(550u);
	if (!zmount_take_home_req()) {
		fail("f/7.1 failed to set manual home request");
	}
	if (zmount_take_home_req()) {
		fail("manual home request did not self-clear");
	}

	/* Shutdown during pending shortcut dwell MUST NOT write Flash. */
	send_and_pump(cmd_04_f28, sizeof(cmd_04_f28));
	send_and_pump(cmd_04_f80, sizeof(cmd_04_f80));
	advance_ms(200u);
	send_and_pump(cmd_7901, sizeof(cmd_7901));
	advance_ms(600u);
	if (lens_cfg_current() != 1u) {
		fail("shortcut fired during shutdown (idx=%u)", lens_cfg_current());
	}
}

static void test_focus_telem_and_shutdown(void)
{
	uint8_t cmd_7e_af[8]  = { 0x00, 0x00, 0x01, 0x7E, 0x02, 0x00, 0x00, 0x00 };
	uint8_t cmd_7e_mf[8]  = { 0x00, 0x00, 0x01, 0x7E, 0x03, 0x00, 0x00, 0x00 };
	uint8_t cmd_08_hi[8]  = { 0x00, 0x06, 0x08, 0x00, 0x00, 0xD0, 0x07, 0x00 }; /* 2000 -> clamp 1632 */
	uint8_t cmd_08_lo[8]  = { 0x00, 0x0E, 0x08, 0x00, 0x00, 0x05, 0x00, 0x00 }; /* 5 -> clamp 32 */
	uint8_t cmd_1001_a[8] = { 0x00, 0x00, 0x01, 0x10, 0x00, 0x00, 0x00, 0x00 };
	uint8_t cmd_1001_d[8] = { 0x00, 0x00, 0x01, 0x10, 0x00, 0x0D, 0x00, 0x00 };
	uint8_t cmd_1601[8]   = { 0x00, 0x00, 0x01, 0x16, 0x00, 0x00, 0x00, 0x00 };
	uint8_t cmd_7601[8]   = { 0x00, 0x00, 0x01, 0x76, 0x00, 0x00, 0x00, 0x00 };
	uint8_t cmd_7901[8]   = { 0x00, 0x00, 0x01, 0x79, 0x00, 0x00, 0x00, 0x00 };
	int32_t target = 0;
	int i;

	host_reset_all();
	lens_cfg_boot();
	zmount_init();

	/* 1001 runtime checksum recomputation for 24B and 28B variants. */
	send_and_pump(cmd_1001_a, sizeof(cmd_1001_a));
	if (host_spi0_len[host_spi0_n - 1] != 24u) {
		fail("1001_a len=%u expected 24", host_spi0_len[host_spi0_n - 1]);
	}
	assert_chk("tx_1001_a", host_spi0_tx[host_spi0_n - 1], 24u);

	send_and_pump(cmd_1001_d, sizeof(cmd_1001_d));
	if (host_spi0_len[host_spi0_n - 1] != 28u) {
		fail("1001_0d len=%u expected 28", host_spi0_len[host_spi0_n - 1]);
	}
	assert_chk("tx_1001_0d", host_spi0_tx[host_spi0_n - 1], 28u);

	/* AF active & target clamping. */
	send_and_pump(cmd_7e_af, sizeof(cmd_7e_af));
	if (!zmount_is_af() || zmount_is_mf()) {
		fail("7E01 sub=02 did not enter AF");
	}
	send_and_pump(cmd_08_hi, sizeof(cmd_08_hi));
	if (!zmount_take_target(&target) || target != (Z_FOCUS_MAX << 2)) {
		fail("08 clamp hi failed: target=%d", (int)target);
	}
	send_and_pump(cmd_08_lo, sizeof(cmd_08_lo));
	if (!zmount_take_target(&target) || target != (Z_FOCUS_MIN << 2)) {
		fail("08 clamp lo failed: target=%d", (int)target);
	}

	/* 7601 5-stage handshake progression. */
	for (i = 0; i < 13; i++) {
		send_and_pump(cmd_7601, sizeof(cmd_7601));
	}
	if (host_spi0_tx[host_spi0_n - 1][5] != z_pkt_7601_4[5]) {
		fail("7601 final stage mismatch");
	}

	/* 1601 starts 1 ms SERCOM1 telemetry after 2 ms delay. */
	send_and_pump(cmd_1601, sizeof(cmd_1601));
	host_track_pos = 1000; /* zpos = 250 */
	host_us += 2100u;
	zmount_poll(host_track_pos);
	host_us += 1100u;
	zmount_poll(host_track_pos);
	if (host_spi1_n < 2) {
		fail("1 ms telemetry did not transmit (%d frames)", host_spi1_n);
	} else {
		uint16_t zpos = (uint16_t)host_spi1_tx[host_spi1_n - 1][2]
		                | ((uint16_t)host_spi1_tx[host_spi1_n - 1][3] << 8);
		assert_chk("telem_1ms", host_spi1_tx[host_spi1_n - 1], 42u);
		if (zpos != 250u) {
			fail("telemetry pos=%u expected 250", zpos);
		}
	}

	/* Locked telemetry ignores ±2 count boundary noise around 1002 -> 250/251,
	 * then tracks immediately on >= 5 count slip or unlock. */
	zmount_set_locked(1u);
	host_us += 1100u;
	zmount_poll(1002);
	host_us += 1100u;
	zmount_poll(1004);
	{
		uint16_t zpos_locked = (uint16_t)host_spi1_tx[host_spi1_n - 1][2]
		                       | ((uint16_t)host_spi1_tx[host_spi1_n - 1][3] << 8);
		if (zpos_locked != 250u) {
			fail("locked telemetry flickered to %u on +4 noise", zpos_locked);
		}
	}
	host_us += 1100u;
	zmount_poll(1006); /* +6 >= 5 -> updates to 252 */
	{
		uint16_t zpos_slip = (uint16_t)host_spi1_tx[host_spi1_n - 1][2]
		                     | ((uint16_t)host_spi1_tx[host_spi1_n - 1][3] << 8);
		if (zpos_slip != 252u) {
			fail("locked telemetry did not follow >=5 count slip (%u)", zpos_slip);
		}
	}
	zmount_set_locked(0u);

	/* MF state & CMD 0x7901 shutdown teardown. */
	send_and_pump(cmd_7e_mf, sizeof(cmd_7e_mf));
	if (!zmount_is_mf()) {
		fail("7E01 sub=03 did not enter MF");
	}
	send_and_pump(cmd_7901, sizeof(cmd_7901));
	if (!zmount_shutdown_pending()) {
		fail("7901 did not flag shutdown");
	}
	host_us += 1100u;
	zmount_poll(host_track_pos);
	if (!host_spi1_idle_called) {
		fail("7901 did not idle SERCOM1 after 1 ms");
	}
}

int main(void)
{
	printf("=== TZM-02 Nikon Z Protocol Suite ===\n");
	test_fixed_checksums();
	test_helios44_and_exif();
	test_aperture_ibis_fix_and_shortcuts();
	test_focus_telem_and_shutdown();
	printf("zmount: %d failure(s)\n", failures);
	return failures ? 1 : 0;
}
