/* main.c -- Open-source Techart TZM-02 firmware (Nikon Z + closed-loop servo).
 *
 * Designed for Nikon Zf + manual M-mount / adapted glass (default Slot 0: Helios-44 58mm f/2).
 * Key improvements over stock v1.3.0:
 *   1. Continuous 5 ms closed-loop velocity + feedforward + anti-stiction servo.
 *   2. Preserves active lens focal length when stopping down (fixes stock IBIS bug).
 *   3. Safe edge-triggered aperture shortcuts: f/1.0 hold for +4.5 mm manual macro,
 *      f/6.3 toggle MF park, f/7.1 home, f/8.0 cycle lens preset.
 *   4. Coil release on idle/shutdown + clean SERCOM1 teardown on CMD 0x7901.
 *   5. Compile-time switchable debug Flash trace ring (0x16000) stripped in release.
 */
#include "board.h"
#include "clock.h"
#include "delay.h"
#include "abs_encoder.h"
#include "motor.h"
#include "servo.h"
#include "cfg.h"
#include "lens_cfg.h"
#include "diag.h"
#include "trail.h"
#include "z_spi.h"
#include "zmount.h"

#define PAGE_BOOT      0u
#define PAGE_ZDAT_150  1u
#define PAGE_ZLOG0     2u
#define PAGE_ZLOG_N    9u
#define PAGE_ZDAT_1500 11u
#define PAGE_ZDAT_OFF  12u
#define PAGE_FOCUS0    13u
#define PAGE_FOCUS_MAX 31u

#define MF_DEBOUNCE_MS     40u
#define MF_DEADBAND        32
#define AF_IDLE_RELEASE_MS 60u
#define AF_WAKE_DEADBAND   12
#define AF_LOCK_HYST       16

static const struct servo_cfg AF_CFG = {
	.stop_ms             = 48u,
	.stop_near_ms        = 0u,
	.v_cruise            = 19000,
	.v_min               = 650,
	.ff_div              = 33u,
	.ff_offset           = 175u,
	.tau_ms              = 14u,
	.v_arrive            = 800,
	.arrive_steps        = 2u,
	.kp_div              = 26u,
	.boost_up            = 24u,
	.boost_down          = 24u,
	.boost_max           = 600u,
	.duty_floor          = 240u,
	.duty_max            = MOTOR_DUTY_MAX,
	.tolerance           = 6,
	.settle_counts       = 16,
	.ends_settle         = 0u,
	.end_lo              = (int32_t)Z_FOCUS_MIN << 2,
	.end_hi              = (int32_t)Z_FOCUS_MAX << 2,
	.aim_ahead           = 0,
	.noise               = 8,
	.stall_ms            = 300u,
	.timeout_ms          = 1500u,
	.total_ms            = 0u,
	.pump                = 0,
	.retarget            = 0,
	.abort               = 0,
	.retarget_min        = 8,
	.lock_hyst           = AF_LOCK_HYST,
	.reverse_brake_ms    = 25u,
	.reverse_brake_above = 1500,
	.end_release         = 0u,
	.dry                 = 0u,
};

#define PARK_NONE          0u
#define PARK_INF           1u
#define PARK_MACRO         2u
#define PARK_EXIT_INF      3u

static uint8_t  g_park_mode;
static uint8_t  g_park_due;
static uint8_t  g_macro_extended;
static uint32_t g_park_edge_ms;
static uint8_t  g_motor_held;
static uint32_t g_motor_idle_ms;
static uint8_t  g_af_locked;
static int32_t  g_locked_target;
static uint8_t  g_off_logged;
#ifndef TZM_NO_LOG
static uint32_t g_focus_page = PAGE_FOCUS0;
static uint8_t  g_snap150_done;
static uint8_t  g_snap1500_done;
#endif

static void bus_pump(int32_t pos)
{
	zmount_poll(pos);
}

static uint8_t af_retarget(int32_t *target)
{
	return zmount_take_target(target);
}

static uint8_t af_abort(void)
{
	return (uint8_t)(zmount_shutdown_pending() || !zmount_is_af()
	                 || zmount_is_macro());
}

static uint8_t mf_abort(void)
{
	int32_t dummy;
	return (uint8_t)(zmount_shutdown_pending() || !zmount_is_mf()
	                 || zmount_is_macro() || zmount_peek_target(&dummy));
}

static uint8_t macro_abort(void)
{
	return (uint8_t)(zmount_shutdown_pending() || !zmount_is_macro());
}

static uint8_t exit_macro_abort(void)
{
	int32_t dummy;
	return (uint8_t)(zmount_shutdown_pending() || zmount_is_macro()
	                 || zmount_peek_target(&dummy));
}

#ifndef TZM_NO_LOG
static void log_focus_result(const struct servo_result *r)
{
	int32_t span;

	if (g_focus_page > PAGE_FOCUS_MAX) {
		return;
	}
	span = r->target - r->start;
	if (span < 0) {
		span = -span;
	}
	if (g_focus_page < PAGE_FOCUS0 + 6u || span >= 40
	    || r->retargets >= 2u || r->outcome != SERVO_OK
	    || r->peak_overshoot >= 16 || r->ms >= 80u) {
		trail_focus(g_focus_page, r);
		g_focus_page++;
	}
}
#else
static inline void log_focus_result(const struct servo_result *r) { (void)r; }
#endif

static void load_infinity_zero(void)
{
	uint32_t home = 0xFFFFFFFFu;
	uint16_t raw_cal;

	if (cfg_read(CFG_TYPE_HOME, &home) && home < (uint32_t)ENC_COUNTS) {
		abs_encoder_set_zero((uint16_t)home);
		return;
	}

	raw_cal = *(const volatile uint16_t *)FACTORY_ENC_ZERO_ADDR;
	if (raw_cal < (uint16_t)ENC_COUNTS) {
		abs_encoder_set_zero(raw_cal);
		return;
	}

	abs_encoder_set_zero(abs_encoder_raw());
}

static void do_manual_home(void)
{
	uint16_t prev_raw = abs_encoder_raw();
	uint32_t t0 = millis();
	uint32_t still_ms = 0u;
	uint32_t last_step = t0;
	uint16_t final_raw;
	int32_t  inf_offset = (int32_t)Z_FOCUS_MIN << 2;

	motor_drive(-750);
	while ((uint32_t)(millis() - t0) < 600u) {
		uint32_t now = millis();
		zmount_poll(abs_encoder_track());
		if (zmount_shutdown_pending()) {
			motor_release();
			return;
		}
		if ((uint32_t)(now - last_step) >= 5u) {
			uint16_t cur_raw = abs_encoder_raw();
			int32_t d = abs_encoder_delta(cur_raw, prev_raw);
			if (d < 0) {
				d = -d;
			}
			still_ms = (d <= 4) ? (still_ms + (now - last_step)) : 0u;
			prev_raw = cur_raw;
			last_step = now;
			if (still_ms >= 60u) {
				break;
			}
		}
	}

	motor_brake();
	delay_ms(30u);
	motor_release();
	delay_ms(40u);

	final_raw = abs_encoder_raw();
	/* Keep physical hard-stop slightly below Z_FOCUS_MIN * 4 so Z_FOCUS_MIN is safe. */
	final_raw = (uint16_t)((final_raw - inf_offset) & ENC_COUNTS_MASK);
	abs_encoder_set_zero(final_raw);
	cfg_write(CFG_TYPE_HOME, (uint32_t)final_raw);
	diag_tally_mark(DIAG_MARK_HOME, (uint8_t)(final_raw >> 8));
}

static uint8_t wanted_park_mode(void)
{
	uint32_t flags = CFG_FLAGS_DEFAULT;

	if (zmount_is_macro()) {
		return PARK_MACRO;
	}
	if (!zmount_is_mf()) {
		return PARK_NONE;
	}
	(void)cfg_read(CFG_TYPE_FLAGS, &flags);
	return (flags & CFG_FLAG_MF_PARK) ? PARK_INF : PARK_NONE;
}

static void park_service(int32_t pos)
{
	uint8_t wanted = wanted_park_mode();

	if (wanted == PARK_NONE && g_park_mode == PARK_MACRO && g_macro_extended) {
		g_macro_extended = 0u;
		g_park_mode      = PARK_EXIT_INF;
		g_park_due       = 1u;
		g_park_edge_ms   = millis();
		diag_tally_mark(0x3Du, PARK_EXIT_INF);
	} else if (g_park_mode == PARK_EXIT_INF) {
		if (wanted != PARK_NONE) {
			g_park_mode    = wanted;
			g_park_due     = 1u;
			g_park_edge_ms = millis();
			diag_tally_mark(0x3Du, wanted);
		} else {
			int32_t dummy;
			if (zmount_peek_target(&dummy)) {
				g_park_mode = PARK_NONE;
				g_park_due  = 0u;
			}
		}
	} else if (wanted == PARK_NONE) {
		g_macro_extended = 0u;
		g_park_due       = 0u;
		g_park_mode      = PARK_NONE;
		return;
	} else if (wanted != g_park_mode) {
		if (g_park_mode == PARK_MACRO) {
			g_macro_extended = 0u;
		}
		g_park_due     = 1u;
		g_park_edge_ms = millis();
		g_park_mode    = wanted;
		diag_tally_mark(0x3Du, wanted);
	}

	if (g_park_due && (uint32_t)(millis() - g_park_edge_ms) >= MF_DEBOUNCE_MS) {
		uint8_t mode = g_park_mode;
		int32_t target_raw = (mode == PARK_MACRO)
		                     ? ((int32_t)Z_FOCUS_MAX << 2)
		                     : ((int32_t)Z_FOCUS_MIN << 2);
		int32_t err = pos - target_raw;
		g_park_due = 0u;
		if (mode == PARK_MACRO) {
			g_macro_extended = 1u;
		} else if (mode == PARK_EXIT_INF) {
			g_park_mode = PARK_NONE;
		}
		if (err < 0) {
			err = -err;
		}
		if (err > MF_DEADBAND) {
			struct servo_cfg cfg = AF_CFG;
			struct servo_result res;
			cfg.pump        = bus_pump;
			cfg.abort       = (mode == PARK_MACRO) ? macro_abort
			                  : ((mode == PARK_EXIT_INF) ? exit_macro_abort : mf_abort);
			cfg.retarget    = 0;
			cfg.end_release = 1u;
			servo_move_to(target_raw, &cfg, &res);
			g_motor_held = 0u;
			diag_tally_mark(DIAG_MARK_FOCUS, (uint8_t)((mode << 4) | (res.outcome & 0x0Fu)));
			log_focus_result(&res);
		} else {
			diag_tally_mark(0x3Eu, (uint8_t)((pos >> 6) & 0xFFu));
		}
	}
}

#ifndef TZM_NO_LOG
static void dbg_service(void)
{
	uint32_t now = millis();
	struct zmount_hw_snap snap;

	if (z_spi1_busy()) {
		return;
	}
	if (!g_snap150_done && now >= 150u) {
		g_snap150_done = 1u;
		zmount_get_hw_snap(&snap);
		trail_zdat(PAGE_ZDAT_150, &snap);
		zmount_dbg_flush(PAGE_ZLOG0, PAGE_ZLOG_N, 1u);
	}
	if (!g_snap1500_done && now >= 1500u) {
		g_snap1500_done = 1u;
		zmount_dbg_flush(PAGE_ZLOG0, PAGE_ZLOG_N, 1u);
		zmount_get_hw_snap(&snap);
		trail_zdat(PAGE_ZDAT_1500, &snap);
	}
	if (g_snap150_done) {
		zmount_dbg_flush(PAGE_ZLOG0, PAGE_ZLOG_N, 0u);
	}
}
#else
static inline void dbg_service(void) {}
#endif

int main(void)
{
	uint32_t rcause = PM->RCAUSE.reg;
	uint32_t boot_idx;
	uint32_t noinit_n;
	struct servo_cfg af_cfg;
	struct servo_result res;

	clock_init();
	board_init_pins();
	delay_init();
	PORT_IOBUS->Group[0].OUTCLR.reg = (1u << PIN_LED_AUX);

	boot_idx = diag_boot_tally(rcause);
	noinit_n = diag_begin(boot_idx);
	trail_set_boot(noinit_n, boot_idx);

	abs_encoder_init();
	load_infinity_zero();
	motor_init();
	motor_release();

	lens_cfg_boot();
	z_spi_init();
	zmount_init();

	PORT_IOBUS->Group[0].OUTSET.reg = (1u << PIN_PWR_CTRL);
	delay_ms(5u);
	abs_encoder_track_sync();

	trail_boot(PAGE_BOOT, abs_encoder_get_zero(), abs_encoder_raw(),
	           lens_cfg_current_focal_mm10(), lens_cfg_current());

	af_cfg          = AF_CFG;
	af_cfg.pump     = bus_pump;
	af_cfg.retarget = af_retarget;
	af_cfg.abort    = af_abort;

	g_park_mode      = wanted_park_mode();
	g_park_due       = 0u;
	g_macro_extended = 0u;
	g_motor_held    = 0u;
	g_af_locked     = 0u;
	g_locked_target = 0;
	g_off_logged    = 0u;
#ifndef TZM_NO_LOG
	g_snap150_done  = 0u;
	g_snap1500_done = 0u;
#endif

	for (;;) {
		int32_t pos = abs_encoder_track();
		int32_t target_raw;

		zmount_poll(pos);

		if (zmount_shutdown_pending()) {
			motor_release();
			g_motor_held = 0u;
			g_af_locked  = 0u;
			zmount_set_locked(0u);
			if (!g_off_logged) {
#ifndef TZM_NO_LOG
				struct zmount_hw_snap snap;
				zmount_dbg_flush(PAGE_ZLOG0, PAGE_ZLOG_N, 1u);
				zmount_get_hw_snap(&snap);
				trail_zdat(PAGE_ZDAT_OFF, &snap);
#endif
				g_off_logged = 1u;
				diag_tally_mark(DIAG_MARK_OFF, zmount_state());
			}
			continue;
		}

		dbg_service();

		if (zmount_take_home_req()) {
			zmount_set_locked(0u);
			do_manual_home();
			g_motor_held     = 0u;
			g_af_locked      = 0u;
			g_park_mode      = wanted_park_mode();
			g_park_due       = 0u;
			g_macro_extended = 0u;
			continue;
		}

		if ((!zmount_is_af() || zmount_is_macro()) && g_af_locked) {
			g_af_locked = 0u;
			zmount_set_locked(0u);
		}

		if (zmount_take_target(&target_raw)) {
			if (zmount_is_af() && !zmount_is_macro()) {
				int32_t clamped = target_raw;
				int32_t diff_pos;
				int32_t diff_lock;
				uint8_t wake;
				if (g_park_mode == PARK_EXIT_INF) {
					g_park_mode = PARK_NONE;
					g_park_due  = 0u;
				}
				if (clamped < af_cfg.end_lo) {
					clamped = af_cfg.end_lo;
				} else if (clamped > af_cfg.end_hi) {
					clamped = af_cfg.end_hi;
				}
				diff_pos = clamped - pos;
				if (diff_pos < 0) {
					diff_pos = -diff_pos;
				}
				if (g_af_locked) {
					diff_lock = clamped - g_locked_target;
					if (diff_lock < 0) {
						diff_lock = -diff_lock;
					}
					wake = (uint8_t)(diff_lock > AF_LOCK_HYST
					                 || diff_pos > (AF_LOCK_HYST + af_cfg.settle_counts + 10));
				} else {
					wake = (uint8_t)(diff_pos > AF_WAKE_DEADBAND);
					if (!wake) {
						g_af_locked     = 1u;
						g_locked_target = clamped;
						zmount_set_locked(1u);
					}
				}
				if (wake) {
					g_af_locked = 0u;
					zmount_set_locked(0u);
					servo_move_to(clamped, &af_cfg, &res);
					g_motor_held    = 1u;
					g_motor_idle_ms = millis();
					if (res.outcome == SERVO_OK) {
						g_af_locked     = 1u;
						g_locked_target = res.target;
						zmount_set_locked(1u);
					}
					log_focus_result(&res);
				}
			}
			continue;
		}

		if (g_motor_held && (!zmount_is_af() || zmount_is_macro()
		    || (uint32_t)(millis() - g_motor_idle_ms) >= AF_IDLE_RELEASE_MS)) {
			motor_release();
			g_motor_held = 0u;
		}

		park_service(pos);
	}
}
