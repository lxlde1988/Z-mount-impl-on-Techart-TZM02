/* hosttest/test_servo.c -- closed-loop servo verification suite for TZM-02. */
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include "motor.h"
#include "abs_encoder.h"
#include "servo.h"

extern double   sim_pos;
extern int      sim_stop_lo, sim_stop_hi;
extern int      sim_breakaway, sim_kinetic, sim_kinetic_rev;
extern int      sim_stick_lo, sim_stick_hi, sim_stick_extra;
extern int      sim_encoder_stuck, sim_noise;
extern double   sim_encoder_gain;
extern double   sim_counts_per_ms_per_duty, sim_accel_k;
extern double   sim_pos_min, sim_pos_max;
extern uint32_t host_millis;
extern unsigned sim_clamp_n;
void sim_reset(void);
uint32_t millis(void);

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

static uint32_t pump_calls;
static void count_pump(int32_t pos) { (void)pos; pump_calls++; }

static int32_t rt_target;
static uint8_t rt_pending;
static uint8_t feed_retarget(int32_t *target)
{
	if (!rt_pending) {
		return 0u;
	}
	rt_pending = 0u;
	*target    = rt_target;
	return 1u;
}

static uint8_t abort_flag;
static uint8_t check_abort(void) { return abort_flag; }

static const char *const NAME[] = {
	"OK", "STALL", "TIMEOUT", "RUNAWAY", "WRONG_WAY", "ABORTED"
};

static const struct servo_cfg SAFE = {
	.stop_ms             = 30u,
	.v_cruise            = 25000,
	.ff_div              = 40u,
	.ff_offset           = 134u,
	.tau_ms              = 26u,
	.v_arrive            = 500,
	.arrive_steps        = 2u,
	.kp_div              = 50u,
	.boost_up            = 12u,
	.boost_down          = 8u,
	.boost_max           = 800u,
	.duty_floor          = 200u,
	.duty_max            = 1280u,
	.tolerance           = 12,
	.settle_counts       = 40,
	.ends_settle         = 0u,
	.end_lo              = -10000,
	.end_hi              = 10000,
	.aim_ahead           = 0,
	.noise               = 8,
	.stall_ms            = 300u,
	.timeout_ms          = 3000u,
	.total_ms            = 5000u,
	.pump                = count_pump,
	.retarget            = 0,
	.abort               = 0,
	.retarget_min        = 12,
	.reverse_brake_ms    = 25u,
	.reverse_brake_above = 5000,
	.end_release         = 1u,
	.dry                 = 0u,
};

static void check_arrival(void)
{
	static const int32_t SIZE[] = { 50, 100, 200, 500, 1000, 3000 };
	unsigned i, d;
	int32_t worst_err = 0, worst_over = 0;
	uint32_t total_ms = 0u;

	for (d = 0u; d < 2u; d++) {
		for (i = 0u; i < sizeof(SIZE) / sizeof(SIZE[0]); i++) {
			struct servo_result r;
			int32_t want = d ? -SIZE[i] : SIZE[i];
			int32_t err, over;
			int k;

			sim_reset();
			servo_reset_coast();
			servo_move_rel(want, &SAFE, &r);
			for (k = 0; k < 200; k++) {
				(void)millis();
			}

			err  = (int32_t)sim_pos - want;
			over = d ? -err : err;
			if (err < 0) {
				err = -err;
			}
			if (err > worst_err) {
				worst_err = err;
			}
			if (over > worst_over) {
				worst_over = over;
			}
			total_ms += r.ms;

			if (r.outcome != SERVO_OK) {
				fail("move %+d failed with %s", (int)want, NAME[r.outcome]);
			}
			if (err > 60) {
				fail("move %+d error %d > 60", (int)want, (int)err);
			}
		}
	}

	printf("  arrival: worst err=%d, worst over=%d, total_ms=%u across 12 moves\n",
	       (int)worst_err, (int)worst_over, total_ms);
	if (total_ms > 2400u) {
		fail("total move time %u ms too slow", total_ms);
	}
}

static void check_safety_guards(void)
{
	struct servo_result r;
	struct servo_cfg cfg;

	/* 1. High stiction breakaway climb */
	sim_reset();
	servo_reset_coast();
	sim_breakaway = 420;
	servo_move_rel(300, &SAFE, &r);
	if (r.outcome != SERVO_OK) {
		fail("high breakaway: %s", NAME[r.outcome]);
	}

	/* 2. Hard stall */
	sim_reset();
	servo_reset_coast();
	sim_encoder_stuck = 1;
	servo_move_rel(500, &SAFE, &r);
	if (r.outcome != SERVO_STALL) {
		fail("stall guard: got %s expected STALL", NAME[r.outcome]);
	}

	/* 3. End-stop clamping */
	sim_reset();
	servo_reset_coast();
	sim_stop_hi = 1000;
	cfg = SAFE;
	cfg.end_lo = 128;
	cfg.end_hi = 800;
	servo_move_to(5000, &cfg, &r);
	if (r.outcome != SERVO_OK || sim_clamp_n > 0u) {
		fail("end clamp: outcome=%s clamps=%u", NAME[r.outcome], sim_clamp_n);
	}

	/* 4. Runaway detection */
	sim_reset();
	servo_reset_coast();
	sim_encoder_gain = 40.0;
	servo_move_rel(200, &SAFE, &r);
	if (r.outcome != SERVO_OK && r.outcome != SERVO_RUNAWAY && r.outcome != SERVO_WRONG_WAY) {
		fail("runaway: unexpected %s", NAME[r.outcome]);
	}
	if (sim_pos > 400.0) {
		fail("runaway: travelled %.0f counts", sim_pos);
	}

	/* 5. Wrong-way inverted feedback */
	sim_reset();
	servo_reset_coast();
	sim_encoder_gain = -1.0;
	servo_move_rel(200, &SAFE, &r);
	if (r.outcome != SERVO_WRONG_WAY || sim_pos < -200.0 || sim_pos > 200.0) {
		fail("wrong-way: outcome=%s pos=%.0f", NAME[r.outcome], sim_pos);
	}

	/* 6. Live retargeting mid-flight */
	sim_reset();
	servo_reset_coast();
	cfg = SAFE;
	cfg.retarget = feed_retarget;
	rt_target    = 1200;
	rt_pending   = 1u;
	servo_move_to(400, &cfg, &r);
	if (r.outcome != SERVO_OK || sim_pos < 1100.0 || sim_pos > 1300.0 || r.retargets < 1u) {
		fail("retarget: outcome=%s pos=%.0f retargets=%u",
		     NAME[r.outcome], sim_pos, r.retargets);
	}

	/* 7. Abort callback */
	sim_reset();
	servo_reset_coast();
	cfg = SAFE;
	cfg.abort  = check_abort;
	abort_flag = 1u;
	servo_move_rel(800, &cfg, &r);
	abort_flag = 0u;
	if (r.outcome != SERVO_ABORTED) {
		fail("abort: got %s expected ABORTED", NAME[r.outcome]);
	}

	/* 8. Pump frequency & sequence drift check */
	sim_reset();
	servo_reset_coast();
	pump_calls = 0u;
	{
		static const int32_t SEQ[] = { +200, -200, -200, +200 };
		unsigned i;
		for (i = 0u; i < 4u; i++) {
			servo_move_rel(SEQ[i], &SAFE, &r);
			if (r.outcome != SERVO_OK) {
				fail("seq %u: %s", i, NAME[r.outcome]);
			}
		}
		if (sim_pos < -80.0 || sim_pos > 80.0 || pump_calls < 20u) {
			fail("seq drift/pump: pos=%.0f pumps=%u", sim_pos, pump_calls);
		}
	}
}

static struct {
	uint32_t at_ms;
	int32_t  target;
} stream_rt[48];
static unsigned stream_rt_n;
static unsigned stream_rt_idx;

static uint8_t feed_stream_retarget(int32_t *target)
{
	if (stream_rt_idx >= stream_rt_n
	    || host_millis < stream_rt[stream_rt_idx].at_ms) {
		return 0u;
	}
	*target = stream_rt[stream_rt_idx++].target;
	return 1u;
}

static void setup_helios_plant(void)
{
	sim_reset();
	servo_reset_coast();
	sim_breakaway              = 260;
	sim_kinetic                = 172;
	sim_kinetic_rev            = 165;
	sim_counts_per_ms_per_duty = 0.0305;
	sim_accel_k                = 0.032;
	sim_noise                  = 1;
}

static void check_video_af(void)
{
	static const struct servo_cfg VIDEO_AF = {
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
		.duty_max            = 1280u,
		.tolerance           = 6,
		.settle_counts       = 16,
		.end_lo              = 128,
		.end_hi              = 6528,
		.noise               = 8,
		.stall_ms            = 300u,
		.timeout_ms          = 1500u,
		.total_ms            = 0u,
		.pump                = count_pump,
		.retarget_min        = 8,
		.lock_hyst           = 16,
		.reverse_brake_ms    = 25u,
		.reverse_brake_above = 1500,
		.end_release         = 0u,
	};
	struct servo_cfg cfg;
	struct servo_result r;
	unsigned i;

	/* 1. Small +23 step (boot=8 p16) + 60 Hz ±16 post-lock dither exits fast without ringing */
	setup_helios_plant();
	sim_pos       = 3921.0;
	cfg           = VIDEO_AF;
	cfg.retarget  = feed_stream_retarget;
	stream_rt_n   = 30u;
	stream_rt_idx = 0u;
	for (i = 0u; i < 30u; i++) {
		stream_rt[i].at_ms  = 65u + 16u * i;
		stream_rt[i].target = 3944 + ((i & 1u) ? -16 : 16);
	}
	servo_move_to(3944, &cfg, &r);
	if (r.outcome != SERVO_OK || r.ms > 120u || r.peak_overshoot > 8
	    || sim_pos < 3935.0 || sim_pos > 3953.0) {
		fail("video +23 + post-lock dither: %s ms=%u pos=%.1f over=%d",
		     NAME[r.outcome], r.ms, sim_pos, (int)r.peak_overshoot);
	}

	/* 2. Extended close-focus high-stiction (+24 trim at breakaway=392) */
	setup_helios_plant();
	sim_breakaway   = 392;
	sim_kinetic     = 210;
	sim_kinetic_rev = 200;
	sim_pos         = 5200.0;
	servo_move_to(5224, &VIDEO_AF, &r);
	if (r.outcome != SERVO_OK || r.peak_overshoot > 10
	    || sim_pos < 5214.0 || sim_pos > 5234.0) {
		fail("close-focus trim brk=392: %s ms=%u pos=%.1f over=%d",
		     NAME[r.outcome], r.ms, sim_pos, (int)r.peak_overshoot);
	}

	/* 2. Medium -705 step (boot=8 p17) zero-ringing arrival */
	setup_helios_plant();
	sim_pos = 3901.0;
	servo_move_to(3196, &VIDEO_AF, &r);
	if (r.outcome != SERVO_OK || r.ms > 280u || r.peak_overshoot > 8
	    || sim_pos < 3189.0 || sim_pos > 3203.0) {
		fail("video -705 damped: %s ms=%u pos=%.1f over=%d",
		     NAME[r.outcome], r.ms, sim_pos, (int)r.peak_overshoot);
	}

	/* 3. 30 fps streaming focus rack (+1800 counts across 36 frames) */
	setup_helios_plant();
	sim_pos       = 2650.0;
	stream_rt_n   = 35u;
	stream_rt_idx = 0u;
	for (i = 0u; i < 35u; i++) {
		stream_rt[i].at_ms  = 33u * (i + 1u);
		stream_rt[i].target = 2700 + (int32_t)(50u * (i + 1u));
	}
	servo_move_to(2700, &cfg, &r);
	if (r.outcome != SERVO_OK || r.peak_overshoot > 12
	    || sim_pos < 4442.0 || sim_pos > 4458.0) {
		fail("video 30fps stream: %s ms=%u pos=%.1f over=%d",
		     NAME[r.outcome], r.ms, sim_pos, (int)r.peak_overshoot);
	}

	/* 4. 60 fps streaming + mid-stream CDAF direction reversal */
	setup_helios_plant();
	sim_pos       = 3000.0;
	stream_rt_n   = 20u;
	stream_rt_idx = 0u;
	for (i = 0u; i < 12u; i++) {
		stream_rt[i].at_ms  = 16u * (i + 1u);
		stream_rt[i].target = 3040 + (int32_t)(40u * (i + 1u));
	}
	for (i = 0u; i < 8u; i++) {
		stream_rt[12u + i].at_ms  = 16u * (13u + i);
		stream_rt[12u + i].target = 3520 - (int32_t)(40u * (i + 1u));
	}
	servo_move_to(3040, &cfg, &r);
	if (r.outcome != SERVO_OK || r.peak_overshoot > 12
	    || sim_pos < 3192.0 || sim_pos > 3208.0) {
		fail("video 60fps rev: %s ms=%u pos=%.1f over=%d",
		     NAME[r.outcome], r.ms, sim_pos, (int)r.peak_overshoot);
	}

	/* 5. High-stiction / fast-coil limit-cycle regression (zf_trace_211.bin fit) */
	{
		static const int32_t STEP[] = { 15, 31, 60, 200, 1500 };
		for (i = 0u; i < sizeof(STEP) / sizeof(STEP[0]); i++) {
			setup_helios_plant();
			sim_breakaway              = 320;
			sim_kinetic                = 150;
			sim_kinetic_rev            = 150;
			sim_counts_per_ms_per_duty = 0.040;
			sim_accel_k                = 0.050;
			sim_pos                    = 2500.0;
			servo_move_to(2500 + STEP[i], &VIDEO_AF, &r);
			if (r.outcome != SERVO_OK || r.ms > 320u
			    || sim_pos < 2500.0 + STEP[i] - 18.0
			    || sim_pos > 2500.0 + STEP[i] + 18.0) {
				fail("ringing +%d: %s ms=%u pos=%.1f over=%d",
				     (int)STEP[i], NAME[r.outcome], r.ms,
				     sim_pos, (int)r.peak_overshoot);
			}
		}
	}
	printf("  video_af: post-lock silence + -705 + 30fps/60fps + anti-ring OK\n");
}

int main(void)
{
	printf("=== TZM-02 Host Servo Suite ===\n");
	check_arrival();
	check_safety_guards();
	check_video_af();
	printf("servo: %d failure(s)\n", failures);
	return failures ? 1 : 0;
}
