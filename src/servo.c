/* servo.c -- 5 ms continuous velocity + feedforward closed-loop focus servo. */
#include "board.h"
#include "delay.h"
#include "abs_encoder.h"
#include "motor.h"
#include "servo.h"

#define RUNAWAY_MARGIN    600
#define WRONG_WAY_MARGIN  120
#define SERVO_COAST_MS    50u
#define SERVO_TRACE_MS    8u
#define SERVO_STEP_MS     5u
#define SERVO_KNEE_COUNTS 180

static int32_t  s_v_exit;
static uint32_t s_t_exit;
static uint8_t  s_exit_valid;

static int32_t clamp32(int32_t v, int32_t lo, int32_t hi)
{
	return v < lo ? lo : (v > hi ? hi : v);
}

static int32_t servo_profile_v(const struct servo_cfg *cfg, int32_t err)
{
	int32_t ae = err < 0 ? -err : err;
	int32_t vt;

	if (ae <= cfg->tolerance) {
		return 0;
	}
	if (cfg->stop_near_ms) {
		int32_t v_knee = (SERVO_KNEE_COUNTS * 1000) / (int32_t)cfg->stop_near_ms;
		if (ae <= SERVO_KNEE_COUNTS) {
			vt = (ae * 1000) / (int32_t)cfg->stop_near_ms;
			if (cfg->v_min && vt < cfg->v_min) {
				vt = (ae > (int32_t)cfg->tolerance * 3)
				     ? cfg->v_min : (cfg->v_min / 2);
			}
		} else {
			vt = v_knee + ((ae - SERVO_KNEE_COUNTS) * 1000) / (int32_t)cfg->stop_ms;
			if (vt > cfg->v_cruise) {
				vt = cfg->v_cruise;
			}
		}
		return (err > 0) ? vt : -vt;
	}

	vt = clamp32((err * 1000) / (int32_t)cfg->stop_ms, -cfg->v_cruise, cfg->v_cruise);
	if (cfg->v_min) {
		if (vt > 0 && vt < cfg->v_min) {
			vt = cfg->v_min;
		} else if (vt < 0 && vt > -cfg->v_min) {
			vt = -cfg->v_min;
		}
	}
	return vt;
}

static int servo_settled(const struct servo_cfg *cfg, int32_t err, int32_t v_meas)
{
	int32_t spd = v_meas < 0 ? -v_meas : v_meas;
	return err <= cfg->tolerance && err >= -cfg->tolerance
	       && (!cfg->v_arrive || spd <= cfg->v_arrive);
}

void servo_reset_coast(void)
{
	s_v_exit     = 0;
	s_t_exit     = 0u;
	s_exit_valid = 0u;
}

void servo_move_to(int32_t target, const struct servo_cfg *cfg,
                   struct servo_result *out)
{
	int32_t  start       = abs_encoder_track();
	int32_t  delta;
	int32_t  aim;
	uint32_t t0          = millis();
	uint32_t t_last_move = t0;
	int32_t  last        = start;

	int32_t  leg_start   = start;
	int16_t  leg_sign;
	uint32_t t_leg       = t0;
	uint8_t  n_retarget  = 0u;

	uint32_t t_ctl       = t0;
	int32_t  pos_ctl     = start;
	int32_t  v_meas      = 0;
	int32_t  v_prev      = 0;
	int32_t  duty        = 0;
	int32_t  boost       = 0;
	uint8_t  n_still     = 0u;
	uint8_t  first_ctl   = (uint8_t)(cfg->stop_near_ms != 0u || cfg->v_min != 0);

	uint32_t t_hold      = 0u;
	int      holding     = 0;
	int      rebase      = 0;
	uint32_t t_rebase    = 0u;

#ifndef TZM_NO_LOG
	uint32_t t_trace     = t0;
#endif
	uint16_t duty_first  = 0u;

	if (cfg->end_lo < cfg->end_hi) {
		target = clamp32(target, cfg->end_lo, cfg->end_hi);
	}
	delta    = target - start;
	leg_sign = (delta >= 0) ? 1 : -1;

	out->retargets      = 0u;
	out->target         = target;
	out->start          = start;
	out->end            = start;
	out->peak_overshoot = 0;
	out->duty_peak      = 0u;
	out->duty_first     = 0u;
	out->outcome        = SERVO_TIMEOUT;
	out->trace_n        = 0u;
	out->trace_ms       = SERVO_TRACE_MS;

	aim = target + (int32_t)leg_sign * cfg->aim_ahead;

	if (!cfg->dry) {
		motor_attach_pins();
	}

	if (s_exit_valid
	    && (uint32_t)(t0 - s_t_exit) < SERVO_COAST_MS
	    && ((leg_sign > 0 && s_v_exit < 0)
	        || (leg_sign < 0 && s_v_exit > 0))) {
		rebase   = 1;
		t_rebase = t0;
		if (cfg->reverse_brake_ms
		    && ((leg_sign > 0 && s_v_exit < -cfg->reverse_brake_above)
		        || (leg_sign < 0 && s_v_exit > cfg->reverse_brake_above))) {
			v_meas  = s_v_exit;
			holding = 1;
			t_hold  = t0;
			if (!cfg->dry) {
				motor_drive(0);
				motor_brake();
			}
		}
	}

	for (;;) {
		int32_t  pos = abs_encoder_track();
		uint32_t now = millis();

#ifndef TZM_NO_LOG
		if (out->trace_n < SERVO_TRACE_N
		    && (out->trace_n == 0u
		        || (uint32_t)(now - t_trace) >= SERVO_TRACE_MS)) {
			t_trace = now;
			out->trace[out->trace_n++] = abs_encoder_raw();
		}
#endif

		if (pos > last + cfg->noise || pos < last - cfg->noise) {
			if (!duty_first && duty) {
				duty_first = (uint16_t)(duty < 0 ? -duty : duty);
			}
			last        = pos;
			t_last_move = now;
		}

		{
			int32_t past = (leg_sign > 0) ? (pos - target) : (target - pos);
			if (past > out->peak_overshoot) {
				out->peak_overshoot = past;
			}
		}

		if (cfg->retarget && !holding) {
			int32_t nt = target;
			if (cfg->retarget(&nt)) {
				int32_t change;
				if (cfg->end_lo < cfg->end_hi) {
					nt = clamp32(nt, cfg->end_lo, cfg->end_hi);
				}
				change = nt - target;
				if (change < 0) {
					change = -change;
				}
				int32_t cur_err = aim - pos;
				if (cur_err < 0) {
					cur_err = -cur_err;
				}
				if (change != 0
				    && !(cfg->lock_hyst && cur_err <= cfg->tolerance
				         && change <= (int32_t)cfg->lock_hyst)) {
					int16_t ns = (nt >= pos) ? 1 : -1;
					if (change <= cfg->retarget_min && ns == leg_sign) {
						target      = nt;
						out->target = target;
						aim         = target + (int32_t)leg_sign * cfg->aim_ahead;
					} else {
						int reversed = (ns != leg_sign);

						target = nt;
						if (n_retarget < 255u) {
							n_retarget++;
						}
						out->retargets = n_retarget;
						out->target    = target;

						if (reversed) {
							rebase   = 1;
							t_rebase = now;
							boost    = 0;
						} else if (v_meas > cfg->v_arrive
						           || v_meas < -cfg->v_arrive) {
							boost = 0;
						}
						leg_start   = pos;
						leg_sign    = ns;
						aim         = target + (int32_t)ns * cfg->aim_ahead;
						t_leg       = now;
						t_last_move = now;

						if (reversed
						    && (v_meas > cfg->reverse_brake_above
						        || v_meas < -cfg->reverse_brake_above)
						    && cfg->reverse_brake_ms) {
							holding = 1;
							t_hold  = now;
							if (!cfg->dry) {
								motor_drive(0);
								motor_brake();
							}
						}
					}
					v_prev = servo_profile_v(cfg, aim - pos);
				}
			}
		}

		if (holding) {
			t_last_move = now;
			if ((uint32_t)(now - t_ctl) >= SERVO_STEP_MS) {
				int32_t dt = (int32_t)(now - t_ctl);
				v_meas  = (pos - pos_ctl) * 1000 / dt;
				t_ctl   = now;
				pos_ctl = pos;
			}
			if ((v_meas <= cfg->reverse_brake_above
			     && v_meas >= -cfg->reverse_brake_above)
			    || (uint32_t)(now - t_hold) >= cfg->reverse_brake_ms) {
				holding = 0;
				t_ctl   = now;
				pos_ctl = pos;
			}
		}

		if (rebase) {
			int32_t moved = (leg_sign > 0) ? (pos - leg_start) : (leg_start - pos);
			if (moved > cfg->noise || (uint32_t)(now - t_rebase) >= cfg->stall_ms) {
				rebase = 0;
			} else {
				leg_start = pos;
			}
		}

		if (cfg->ends_settle
		    && ((target >= cfg->end_hi && pos >= target)
		        || (target <= cfg->end_lo && pos <= target))) {
			out->outcome = SERVO_OK;
			break;
		}

		if (cfg->abort && cfg->abort()) {
			out->outcome = SERVO_ABORTED;
			break;
		}

		if (servo_settled(cfg, aim - pos, v_meas)) {
			if (n_still >= cfg->arrive_steps) {
				out->outcome = SERVO_OK;
				break;
			}
		} else {
			n_still = 0u;
		}

		if ((leg_sign > 0 && pos > target + RUNAWAY_MARGIN)
		    || (leg_sign < 0 && pos < target - RUNAWAY_MARGIN)) {
			out->outcome = SERVO_RUNAWAY;
			break;
		}

		if (!rebase
		    && ((leg_sign > 0 && pos < leg_start - WRONG_WAY_MARGIN)
		        || (leg_sign < 0 && pos > leg_start + WRONG_WAY_MARGIN))) {
			out->outcome = SERVO_WRONG_WAY;
			break;
		}

		if ((uint32_t)(now - t_leg) >= cfg->timeout_ms) {
			out->outcome = SERVO_TIMEOUT;
			break;
		}
		if (cfg->total_ms && (uint32_t)(now - t0) >= cfg->total_ms) {
			out->outcome = SERVO_TIMEOUT;
			break;
		}

		if ((uint32_t)(now - t_last_move) >= cfg->stall_ms) {
			int32_t err = target - pos;
			if (err < 0) {
				err = -err;
			}
			out->outcome = (cfg->settle_counts && err <= cfg->settle_counts)
			               ? SERVO_OK : SERVO_STALL;
			break;
		}

		if (!holding && (first_ctl || (uint32_t)(now - t_ctl) >= SERVO_STEP_MS)) {
			uint8_t step0 = first_ctl;
			int32_t dt = step0 ? (int32_t)SERVO_STEP_MS : (int32_t)(now - t_ctl);
			int32_t err = aim - pos;
			int32_t prev_duty = duty;
			int32_t v_target, v_ff, ev, mag, want, speed;
			int     same_way;

			first_ctl = 0u;
			v_meas    = step0 ? 0 : ((pos - pos_ctl) * 1000 / dt);
			v_target  = servo_profile_v(cfg, err);
			if (step0) {
				v_prev = v_target;
			}
			ev     = v_target - v_meas;
			v_ff   = v_target + (int32_t)cfg->tau_ms * (v_target - v_prev) / dt;
			v_prev = v_target;

			want     = v_target < 0 ? -v_target : v_target;
			speed    = v_meas < 0 ? -v_meas : v_meas;
			same_way = (v_target > 0 && v_meas >= 0)
			           || (v_target < 0 && v_meas <= 0);
			if (want == 0) {
				boost = 0;
			} else if (same_way && speed > want + 300) {
				boost = 0;
			} else if (!step0 && prev_duty != 0 && speed * 2 < want) {
				boost += cfg->boost_up;
				if (boost > (int32_t)cfg->boost_max) {
					boost = cfg->boost_max;
				}
			} else if (boost > 0) {
				boost -= cfg->boost_down;
				if (boost < 0) {
					boost = 0;
				}
			}

			duty = v_ff / (int32_t)cfg->ff_div + ev / (int32_t)cfg->kp_div;
			if (v_target > 0 && duty >= 0) {
				duty += (int32_t)cfg->ff_offset + boost;
			} else if (v_target < 0 && duty <= 0) {
				duty -= (int32_t)cfg->ff_offset + boost;
			}

			duty = clamp32(duty, -(int32_t)cfg->duty_max, (int32_t)cfg->duty_max);
			mag  = duty < 0 ? -duty : duty;

			if (mag < (int32_t)cfg->duty_floor) {
				int32_t speed = v_meas < 0 ? -v_meas : v_meas;
				if (((v_target > 0 && err > cfg->tolerance)
				     || (v_target < 0 && err < -cfg->tolerance))
				    && speed < want) {
					duty = (v_target > 0)
					       ? (int32_t)cfg->duty_floor
					       : -(int32_t)cfg->duty_floor;
					mag  = cfg->duty_floor;
				} else {
					duty = 0;
					mag  = 0;
				}
			}
			if (mag > (int32_t)out->duty_peak) {
				out->duty_peak = (uint16_t)mag;
			}

			if (!cfg->dry) {
				motor_drive((int16_t)duty);
			}
			if (servo_settled(cfg, aim - pos, v_meas)) {
				if (n_still < 255u) {
					n_still++;
				}
			} else {
				n_still = 0u;
			}

			t_ctl   = now;
			pos_ctl = pos;
		}

		if (cfg->pump) {
			cfg->pump(pos);
		}
	}

	if (!cfg->dry) {
		motor_drive(0);
		if (cfg->end_release) {
			motor_release();
		} else {
			motor_brake();
		}
	}

	s_v_exit     = v_meas;
	s_t_exit     = millis();
	s_exit_valid = 1u;

	out->end = abs_encoder_track();
	{
		int32_t past = (leg_sign > 0) ? (out->end - target) : (target - out->end);
		if (past > out->peak_overshoot) {
			out->peak_overshoot = past;
		}
	}

	if (cfg->pump) {
		cfg->pump(out->end);
	}
	out->duty_first = duty_first;
	out->ms         = (uint16_t)(millis() - t0);
}

void servo_move_rel(int32_t delta_counts, const struct servo_cfg *cfg,
                    struct servo_result *out)
{
	servo_move_to(abs_encoder_track() + delta_counts, cfg, out);
}
