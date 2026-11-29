/* servo.h -- 5 ms continuous velocity + feedforward closed-loop servo. */
#ifndef SERVO_H
#define SERVO_H

#include <stdint.h>

enum servo_outcome {
	SERVO_OK = 0,
	SERVO_STALL,
	SERVO_TIMEOUT,
	SERVO_RUNAWAY,
	SERVO_WRONG_WAY,
	SERVO_ABORTED,
};

struct servo_cfg {
	uint16_t stop_ms;
	uint16_t stop_near_ms;
	int32_t  v_cruise;
	int32_t  v_min;
	uint16_t ff_div;
	uint16_t ff_offset;
	uint16_t tau_ms;
	int32_t  v_arrive;
	uint8_t  arrive_steps;
	uint16_t kp_div;
	uint16_t boost_up;
	uint16_t boost_down;
	uint16_t boost_max;
	uint16_t duty_floor;
	uint16_t duty_max;
	int16_t  tolerance;
	int16_t  settle_counts;
	uint8_t  ends_settle;
	int32_t  end_lo;
	int32_t  end_hi;
	int16_t  aim_ahead;
	int16_t  noise;
	uint16_t stall_ms;
	uint16_t timeout_ms;
	uint16_t total_ms;

	void    (*pump)(int32_t pos);
	uint8_t (*retarget)(int32_t *target);
	uint8_t (*abort)(void);
	int32_t  retarget_min;
	int16_t  lock_hyst;

	uint16_t reverse_brake_ms;
	int32_t  reverse_brake_above;
	uint8_t  end_release;
	uint8_t  dry;
};

#define SERVO_TRACE_N 24

struct servo_result {
	int32_t  start;
	int32_t  end;
	int32_t  peak_overshoot;
	uint16_t duty_first;
	uint16_t duty_peak;
	uint16_t ms;
	uint8_t  outcome;
	uint16_t trace[SERVO_TRACE_N];
	uint8_t  trace_n;
	uint16_t trace_ms;
	uint8_t  retargets;
	int32_t  target;
};

void servo_move_to(int32_t target, const struct servo_cfg *cfg,
                   struct servo_result *out);
void servo_move_rel(int32_t delta_counts, const struct servo_cfg *cfg,
                    struct servo_result *out);
void servo_reset_coast(void);

#endif
