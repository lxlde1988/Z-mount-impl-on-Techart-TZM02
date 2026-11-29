/* hosttest/sim_motor.c -- calibrated TZM-02 helicoid & encoder simulator. */
#include <stdint.h>
#include <stdlib.h>
#include "board.h"
#include "abs_encoder.h"
#include "motor.h"

struct host_port host_port;

double   sim_pos;
int      sim_stop_lo = -1000000;
int      sim_stop_hi = 1000000;
int      sim_breakaway   = 210;
int      sim_kinetic     = 150;
int      sim_kinetic_rev = 134;
int      sim_stick_lo, sim_stick_hi, sim_stick_extra;
double   sim_counts_per_ms_per_duty = 0.0399;
int      sim_encoder_stuck;
int      sim_noise = 2;
double   sim_encoder_gain = 1.0;

double   sim_coulomb     = 0.05;
double   sim_coast_decay = 0.964;
double   sim_brake_decay = 0.970;
double   sim_accel_k     = 0.0488;
int      sim_released;
double   sim_vel;

double   sim_pos_min, sim_pos_max;
uint32_t sim_clamp_lo_ms, sim_clamp_hi_ms;
unsigned sim_clamp_n;

static int16_t  sim_duty;
static uint16_t sim_zero;
static int32_t  sim_track_off;
static unsigned noise_state = 12345u;
uint32_t        host_millis;

void board_init_pins(void) {}
void motor_init(void) {}
void motor_attach_pins(void) { sim_released = 0; }
void motor_release(void) { sim_duty = 0; sim_released = 1; }
void motor_brake(void)   { sim_duty = 0; sim_released = 0; }
void motor_drive(int16_t d) { sim_duty = d; sim_released = 0; }
int16_t sim_duty_now(void) { return sim_duty; }

static void tick_1ms(void)
{
	int mag = sim_duty < 0 ? -sim_duty : sim_duty;
	int moving = (sim_vel > 0.05 || sim_vel < -0.05);
	int kin = (sim_duty < 0) ? sim_kinetic_rev : sim_kinetic;
	int thresh = moving ? kin : sim_breakaway;

	if (sim_stick_extra && sim_pos >= sim_stick_lo && sim_pos <= sim_stick_hi) {
		thresh += sim_stick_extra;
	}

	if (mag > thresh) {
		double v = (mag - kin) * sim_counts_per_ms_per_duty;
		if (sim_duty < 0) {
			v = -v;
		}
		sim_vel += (v - sim_vel) * sim_accel_k;
	} else {
		sim_vel *= sim_released ? sim_coast_decay : sim_brake_decay;
		if (sim_vel > sim_coulomb) {
			sim_vel -= sim_coulomb;
		} else if (sim_vel < -sim_coulomb) {
			sim_vel += sim_coulomb;
		} else {
			sim_vel = 0.0;
		}
	}

	sim_pos += sim_vel;
	if (sim_pos < sim_stop_lo) {
		sim_pos = sim_stop_lo;
		sim_clamp_lo_ms = host_millis;
		sim_clamp_n++;
	}
	if (sim_pos > sim_stop_hi) {
		sim_pos = sim_stop_hi;
		sim_clamp_hi_ms = host_millis;
		sim_clamp_n++;
	}
	if (sim_pos < sim_pos_min) {
		sim_pos_min = sim_pos;
	}
	if (sim_pos > sim_pos_max) {
		sim_pos_max = sim_pos;
	}
}

uint32_t millis(void)
{
	tick_1ms();
	return ++host_millis;
}

uint32_t micros(void)
{
	return host_millis * 1000u;
}

void delay_ms(uint32_t ms)
{
	while (ms--) {
		(void)millis();
	}
}

void delay_us(uint32_t us) { (void)us; }

static int enc_noise(void)
{
	if (!sim_noise) {
		return 0;
	}
	noise_state = noise_state * 1103515245u + 12345u;
	return (int)((noise_state >> 16) % (unsigned)(2 * sim_noise + 1)) - sim_noise;
}

void abs_encoder_init(void) { sim_zero = 0u; sim_track_off = 0; }

uint16_t abs_encoder_raw(void)
{
	return (uint16_t)((int32_t)sim_pos & ENC_COUNTS_MASK);
}

int32_t abs_encoder_delta(uint16_t to, uint16_t from)
{
	int32_t d = (int32_t)((to - from) & ENC_COUNTS_MASK);
	return d >= (ENC_COUNTS / 2) ? d - ENC_COUNTS : d;
}

void abs_encoder_set_zero(uint16_t enc_zero)
{
	sim_zero      = (uint16_t)(enc_zero & ENC_COUNTS_MASK);
	sim_track_off = (int32_t)sim_pos;
}

uint16_t abs_encoder_get_zero(void) { return sim_zero; }
void abs_encoder_track_sync(void)   { sim_track_off = (int32_t)sim_pos; }

int32_t abs_encoder_track(void)
{
	if (sim_encoder_stuck) {
		return enc_noise();
	}
	return (int32_t)(sim_pos * sim_encoder_gain) + enc_noise() - sim_track_off;
}

uint16_t abs_encoder_zpos(int32_t raw_pos)
{
	int32_t z = (raw_pos + 2) >> 2;
	if (z < 0) {
		return 0u;
	}
	if (z > 2500) {
		return 2500u;
	}
	return (uint16_t)z;
}

void sim_reset(void)
{
	sim_pos = 0.0;
	sim_duty = 0;
	host_millis = 0u;
	sim_vel = 0.0;
	sim_released = 0;
	sim_stop_lo = -1000000;
	sim_stop_hi = 1000000;
	sim_breakaway   = 210;
	sim_kinetic     = 150;
	sim_kinetic_rev = 134;
	sim_coast_decay = 0.964;
	sim_brake_decay = 0.970;
	sim_accel_k     = 0.0488;
	sim_coulomb     = 0.05;
	sim_stick_lo = sim_stick_hi = sim_stick_extra = 0;
	sim_encoder_stuck = 0;
	sim_encoder_gain  = 1.0;
	sim_noise         = 2;
	sim_zero          = 0u;
	sim_track_off     = 0;
	sim_pos_min = sim_pos_max = 0.0;
	sim_clamp_lo_ms = sim_clamp_hi_ms = 0u;
	sim_clamp_n = 0u;
	noise_state = 12345u;
}
