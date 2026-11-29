#ifndef MOTOR_H
#define MOTOR_H
#include <stdint.h>

#define MOTOR_DUTY_MAX ((int16_t)(MOTOR_PWM_PERIOD / 2u))

void motor_init(void);
void motor_attach_pins(void);
void motor_drive(int16_t duty);
void motor_brake(void);
void motor_release(void);

#endif
