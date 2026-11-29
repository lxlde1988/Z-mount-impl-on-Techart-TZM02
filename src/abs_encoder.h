#ifndef ABS_ENCODER_H
#define ABS_ENCODER_H
#include <stdint.h>

void     abs_encoder_init(void);
uint16_t abs_encoder_raw(void);
int32_t  abs_encoder_delta(uint16_t to, uint16_t from);
void     abs_encoder_set_zero(uint16_t enc_zero);
uint16_t abs_encoder_get_zero(void);
void     abs_encoder_track_sync(void);
int32_t  abs_encoder_track(void);
uint16_t abs_encoder_zpos(int32_t raw_pos);

#endif
