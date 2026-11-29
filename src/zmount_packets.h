#ifndef ZMOUNT_PACKETS_H
#define ZMOUNT_PACKETS_H

#include <stdint.h>

uint8_t z_focal_to_index(uint16_t focal_mm10);
uint8_t z_aperture_to_code(uint16_t fstop_bcd);
uint8_t z_focal_to_pupil_byte(uint16_t focal_mm10, uint8_t *out_band);

extern const uint8_t  z_pkt_startup_8[8];
extern const uint8_t  z_pkt_00_ff[6];
extern const uint8_t  z_pkt_02[8];
extern const uint8_t  z_pkt_03_sub3[6];
extern const uint8_t  z_pkt_04_sub0[6];
extern const uint8_t  z_pkt_04_subff[10];
extern const uint8_t  z_pkt_04_def[8];
extern const uint8_t  z_pkt_07_flag0[14];
extern const uint8_t  z_pkt_07_flag1[14];
extern const uint8_t  z_pkt_08_move_lo[6];
extern const uint8_t  z_pkt_08_move_hi[6];
extern const uint8_t  z_pkt_0c[6];
extern const uint8_t  z_pkt_ff[4];
extern const uint8_t  z_pkt_01_common[6];
extern const uint8_t  z_pkt_01_sub54[6];
extern const uint8_t  z_pkt_01_d8[10];
extern const uint8_t  z_pkt_1001_a[24];
extern const uint8_t  z_pkt_1001_0d[28];
extern const uint8_t  z_pkt_1301_06[14];
extern const uint8_t  z_pkt_1501_init[6];
extern const uint8_t  z_pkt_2001[258];
extern const uint8_t  z_pkt_7001_40[12];
extern const uint8_t  z_pkt_7401[8];
extern const uint8_t  z_pkt_7601_0[12];
extern const uint8_t  z_pkt_7601_1[12];
extern const uint8_t  z_pkt_7601_2[12];
extern const uint8_t  z_pkt_7601_3[12];
extern const uint8_t  z_pkt_7e01_06[14];
extern const uint8_t  z_pkt_7e01_02[16];
extern const uint8_t  z_pkt_7e01_03[18];
extern const uint8_t  z_pkt_f301[8];

/* Mutable runtime packets modified by lens configuration / state / telemetry. */
extern uint8_t z_pkt_2c_exif[50];
extern uint8_t z_pkt_08_info[14];
extern uint8_t z_pkt_04_sub2[8];
extern uint8_t z_pkt_7601_4[12];
extern uint8_t z_pkt_1101_name[74];
extern uint8_t z_pkt_1601_chal[4];
extern uint8_t z_pkt_5101_poll[4];
extern uint8_t z_pkt_telem_1ms[42];

#endif
