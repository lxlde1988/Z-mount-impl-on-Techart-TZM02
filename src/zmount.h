#ifndef ZMOUNT_H
#define ZMOUNT_H

#include <stdint.h>

#define Z_STATE_IDLE     0x04u
#define Z_STATE_HANDSH   0x0Eu
#define Z_STATE_AF       0x10u
#define Z_STATE_MF       0x12u

struct zmount_diag_info {
	uint32_t rx_count;
	uint32_t move_count;
	uint32_t last_cmd;
	uint8_t  state;
	uint8_t  aperture_av;
};

struct zmount_hw_snap;

void    zmount_init(void);
void    zmount_poll(int32_t raw_pos);

uint8_t zmount_state(void);
uint8_t zmount_is_af(void);
uint8_t zmount_is_mf(void);
uint8_t zmount_is_macro(void);
uint8_t zmount_shutdown_pending(void);

uint8_t zmount_take_target(int32_t *out_target_raw);
uint8_t zmount_peek_target(int32_t *out_target_raw);
uint8_t zmount_take_home_req(void);
void    zmount_set_locked(uint8_t locked);

void    zmount_get_diag(struct zmount_diag_info *out);

#ifndef TZM_NO_LOG
void    zmount_get_hw_snap(struct zmount_hw_snap *out);
void    zmount_dbg_flush(uint32_t page_base, uint32_t max_pages, uint8_t allow_partial);
#endif

/* Host test / internal inspection helper. */
void    zmount_process_rx(const uint8_t *rx_buf);
const uint8_t *zmount_last_tx(uint16_t *out_len);

#endif
