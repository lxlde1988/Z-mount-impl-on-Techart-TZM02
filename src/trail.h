#ifndef TRAIL_H
#define TRAIL_H
#include <stdint.h>

#define Z_DIAG_MAGIC   0x545A4D32u /* "TZM2" */
#define Z_DIAG_FORMAT  1u

#define TAG_BOOT       0x424F4F54u /* "BOOT" */
#define TAG_ZDAT       0x5A444154u /* "ZDAT" */
#define TAG_ZLOG       0x5A4C4F47u /* "ZLOG" */
#define TAG_FOCS       0x464F4353u /* "FOCS" */

struct servo_result;
struct zmount_trace_ev {
	uint16_t ms;
	uint8_t  state;
	uint8_t  tx_len;
	uint32_t rx0;
	uint32_t rx1;
	uint32_t tx0;
};

struct zmount_hw_snap {
	uint32_t rx_count;
	uint32_t move_count;
	uint32_t last_cmd;
	uint32_t spi0_ctrlb;
	uint32_t port_in;
	uint32_t dma_rx_cnt;
	uint32_t dma_tx_cnt;
	uint32_t spi1_cnt;
	uint32_t unmatched_cmd;
	uint16_t unmatched_cnt;
	uint16_t dma_err_cnt;
	uint8_t  state;
	uint8_t  aperture_av;
	uint8_t  sercom0_intflag;
	uint8_t  sercom0_status;
};

#ifdef TZM_NO_LOG
static inline void trail_set_boot(uint32_t noinit_boot, uint32_t flash_boot)
{
	(void)noinit_boot; (void)flash_boot;
}
static inline void trail_boot(uint32_t page, uint16_t enc_zero, uint16_t raw_boot,
                              uint16_t focal_mm10, uint8_t lens_idx)
{
	(void)page; (void)enc_zero; (void)raw_boot; (void)focal_mm10; (void)lens_idx;
}
static inline void trail_focus(uint32_t page, const struct servo_result *r)
{
	(void)page; (void)r;
}
static inline void trail_zdat(uint32_t page, const struct zmount_hw_snap *s)
{
	(void)page; (void)s;
}
static inline void trail_zlog(uint32_t page, uint8_t seq_base, uint8_t count,
                              const struct zmount_trace_ev *ev)
{
	(void)page; (void)seq_base; (void)count; (void)ev;
}
#else
void trail_set_boot(uint32_t noinit_boot, uint32_t flash_boot);
void trail_boot(uint32_t page, uint16_t enc_zero, uint16_t raw_boot,
                uint16_t focal_mm10, uint8_t lens_idx);
void trail_focus(uint32_t page, const struct servo_result *r);
void trail_zdat(uint32_t page, const struct zmount_hw_snap *s);
void trail_zlog(uint32_t page, uint8_t seq_base, uint8_t count,
                const struct zmount_trace_ev *ev);
#endif

#endif
