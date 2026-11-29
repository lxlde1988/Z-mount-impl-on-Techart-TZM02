#ifndef DIAG_H
#define DIAG_H
#include <stdint.h>

#define DIAG_SLOT_SIZE   0x800u
#define DIAG_SLOTS       4u
#define DIAG_BASE        0x00016000u
#define DIAG_ROW_SIZE    256u
#define DIAG_ROWS        8u
#define DIAG_PAGE_SIZE   64u
#define DIAG_PAGES       (DIAG_ROWS * 4u)
#define DIAG_FORMAT      1u

#define DIAG_TALLY_BASE  (DIAG_BASE + DIAG_SLOTS * DIAG_SLOT_SIZE)
#define DIAG_TALLY_SLOTS 64u
#define DIAG_TALLY_STAMP 0x54000000u

#define DIAG_MARK_BOOT   0x01u
#define DIAG_MARK_SPI    0x02u
#define DIAG_MARK_FOCUS  0x03u
#define DIAG_MARK_HOME   0x04u
#define DIAG_MARK_OFF    0x05u
#define DIAG_MARK_ERR    0x0Eu

#ifndef DIAG_BUILD_ID
#define DIAG_BUILD_ID    0x00000001u
#endif

#ifdef TZM_NO_LOG
static inline uint32_t diag_boot_tally(uint32_t rcause) { (void)rcause; return 0u; }
static inline void diag_tally_mark(uint8_t code, uint8_t data) { (void)code; (void)data; }
static inline uint32_t diag_begin(uint32_t boot_index) { (void)boot_index; return 0u; }
static inline void diag_page(uint32_t page, const uint32_t *w, uint32_t words)
{
	(void)page; (void)w; (void)words;
}
static inline uint32_t diag_slot_base(void) { return 0u; }
static inline uint32_t diag_page_capacity(void) { return 0u; }
#else
uint32_t diag_boot_tally(uint32_t rcause);
void     diag_tally_mark(uint8_t code, uint8_t data);
uint32_t diag_begin(uint32_t boot_index);
void     diag_page(uint32_t page, const uint32_t *w, uint32_t words);
uint32_t diag_slot_base(void);
uint32_t diag_page_capacity(void);
#endif

#endif
