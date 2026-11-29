/* diag.c -- Flash diagnostic ring and boot tally at 0x16000 (debug builds). */
#include "board.h"
#include "diag.h"
#include "nvm.h"

#define NOINIT_MAGIC_ADDR 0x20003FF0u
#define NOINIT_COUNT_ADDR 0x20003FF4u
#define NOINIT_MAGIC      0x424F4F54u

static uint32_t g_slot_base = DIAG_BASE;
static uint8_t  g_tally_boot;
static uint8_t  g_row_erased_mask;

static void ensure_row_erased(uint32_t row)
{
	uint32_t row_addr;
	volatile const uint32_t *p;
	uint32_t i;

	if (row >= DIAG_ROWS || (g_row_erased_mask & (1u << row))) {
		return;
	}
	row_addr = g_slot_base + row * DIAG_ROW_SIZE;
	p = (volatile const uint32_t *)row_addr;
	for (i = 0u; i < DIAG_ROW_SIZE / 4u; i++) {
		if (p[i] != 0xFFFFFFFFu) {
			nvm_log_erase_row(row_addr);
			break;
		}
	}
	g_row_erased_mask |= (uint8_t)(1u << row);
}

static void tally_write(uint32_t slot, uint32_t value)
{
	nvm_log_write(DIAG_TALLY_BASE + slot * 4u, &value, 1u);
}

uint32_t diag_page_capacity(void)
{
	return DIAG_PAGES;
}

uint32_t diag_slot_base(void)
{
	return g_slot_base;
}

void diag_tally_mark(uint8_t code, uint8_t data)
{
	volatile uint32_t *slots = (volatile uint32_t *)DIAG_TALLY_BASE;
	uint32_t k;

	for (k = 1u; k < DIAG_TALLY_SLOTS; k++) {
		if (slots[k] == 0xFFFFFFFFu) {
			break;
		}
	}
	if (k == DIAG_TALLY_SLOTS) {
		return;
	}
	tally_write(k, ((uint32_t)code << 24) | ((uint32_t)g_tally_boot << 8) | data);
}

uint32_t diag_boot_tally(uint32_t rcause)
{
	volatile uint32_t *slots = (volatile uint32_t *)DIAG_TALLY_BASE;
	uint32_t stamp = DIAG_TALLY_STAMP | (DIAG_BUILD_ID & 0x00FFFFFFu);
	uint32_t k, boots = 0u;

	if (slots[0] != stamp) {
		nvm_log_erase_row(DIAG_TALLY_BASE);
		tally_write(0u, stamp);
	}

	for (k = 1u; k < DIAG_TALLY_SLOTS; k++) {
		if (slots[k] == 0xFFFFFFFFu) {
			break;
		}
		if ((slots[k] >> 24) == DIAG_MARK_BOOT) {
			boots++;
		}
	}
	if (k == DIAG_TALLY_SLOTS) {
		nvm_log_erase_row(DIAG_TALLY_BASE);
		tally_write(0u, stamp);
		boots = 0u;
	}

	g_tally_boot = (uint8_t)boots;
	diag_tally_mark(DIAG_MARK_BOOT, (uint8_t)rcause);
	return boots;
}

uint32_t diag_begin(uint32_t boot_index)
{
	volatile uint32_t *magic = (volatile uint32_t *)NOINIT_MAGIC_ADDR;
	volatile uint32_t *count = (volatile uint32_t *)NOINIT_COUNT_ADDR;
	uint32_t n;

	n = (*magic == NOINIT_MAGIC) ? (*count + 1u) : 1u;
	*magic = NOINIT_MAGIC;
	*count = n;

	g_slot_base = DIAG_BASE + (boot_index % DIAG_SLOTS) * DIAG_SLOT_SIZE;
	g_row_erased_mask = 0u;
	/* Only check/erase row 0 at boot so SPI bring-up stays within ~8 ms. */
	ensure_row_erased(0u);
	return n;
}

void diag_page(uint32_t page, const uint32_t *w, uint32_t words)
{
	if (page >= DIAG_PAGES || words == 0u || words > (DIAG_PAGE_SIZE / 4u)) {
		return;
	}
	ensure_row_erased(page / 4u);
	nvm_log_write(g_slot_base + page * DIAG_PAGE_SIZE, w, words);
}
