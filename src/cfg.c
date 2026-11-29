/* cfg.c -- redundant dual-word Flash configuration records at NVM_CFG_BASE. */
#include "board.h"
#include "cfg.h"
#include "nvm.h"

static uint32_t cfg_addr(uint32_t type)
{
	switch (type) {
	case CFG_TYPE_LENS:
		return NVM_CFG_BASE + 0u * NVM_ROW_SIZE;
	case CFG_TYPE_HOME:
		return NVM_CFG_BASE + 1u * NVM_ROW_SIZE;
	case CFG_TYPE_FLAGS:
		return NVM_CFG_BASE + 2u * NVM_ROW_SIZE;
	default:
		return 0u;
	}
}

int cfg_read(uint32_t type, uint32_t *value)
{
	uint32_t addr = cfg_addr(type);
	const volatile uint32_t *r = (const volatile uint32_t *)addr;

	if (addr == 0u || r[0] != type || r[1] != r[2]) {
		return 0;
	}
	*value = r[1];
	return 1;
}

void cfg_clear(uint32_t type)
{
	uint32_t addr = cfg_addr(type);
	uint32_t old;
	uint32_t zero = 0u;

	if (addr != 0u && cfg_read(type, &old)) {
		nvm_cfg_write(addr, &zero, 1u);
	}
}

void cfg_write(uint32_t type, uint32_t value)
{
	uint32_t addr = cfg_addr(type);
	uint32_t old;
	uint32_t w[3];

	if (addr == 0u || (cfg_read(type, &old) && old == value)) {
		return;
	}
	w[0] = type;
	w[1] = value;
	w[2] = value;
	nvm_cfg_erase_row(addr);
	nvm_cfg_write(addr, w, 3u);
}
