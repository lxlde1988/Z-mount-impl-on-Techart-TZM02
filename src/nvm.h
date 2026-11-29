#ifndef NVM_H
#define NVM_H
#include <stdint.h>

#ifndef TZM_NO_LOG
void nvm_log_erase_row(uint32_t addr);
void nvm_log_write(uint32_t addr, const uint32_t *words, uint32_t count);
#endif

void nvm_cfg_erase_row(uint32_t addr);
void nvm_cfg_write(uint32_t addr, const uint32_t *words, uint32_t count);

#endif
