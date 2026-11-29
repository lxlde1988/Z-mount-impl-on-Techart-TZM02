#ifndef CFG_H
#define CFG_H
#include <stdint.h>

#define CFG_FOURCC(a, b, c, d) ((uint32_t)(a) | ((uint32_t)(b) << 8) \
                                | ((uint32_t)(c) << 16) | ((uint32_t)(d) << 24))

#define CFG_TYPE_LENS  CFG_FOURCC('L', 'E', 'N', 'S')
#define CFG_TYPE_HOME  CFG_FOURCC('H', 'O', 'M', 'E')
#define CFG_TYPE_FLAGS CFG_FOURCC('F', 'L', 'A', 'G')

#define CFG_FLAG_MF_PARK    (1u << 0)
#define CFG_FLAG_ALT_BANK   (1u << 1)
#define CFG_FLAG_CUSTOM_ID  (1u << 2)
#define CFG_FLAGS_DEFAULT   (CFG_FLAG_MF_PARK)

int  cfg_read(uint32_t type, uint32_t *value);
void cfg_write(uint32_t type, uint32_t value);
void cfg_clear(uint32_t type);

#endif
