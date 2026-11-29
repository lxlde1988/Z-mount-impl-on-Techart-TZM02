#ifndef LENS_CFG_H
#define LENS_CFG_H

#include <stdint.h>

#define LENS_CFG_MAGIC    "CfgAnchor"
#define LENS_CFG_N        8u
#define LENS_CFG_NAME_LEN 64u

struct lens_cfg_entry {
	uint16_t focal_mm10; /* e.g. 580 for 58.0 mm; 0 = unused */
	uint16_t fstop_bcd;  /* e.g. 0x20 for f/2.0 (see z_aperture_to_code) */
	char     name[LENS_CFG_NAME_LEN];
};

struct lens_cfg {
	char                  magic[10];
	uint8_t               hw_version;
	uint8_t               default_idx;
	struct lens_cfg_entry lens[LENS_CFG_N];
};

extern const volatile struct lens_cfg lens_cfg;

void    lens_cfg_boot(void);
void    lens_cfg_apply(uint8_t idx);
void    lens_cfg_select(uint8_t idx);
uint8_t lens_cfg_current(void);
void    lens_cfg_cycle_next(void);
uint16_t lens_cfg_current_focal_mm10(void);

#endif
