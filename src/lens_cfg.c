/* lens_cfg.c -- multi-lens preset table with CfgAnchor binary patching support. */
#include "lens_cfg.h"
#include "cfg.h"
#include "zmount_packets.h"

_Static_assert(sizeof(struct lens_cfg) == 12 + 8 * 68, "lens_cfg ABI size");

static uint8_t  g_cur_idx;
static uint16_t g_cur_focal_mm10;

__attribute__((used, aligned(4)))
const volatile struct lens_cfg lens_cfg = {
	.magic       = LENS_CFG_MAGIC,
	.hw_version  = 2u,
	.default_idx = 0u,
	.lens = {
		{ 580u, 0x20u, "Helios-44 58mm f/2"   }, /* Slot 0: User primary Helios-44 */
		{ 500u, 0x14u, "Mount Adapter FTZ"    }, /* Slot 1: Stock fallback / 50mm f/1.4 */
		{ 350u, 0x20u, "M-Rokkor 35mm f/2"    }, /* Slot 2 */
		{ 280u, 0x28u, "Manual 28mm f/2.8"    }, /* Slot 3 */
		{ 400u, 0x18u, "Manual 40mm f/1.8"    }, /* Slot 4 */
		{ 750u, 0x20u, "Manual 75mm f/2"      }, /* Slot 5 */
		{ 850u, 0x20u, "Manual 85mm f/2"      }, /* Slot 6 */
		{1350u, 0x28u, "Manual 135mm f/2.8"   }, /* Slot 7 */
	},
};

static uint8_t first_valid_idx(void)
{
	uint8_t i;
	for (i = 0u; i < LENS_CFG_N; i++) {
		if (lens_cfg.lens[i].focal_mm10 != 0u) {
			return i;
		}
	}
	return 0u;
}

void lens_cfg_apply(uint8_t idx)
{
	uint16_t focal_mm10;
	uint16_t fstop_bcd;
	uint8_t  fidx;
	uint8_t  pupil;
	uint8_t  band = 0x06u;
	uint8_t  ap_code;
	uint8_t  i;

	if (idx >= LENS_CFG_N || lens_cfg.lens[idx].focal_mm10 == 0u) {
		idx = first_valid_idx();
	}

	g_cur_idx        = idx;
	focal_mm10       = lens_cfg.lens[idx].focal_mm10;
	fstop_bcd        = lens_cfg.lens[idx].fstop_bcd;
	g_cur_focal_mm10 = focal_mm10;

	fidx    = z_focal_to_index(focal_mm10);
	pupil   = z_focal_to_pupil_byte(focal_mm10, &band);
	/* Keep stock TZM-02 f/1.0..f/8.0 dial range ([0x1E]=0x00, [0x18]=0x48)
	 * so f/6.3, f/7.1, and f/8.0 shortcuts align across all lens presets. */
	ap_code = z_aperture_to_code(fstop_bcd);
	(void)ap_code;

	/* Populate CMD 0x2c EXIF/IBIS focal & pupil slots matching stock 0x51c4 / 0x8804. */
	z_pkt_2c_exif[0x15] = fidx;
	z_pkt_2c_exif[0x16] = 0x00u;
	z_pkt_2c_exif[0x18] = 0x48u;
	z_pkt_2c_exif[0x19] = fidx;
	z_pkt_2c_exif[0x1A] = fidx;
	z_pkt_2c_exif[0x1B] = 0x00u;
	z_pkt_2c_exif[0x1C] = 0x00u;
	z_pkt_2c_exif[0x1E] = 0x00u;
	z_pkt_2c_exif[0x22] = band;
	z_pkt_2c_exif[0x26] = pupil;
	z_pkt_2c_exif[0x28] = pupil;
	z_pkt_2c_exif[0x2F] = fidx;

	z_pkt_08_info[0x0A] = band;

	/* Populate CMD 0x1101 lens name (bytes 1..63, NUL terminated at 64). */
	for (i = 0u; i < LENS_CFG_NAME_LEN - 1u; i++) {
		char ch = lens_cfg.lens[idx].name[i];
		z_pkt_1101_name[1u + i] = (uint8_t)ch;
		if (ch == '\0') {
			i++;
			while (i < LENS_CFG_NAME_LEN - 1u) {
				z_pkt_1101_name[1u + i] = 0u;
				i++;
			}
			break;
		}
	}
	z_pkt_1101_name[64] = 0u;
}

void lens_cfg_boot(void)
{
	uint32_t idx = lens_cfg.default_idx;

	if (!cfg_read(CFG_TYPE_LENS, &idx) || idx >= LENS_CFG_N
	    || lens_cfg.lens[idx].focal_mm10 == 0u) {
		idx = lens_cfg.default_idx;
		if (idx >= LENS_CFG_N || lens_cfg.lens[idx].focal_mm10 == 0u) {
			idx = first_valid_idx();
		}
		cfg_write(CFG_TYPE_LENS, idx);
	}
	lens_cfg_apply((uint8_t)idx);
}

void lens_cfg_select(uint8_t idx)
{
	if (idx < LENS_CFG_N && lens_cfg.lens[idx].focal_mm10 != 0u) {
		lens_cfg_apply(idx);
		cfg_write(CFG_TYPE_LENS, (uint32_t)idx);
	}
}

void lens_cfg_cycle_next(void)
{
	uint8_t n;
	uint8_t next = g_cur_idx;

	for (n = 1u; n <= LENS_CFG_N; n++) {
		uint8_t cand = (uint8_t)((g_cur_idx + n) % LENS_CFG_N);
		if (lens_cfg.lens[cand].focal_mm10 != 0u) {
			next = cand;
			break;
		}
	}
	if (next != g_cur_idx) {
		lens_cfg_select(next);
	}
}

uint8_t lens_cfg_current(void)
{
	return g_cur_idx;
}

uint16_t lens_cfg_current_focal_mm10(void)
{
	return g_cur_focal_mm10;
}
