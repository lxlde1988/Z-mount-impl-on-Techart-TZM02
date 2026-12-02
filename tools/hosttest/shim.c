/* hosttest/shim.c -- observable SPI, time, Flash cfg, and encoder stubs for Z-mount tests. */
#include <stdint.h>
#include <string.h>
#include "board.h"
#include "abs_encoder.h"
#include "cfg.h"
#include "z_spi.h"

struct host_port host_port;

#define MAX_FRAMES 256

uint8_t  host_spi0_tx[MAX_FRAMES][264];
uint16_t host_spi0_len[MAX_FRAMES];
int      host_spi0_n;
uint8_t *host_spi0_rx_ptr;
uint16_t host_spi0_rx_len;
uint8_t  host_spi0_ready;

uint8_t  host_spi1_tx[MAX_FRAMES][64];
uint16_t host_spi1_len[MAX_FRAMES];
int      host_spi1_n;
uint8_t  host_spi1_idle_called;

uint32_t host_us;
int32_t  host_track_pos = 128;

#define CFG_SLOTS 16
static struct { uint32_t k; uint32_t v; } host_cfg[CFG_SLOTS];
static int host_cfg_n;

void host_reset_all(void)
{
	memset(&host_port, 0, sizeof(host_port));
	host_spi0_n           = 0;
	host_spi0_rx_ptr      = 0;
	host_spi0_rx_len      = 0;
	host_spi0_ready       = 0;
	host_spi1_n           = 0;
	host_spi1_idle_called = 0;
	host_us               = 0u;
	host_track_pos        = 128;
	host_cfg_n            = 0;
}

uint32_t micros(void) { return host_us; }
uint32_t millis(void) { return host_us / 1000u; }
void delay_ms(uint32_t ms) { host_us += ms * 1000u; }
void delay_us(uint32_t us) { host_us += us; }

void board_init_pins(void) {}

uint8_t z_checksum(const uint8_t *buf, uint16_t len)
{
	uint8_t  sum = 0u;
	uint16_t i;
	for (i = 0u; i + 1u < len; i++) {
		sum = (uint8_t)(sum + buf[i]);
	}
	return (uint8_t)(0u - sum);
}

void z_spi_init(void) {}

void z_spi0_xfer(const uint8_t *tx_data, uint8_t *rx_buf, uint16_t len)
{
	uint16_t i;
	if (len == 0u || len > 264u) {
		return;
	}
	host_spi0_rx_ptr = rx_buf;
	host_spi0_rx_len = len;
	if (host_spi0_n < MAX_FRAMES) {
		for (i = 0u; i + 1u < len; i++) {
			host_spi0_tx[host_spi0_n][i] = tx_data ? tx_data[i] : 0u;
		}
		host_spi0_tx[host_spi0_n][len - 1u] =
		        z_checksum(host_spi0_tx[host_spi0_n], len);
		host_spi0_len[host_spi0_n] = len;
		host_spi0_n++;
	}
}

uint8_t z_spi0_rx_ready(void) { return host_spi0_ready; }
void    z_spi0_rx_clear(void) { host_spi0_ready = 0u; }

void host_inject_spi0_cmd(const uint8_t *cmd, uint16_t len)
{
	if (!host_spi0_rx_ptr || len > 264u) {
		return;
	}
	memset(host_spi0_rx_ptr, 0, len);
	memcpy(host_spi0_rx_ptr, cmd, len);
	host_spi0_ready = 1u;
}

void z_spi1_send(uint8_t *buf, uint16_t len)
{
	if (len < 2u || len > 64u) {
		return;
	}
	buf[1]       = (uint8_t)(buf[1] + 1u);
	buf[len - 1] = z_checksum(buf, len);
	if (host_spi1_n < MAX_FRAMES) {
		memcpy(host_spi1_tx[host_spi1_n], buf, len);
		host_spi1_len[host_spi1_n] = len;
		host_spi1_n++;
	}
}

uint8_t z_spi1_busy(void) { return 0u; }
void    z_spi1_bus_idle(void) { host_spi1_idle_called++; }

int32_t  abs_encoder_track(void) { return host_track_pos; }
uint16_t abs_encoder_raw(void)   { return (uint16_t)(host_track_pos & ENC_COUNTS_MASK); }
uint16_t abs_encoder_zpos(int32_t raw_pos)
{
	int32_t z = (raw_pos + 2) >> 2;
	if (z < 0) {
		return 0u;
	}
	if (z > 2500) {
		return 2500u;
	}
	return (uint16_t)z;
}

int cfg_read(uint32_t type, uint32_t *value)
{
	int i;
	for (i = host_cfg_n - 1; i >= 0; i--) {
		if (host_cfg[i].k == type) {
			if (value) {
				*value = host_cfg[i].v;
			}
			return 1;
		}
	}
	return 0;
}

void cfg_write(uint32_t type, uint32_t value)
{
	if (host_cfg_n < CFG_SLOTS) {
		host_cfg[host_cfg_n].k = type;
		host_cfg[host_cfg_n].v = value;
		host_cfg_n++;
	}
}

void cfg_clear(uint32_t type) { (void)type; }
