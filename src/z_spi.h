#ifndef Z_SPI_H
#define Z_SPI_H

#include <stdint.h>

void z_spi_init(void);

/* SERCOM0 Slave + DMAC command/response channel. */
void    z_spi0_xfer(const uint8_t *tx_data, uint8_t *rx_buf, uint16_t len);
uint8_t z_spi0_rx_ready(void);
void    z_spi0_rx_clear(void);

/* SERCOM1 Master 1 ms status channel (1.5 MHz, interrupt-driven). */
void    z_spi1_send(uint8_t *buf, uint16_t len);
uint8_t z_spi1_busy(void);
void    z_spi1_bus_idle(void);

uint8_t z_checksum(const uint8_t *buf, uint16_t len);

#ifndef TZM_NO_LOG
void z_spi_get_counters(uint32_t *dma_rx, uint32_t *dma_tx,
                        uint32_t *spi1_tx, uint16_t *dma_err);
#endif

#endif
