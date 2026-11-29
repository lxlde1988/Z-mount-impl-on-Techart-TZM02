/* hosttest/sam.h -- minimal SAMD21 register stand-in for native host tests. */
#ifndef HOST_SAM_H
#define HOST_SAM_H

#include <stdint.h>

struct host_port_pin {
	volatile uint8_t reg;
	struct {
		volatile uint8_t PMUXEN : 1;
		volatile uint8_t INEN   : 1;
		volatile uint8_t PULLEN : 1;
		volatile uint8_t res0   : 3;
		volatile uint8_t DRVSTR : 1;
		volatile uint8_t res1   : 1;
	} bit;
};

struct host_port_pmux {
	volatile uint8_t reg;
	struct {
		volatile uint8_t PMUXE : 4;
		volatile uint8_t PMUXO : 4;
	} bit;
};

struct host_port_group {
	struct { volatile uint32_t reg; } DIRSET;
	struct { volatile uint32_t reg; } DIRCLR;
	struct { volatile uint32_t reg; } OUTSET;
	struct { volatile uint32_t reg; } OUTCLR;
	struct { volatile uint32_t reg; } IN;
	struct host_port_pin  PINCFG[32];
	struct host_port_pmux PMUX[16];
};

struct host_port {
	struct host_port_group Group[1];
};

extern struct host_port host_port;

#define PORT       (&host_port)
#define PORT_IOBUS (&host_port)

#define PORT_PINCFG_PMUXEN 1u
#define PORT_PINCFG_INEN   2u
#define PORT_PMUX_PMUXE(x) ((x) & 0x0Fu)
#define PORT_PMUX_PMUXO(x) (((x) & 0x0Fu) << 4)
#define MUX_PA08E_TCC0_WO0 4u
#define MUX_PA18F_TCC0_WO2 5u
#define TCC_CTRLA_PRESCALER_DIV1_Val 0u
#define TCC_CTRLA_PRESCALER(x) ((x) << 8)

static inline uint32_t __get_PRIMASK(void) { return 0u; }
static inline void __disable_irq(void) {}
static inline void __set_PRIMASK(uint32_t f) { (void)f; }
static inline void __NOP(void) {}

#endif
