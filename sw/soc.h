/*==============================================================================
 * File        : soc.h
 * Project     : PID-UAV-SoC
 * Description : MMIO register addresses (matches rtl/soc_top.v memory map).
 *============================================================================*/
#ifndef SOC_H
#define SOC_H

#include <stdint.h>

#define REG32(addr)        (*(volatile uint32_t *)(addr))

/* Memory regions */
#define IMEM_BASE          0x00000000u
#define DMEM_BASE          0x00010000u
#define PID_BASE           0x00020000u
#define IO_BASE            0x00020100u

/* UART */
#define UART_TXDATA        REG32(IO_BASE + 0x00)
#define UART_RXDATA        REG32(IO_BASE + 0x04)
#define UART_STATUS        REG32(IO_BASE + 0x08)
#define UART_BAUDDIV       REG32(IO_BASE + 0x0C)
#define UART_TX_READY      (1u << 0)
#define UART_TX_BUSY       (1u << 1)
#define UART_RX_VALID      (1u << 2)
#define UART_RX_OVERRUN    (1u << 3)
#define UART_RX_FRAME      (1u << 4)

/* GPIO */
#define GPIO_OUT           REG32(IO_BASE + 0x40)
#define GPIO_IN            REG32(IO_BASE + 0x44)

/* Cycle counter (read LO first: it snapshots HI) */
#define CYC_LO             REG32(IO_BASE + 0x50)
#define CYC_HI             REG32(IO_BASE + 0x54)

/* PID engine window (register layout defined by rtl/pid) */
#define PID_REG(off)       REG32(PID_BASE + (off))

static inline void uart_putc(char c)
{
    while (!(UART_STATUS & UART_TX_READY)) { }
    UART_TXDATA = (uint32_t)(uint8_t)c;
}

static inline void uart_puts(const char *s)
{
    while (*s) uart_putc(*s++);
}

static inline int uart_getc(void)            /* -1 if nothing received */
{
    if (!(UART_STATUS & UART_RX_VALID)) return -1;
    return (int)(UART_RXDATA & 0xFFu);
}

static inline uint32_t cycles(void)
{
    return CYC_LO;
}

#endif /* SOC_H */
