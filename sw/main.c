/*==============================================================================
 * File        : main.c
 * Project     : PID-UAV-SoC
 * Description : Bring-up firmware: UART banner, crt0 (.data/.bss) check,
 *               PID-window read-back check, LEDs follow switches,
 *               UART echo, cycle-count print on Enter.
 *============================================================================*/
#include "soc.h"

static void put_hex(uint32_t v)
{
    static const char hex[] = "0123456789ABCDEF";
    for (int i = 28; i >= 0; i -= 4)
        uart_putc(hex[(v >> i) & 0xF]);
}

/* crt0 check: .data must be copied from IMEM, .bss must be zeroed */
static volatile uint32_t boot_magic = 0xC0FFEE01u;
static volatile uint32_t boot_zero;

int main(void)
{
    uart_puts("\r\nPID-UAV-SoC RV32I up\r\n");
    uart_puts((boot_magic == 0xC0FFEE01u && boot_zero == 0u) ? "crt0 ok\r\n"
                                                              : "crt0 FAIL\r\n");

    /* PID MMIO window sanity: write a Q16.16 value (1.5) and read it back */
    PID_REG(0x10) = 0x00018000u;
    uart_puts(PID_REG(0x10) == 0x00018000u ? "PID MMIO ok\r\n" : "PID MMIO FAIL\r\n");

    uint32_t t0 = cycles();
    for (;;) {
        GPIO_OUT = GPIO_IN;                     /* LEDR follow SW */

        int c = uart_getc();                    /* echo */
        if (c >= 0) {
            uart_putc((char)c);
            if (c == '\r') {
                uart_puts("\ncycles=0x");
                put_hex(cycles() - t0);
                uart_puts("\r\n");
            }
        }
    }
    return 0;
}
