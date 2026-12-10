/*==============================================================================
 * File        : main.c
 * Project     : PID-UAV-SoC
 * Description : Bring-up firmware: UART banner, crt0 (.data/.bss) check,
 *               PID engine check (ID + one 1-channel step, Week 7) or, without
 *               the engine, PID-window read-back, LEDs follow switches,
 *               UART echo, cycle-count print on Enter.
 *============================================================================*/
#include "soc.h"
#include "pid_regs.h"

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

    if (PID_R32(PID_OFF_ID) == PID_ID_VALUE) {
        /* PID engine present: channel 0, KP = 1.0, KI = KD = 0, SP = 2.0, MEAS = 0.5
         * -> e = 1.5, FIRST step (D = 0), u = 1.5 = 0x00018000, 12 cycles */
        const uint32_t c0 = PID_CH_ADDR(PID_CH_ROLL, 0u);   /* kenh k o 0x40*(k+1) */
        PID_R32(c0 + PID_CH_OFF_KP)      = 0x00010000u;
        PID_R32(c0 + PID_CH_OFF_KI_TS)   = 0u;
        PID_R32(c0 + PID_CH_OFF_KD_A)    = 0u;
        PID_R32(c0 + PID_CH_OFF_KD_B)    = 0u;
        PID_R32(c0 + PID_CH_OFF_OUT_MAX) = 0x00640000u;      /*  100.0 */
        PID_R32(c0 + PID_CH_OFF_OUT_MIN) = 0xFF9C0000u;      /* -100.0 */
        PID_R32(c0 + PID_CH_OFF_I_MAX)   = 0x000A0000u;      /*   10.0 */
        PID_R32(c0 + PID_CH_OFF_I_MIN)   = 0xFFF60000u;      /*  -10.0 */
        PID_R32(c0 + PID_CH_OFF_SP)      = 0x00020000u;      /*    2.0 */
        PID_R32(c0 + PID_CH_OFF_MEAS)    = 0x00008000u;      /*    0.5 */
        PID_R32(PID_OFF_CTRL) = PID_CTRL_D_SRC_ALL | PID_CTRL_AW_EN_ALL
                              | (1u << PID_CTRL_CH_EN_SHIFT) | PID_CTRL_SOFT_RST | PID_CTRL_START;
        uint32_t st, n = 0;
        do { st = PID_R32(PID_OFF_STATUS); } while (!(st & PID_STATUS_DONE) && ++n < 1000u);
        uint32_t u   = PID_R32(c0 + PID_CH_OFF_OUT);
        uint32_t cyc = PID_R32(PID_OFF_CYCLE_LAST);
        PID_R32(PID_OFF_STATUS) = PID_STATUS_DONE;          /* W1C */
        uart_puts("PID engine ID ok, u=0x");
        put_hex(u);
        uart_puts(" cyc=0x");
        put_hex(cyc);
        uart_puts((u == 0x00018000u && cyc == 12u && !(st & (PID_STATUS_START_ERR | PID_STATUS_WERR)))
                  ? " -> PID compute ok\r\n" : " -> PID compute FAIL\r\n");
    } else {
        /* no engine (scratch bank): write ch0 KP (Q16.16 1.5) and read it back */
        PID_REG(0x40) = 0x00018000u;
        uart_puts(PID_REG(0x40) == 0x00018000u ? "PID MMIO ok (no engine)\r\n" : "PID MMIO FAIL\r\n");
    }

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
