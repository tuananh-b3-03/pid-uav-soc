/*==============================================================================
 * File        : crt0.S
 * Project     : PID-UAV-SoC
 * Description : Minimal bare-metal startup for the RV32I SoC.
 *                 1. gp  = __global_pointer$
 *                 2. sp  = 0x0001_4000 (top of 16 KB DMEM, full-descending)
 *                 3. copy .data load image (in IMEM) -> DMEM
 *                 4. zero .bss
 *                 5. call main(); if it returns, spin forever
 *               Loads from IMEM work because IMEM has a read-only data port.
 *============================================================================*/
    .section .text.init, "ax"
    .globl  _start
    .type   _start, @function
_start:
    .option push
    .option norelax
    la      gp, __global_pointer$
    .option pop

    li      sp, 0x00014000

    /* Copy .data from its load address in IMEM to DMEM */
    la      t0, _sidata
    la      t1, _sdata
    la      t2, _edata
1:  bgeu    t1, t2, 2f
    lw      t3, 0(t0)
    sw      t3, 0(t1)
    addi    t0, t0, 4
    addi    t1, t1, 4
    j       1b

    /* Zero .bss */
2:  la      t0, _sbss
    la      t1, _ebss
3:  bgeu    t0, t1, 4f
    sw      zero, 0(t0)
    addi    t0, t0, 4
    j       3b

4:  call    main

    /* main() returned: park the CPU */
5:  j       5b
    .size   _start, . - _start
