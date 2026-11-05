/*==============================================================================
 * File        : link_sim32k.ld  (SIMULATION ONLY, generated from link.ld)
 * Project     : PID-UAV-SoC
 * Description : Linker script matched to rtl/soc_top.v memory map.
 *               Same as link.ld but IMEM = 32 KB, matching soc_top IMEM_AW = 13
 *               in ModelSim. Used only to measure the soft-float baseline; the
 *               FPGA image (IMEM_AW = 12) must use link.ld.
 *                 IMEM 0x0000_0000 32 KB : .text, .rodata, .data load image
 *                 DMEM 0x0001_0000 16 KB : .data, .bss, stack (top 0x0001_4000)
 *============================================================================*/
OUTPUT_ARCH("riscv")
ENTRY(_start)

MEMORY
{
    IMEM (rx)  : ORIGIN = 0x00000000, LENGTH = 32K
    DMEM (rw)  : ORIGIN = 0x00010000, LENGTH = 16K
}

_stack_top  = ORIGIN(DMEM) + LENGTH(DMEM);     /* 0x00014000, set in crt0.S */
_stack_size = 2K;                              /* minimum space kept free   */

SECTIONS
{
    .text :
    {
        KEEP(*(.text.init))                    /* _start must be at 0x0     */
        *(.text .text.*)
        . = ALIGN(4);
    } > IMEM

    .rodata :
    {
        . = ALIGN(4);
        *(.rodata .rodata.*)
        *(.srodata .srodata.*)
        . = ALIGN(4);
    } > IMEM

    .data :
    {
        . = ALIGN(4);
        _sdata = .;
        *(.sdata .sdata.*)
        *(.data .data.*)
        . = ALIGN(4);
        _edata = .;
    } > DMEM AT > IMEM

    _sidata = LOADADDR(.data);

    .bss (NOLOAD) :
    {
        . = ALIGN(4);
        _sbss = .;
        *(.sbss .sbss.*)
        *(.bss .bss.*)
        *(COMMON)
        . = ALIGN(4);
        _ebss = .;
    } > DMEM

    /* gp-relative addressing covers the start of .data/.sdata */
    __global_pointer$ = _sdata + 0x800;

    ASSERT(_stack_top == 0x00014000, "stack top must be 0x00014000")
    ASSERT(_ebss + _stack_size <= _stack_top, "DMEM overflow: .data+.bss leave < 2 KB stack")

    /DISCARD/ :
    {
        *(.comment)
        *(.eh_frame)
        *(.note .note.*)
    }
}
