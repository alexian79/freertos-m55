/*
 * Linker script for the tusb-n6 demo on QEMU -M stm32n6570-dk.
 *
 * Everything is placed in the 256K ITCM at its secure alias 0x10000000:
 * the machine boots the CM55 secure with init-svtor = 0x10000000
 * (hw/arm/stm32n6.c: n6_rams[] "stm32n6.itcm", 256K, aliased at 0x00000000
 * and 0x10000000), and the existing ~/freertos-m55/demo image proves this
 * exact single-segment layout runs on the machine.  Current footprint is
 * ~163K of 256K.
 *
 * AXISRAM2 (0x34100000, 1 MB real region) is declared but unused; it is the
 * place to move .data/.bss to if the image outgrows the ITCM.
 *
 * QEMU loads the ELF through load_elf_as(), per PT_LOAD segment; .data is
 * written by the loader, so startup only has to clear .bss.
 */

MEMORY
{
    ITCM  (rwx) : ORIGIN = 0x10000000, LENGTH = 256K
    AXIS  (rwx) : ORIGIN = 0x34100000, LENGTH = 1M
}

ENTRY(Reset_Handler)

SECTIONS
{
    .vectors : {
        KEEP(*(.vectors))
        . = ALIGN(8);
    } > ITCM

    .text : {
        *(.text*)
        *(.rodata*)
        . = ALIGN(8);
        _etext = .;
    } > ITCM

    .data : {
        _sdata = .;
        *(.data*)
        *(.got*)
        *(.got.plt*)
        . = ALIGN(8);
        _edata = .;
    } > ITCM

    .bss (NOLOAD) : {
        . = ALIGN(8);
        _sbss = .;
        *(.bss*)
        *(COMMON)
        . = ALIGN(8);
        _ebss = .;
    } > ITCM

    /* newlib's _sbrk() break (only pulled in if something calls malloc);
     * the FreeRTOS heap is the static ucHeap array, not this break. */
    _heap_start = .;
    end = _heap_start;
    _end = _heap_start;

    _estack = ORIGIN(ITCM) + LENGTH(ITCM);

    /DISCARD/ : { *(.ARM.exidx*) *(.note*) *(.comment*) }
}
