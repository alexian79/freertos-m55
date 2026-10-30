MEMORY
{
    RAM  (rwx) : ORIGIN = 0x00000000, LENGTH = 512K   /* SSE-300 boot SRAM alias */
}

ENTRY(Reset_Handler)

SECTIONS
{
    .vectors : {
        KEEP(*(.vectors))
    } > RAM

    .text : {
        *(.text*)
        *(.rodata*)
        . = ALIGN(8);
    } > RAM

    .data : {
        _sdata = .;
        *(.data*)
        . = ALIGN(8);
        _edata = .;
    } > RAM

    .bss (NOLOAD) : {
        _sbss = .;
        *(.bss*)
        *(COMMON)
        . = ALIGN(8);
        _ebss = .;
    } > RAM

    _heap_start = .;

    end = _heap_start;
    _end = _heap_start;

    _estack = ORIGIN(RAM) + LENGTH(RAM);

    /DISCARD/ : { *(.ARM.exidx*) *(.note*) *(.comment*) }
}
