/**
 * \file tzm02.ld
 * Linker script for Techart TZM-02 (SAMD21E17A, 128 KB Flash, 16 KB SRAM).
 * Stock bootloader occupies 0x00000..0x04FFF (including 0x4100 factory calib).
 * Application starts at 0x00005000.
 *
 * Flash layout (128 KB):
 *   0x00000 .. 0x04FFF  Stock USB HID bootloader + 0x4000 ver + 0x4100 factory cal
 *   0x05000 .. 0x15FFF  Open-source TZM-02 application (68 KB)
 *   0x16000 .. 0x1BFFF  Diagnostic trail & boot tally ring (24 KB, debug only)
 *   0x1C000 .. 0x1FFFF  Persistent user configuration rows (16 KB)
 */

OUTPUT_FORMAT("elf32-littlearm", "elf32-littlearm", "elf32-littlearm")
OUTPUT_ARCH(arm)
SEARCH_DIR(.)

MEMORY
{
  rom      (rx)  : ORIGIN = 0x00005000, LENGTH = 0x00011000
  ram      (rwx) : ORIGIN = 0x20000000, LENGTH = 0x00004000
}

STACK_SIZE = DEFINED(STACK_SIZE) ? STACK_SIZE : 0x1800;

SECTIONS
{
    .text :
    {
        . = ALIGN(4);
        _sfixed = .;
        KEEP(*(.vectors .vectors.*))
        *(.text .text.* .gnu.linkonce.t.*)
        *(.glue_7t) *(.glue_7)
        *(.rodata .rodata* .gnu.linkonce.r.*)
        *(.ARM.extab* .gnu.linkonce.armextab.*)

        . = ALIGN(4);
        KEEP(*(.init))
        . = ALIGN(4);
        __preinit_array_start = .;
        KEEP(*(.preinit_array))
        __preinit_array_end = .;

        . = ALIGN(4);
        __init_array_start = .;
        KEEP(*(SORT(.init_array.*)))
        KEEP(*(.init_array))
        __init_array_end = .;

        . = ALIGN(4);
        KEEP(*(.fini))
        . = ALIGN(4);
        __fini_array_start = .;
        KEEP(*(.fini_array))
        __fini_array_end = .;

        . = ALIGN(4);
        _efixed = .;
    } > rom

    PROVIDE_HIDDEN(__exidx_start = .);
    .ARM.exidx :
    {
      *(.ARM.exidx* .gnu.linkonce.armexidx.*)
    } > rom
    PROVIDE_HIDDEN(__exidx_end = .);

    . = ALIGN(4);
    _etext = .;

    .relocate : AT (_etext)
    {
        . = ALIGN(4);
        _srelocate = .;
        *(.ramfunc .ramfunc.*);
        *(.data .data.*);
        . = ALIGN(4);
        _erelocate = .;
    } > ram

    .bss (NOLOAD) :
    {
        . = ALIGN(4);
        _sbss = .;
        _szero = .;
        *(.bss .bss.*)
        *(COMMON)
        . = ALIGN(4);
        _ebss = .;
        _ezero = .;
    } > ram

    .stack (NOLOAD) :
    {
        . = ALIGN(8);
        _sstack = .;
        . = . + STACK_SIZE;
        . = ALIGN(8);
        _estack = .;
    } > ram

    . = ALIGN(4);
    _end = .;
}
