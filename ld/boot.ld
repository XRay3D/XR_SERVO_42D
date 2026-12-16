/* Загрузчик XR_SERVO_42D: первые 8 КБ flash (src/boot, протокол — src/core/boot_proto.hpp).
 * ОЗУ — только первый кусок; последние 16 байт второго куска (Handoff) загрузчик читает
 * и обнуляет, остальное не трогает.
 */
ENTRY(Reset_Handler)

MEMORY
{
    FLASH (rx)  : ORIGIN = 0x08000000, LENGTH = 8K
    RAM   (rwx) : ORIGIN = 0x20000000, LENGTH = 16K
}

_estack = ORIGIN(RAM) + LENGTH(RAM);

SECTIONS
{
    .isr_vector :
    {
        KEEP(*(.isr_vector))
    } > FLASH

    .text :
    {
        . = ALIGN(4);
        *(.text .text.*)
        *(.rodata .rodata.*)
        . = ALIGN(4);
    } > FLASH

    .ARM.exidx :
    {
        *(.ARM.exidx* .gnu.linkonce.armexidx.*)
    } > FLASH

    /* Конструкторов глобальных объектов загрузчик не вызывает — их и не должно быть. */
    .init_array :
    {
        KEEP(*(.init_array .init_array.*))
    } > FLASH
    ASSERT(SIZEOF(.init_array) == 0, "boot: global constructors are not run")

    _sidata = LOADADDR(.data);
    .data :
    {
        . = ALIGN(4);
        _sdata = .;
        *(.data .data.*)
        . = ALIGN(4);
        _edata = .;
    } > RAM AT > FLASH

    .bss (NOLOAD) :
    {
        . = ALIGN(4);
        _sbss = .;
        *(.bss .bss.*)
        *(COMMON)
        . = ALIGN(4);
        _ebss = .;
    } > RAM

    /DISCARD/ :
    {
        *(.fini_array .fini_array.*)
        *(.ARM.attributes)
    }
}
