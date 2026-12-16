/* N32L403KB: flash 128 КБ, ОЗУ из двух кусков — 16 КБ с 0x20000000 и 8 КБ с 0x20006000.
 *
 * Раскладка flash:
 *   0x08000000 … APP_BASE      загрузчик, 8 КБ (src/boot, ld/boot.ld; APP_BASE задаёт CMake)
 *   APP_BASE   … 0x0801E000    прошивка
 *   0x0801E000 … 0x08020000    данные: 4 страницы по 2 КБ (калибровка ×2, параметры ×2)
 *
 * ОЗУ: в первом куске — данные, bss и стек (растёт вниз от конца куска); во втором —
 * раздел .ram2 для больших буферов. Он не входит в образ; объекты в нём должны обходиться
 * нулевой инициализацией. Всё ОЗУ при запуске заполняется нулями (контроль чётности не
 * даёт читать слова, в которые не писали) — см. src/hal/startup.cpp.
 */
ENTRY(Reset_Handler)

MEMORY
{
    FLASH (rx)  : ORIGIN = APP_BASE,   LENGTH = 0x0801E000 - APP_BASE
    RAM   (rwx) : ORIGIN = 0x20000000, LENGTH = 16K
    RAM2  (rw)  : ORIGIN = 0x20006000, LENGTH = 8K
}

_estack     = ORIGIN(RAM) + LENGTH(RAM);
_min_stack  = 0x600; /* проверяется при компоновке */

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

    .init_array :
    {
        . = ALIGN(4);
        __init_array_start = .;
        KEEP(*(SORT(.init_array.*)))
        KEEP(*(.init_array))
        __init_array_end = .;
        . = ALIGN(4);
    } > FLASH

    /* Код быстрого контура в ОЗУ не переносится: проверено на плате 12.12.2026 — из ОЗУ он
     * исполняется медленнее, чем из flash с предвыборкой (рабочий период 2033 такта против
     * 1563): выборка команд из области ОЗУ идёт по системной шине ядра. */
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

    /* Переменные, переживающие программный сброс (признак сервисного режима). */
    .noinit (NOLOAD) :
    {
        . = ALIGN(4);
        _snoinit = .;
        *(.noinit .noinit.*)
        . = ALIGN(4);
        _enoinit = .;
        _end_ram = .;
    } > RAM

    .ram2 (NOLOAD) :
    {
        . = ALIGN(4);
        _sram2 = .;
        *(.ram2 .ram2.*)
        . = ALIGN(4);
        _eram2 = .;
    } > RAM2

    ASSERT(_estack - _end_ram >= _min_stack, "RAM: no room for the stack")
    /* Последние 16 байт RAM2 — передача загрузчику (boot::HANDOFF_ADDR). */
    ASSERT(_eram2 <= 0x20007FF0, "RAM2 overlaps the bootloader handoff")

    /DISCARD/ :
    {
        *(.fini_array .fini_array.*)
        *(.ARM.attributes)
    }
}
