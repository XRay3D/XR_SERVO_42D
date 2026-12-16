@ Снятие защиты L1 у N32L403 из ОЗУ (tools/unlock_l1.py): порядок FLASH_EraseOB из SDK Nations 2.3.0.
@ Итог: r8 — STS после стирания опций, r9 — STS после записи RDP.
    .syntax unified
    .thumb
    .global _start
_start:
    cpsid i
    ldr r0, =0x40022000
    ldr r1, =0x45670123
    ldr r2, =0xCDEF89AB
    str r1, [r0, #4]
    str r2, [r0, #4]
    str r1, [r0, #8]
    str r2, [r0, #8]
    movs r3, #0x7C
    str r3, [r0, #0xC]
    ldr r3, [r0, #0x10]
    orr r3, r3, #0x20
    str r3, [r0, #0x10]
    orr r3, r3, #0x40
    str r3, [r0, #0x10]
1:  ldr r4, [r0, #0xC]
    lsls r4, r4, #31
    bne 1b
    ldr r4, [r0, #0xC]
    mov r8, r4
    movs r3, #0x7C
    str r3, [r0, #0xC]
    ldr r3, [r0, #0x10]
    bic r3, r3, #0x60
    str r3, [r0, #0x10]
    orr r3, r3, #0x10
    str r3, [r0, #0x10]
    ldr r5, =0x1FFFF800
    ldr r6, =0xFFFF00A5
    str r6, [r5]
2:  ldr r4, [r0, #0xC]
    lsls r4, r4, #31
    bne 2b
    ldr r4, [r0, #0xC]
    mov r9, r4
    ldr r3, [r0, #0x10]
    bic r3, r3, #0x10
    str r3, [r0, #0x10]
    bkpt #0
    .ltorg
