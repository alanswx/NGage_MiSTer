@ SPDX-License-Identifier: GPL-3.0-or-later
@ The first word of an otherwise cold line branches to a resident instruction.
@ Its architectural result must retire before the cold line's final bus beat,
@ including when the target is in the same set and the other way.
@ With --icache-quarantine the same calls must wait for the terminal beat.
@@ qemu: no
    .include "test.inc"
    .include "mmu.inc"
    .equ COLD, 0x00482000
    .equ RESIDENT_OTHER_SET, 0x00482100
    .equ RESIDENT_SAME_SET, 0x00486010
    .equ WATCH_TARGET, 0x44
    .equ WATCH_OTHER_FILL, 0x60
    .equ FILL_CERTIFICATION, 0x64
    .text
    .arm
    .global test_main
test_main:
    stmfd sp!, {r4-r11, lr}
    bl mmu_on
    SECT r1, 0x00400000, 3, 0, 3
    SETL1 0x00400000, r1
    SECT r1, BENCH, 3, 0, 0
    SETL1 BENCH, r1
    TLBFLUSH
    ldr r4, =COLD
    ldr r10, =BENCH
    adr r8, target_code
    ldmia r8, {r0-r3}
    ldr r5, =RESIDENT_OTHER_SET
    stmia r5, {r0-r3}
    ldr r5, =RESIDENT_SAME_SET
    stmia r5, {r0-r3}
    adr r8, cold_code
    ldmia r8, {r0-r3}
    stmia r4, {r0-r3}
    add r4, r4, #16
    ldr r0, =(0xea000000 | ((RESIDENT_SAME_SET - (COLD + 16) - 8) >> 2))
    stmia r4, {r0-r3}
    mrc p15, 0, r0, c1, c0, 0
    orr r0, r0, #CR_I
    mcr p15, 0, r0, c1, c0, 0
    mov r0, #20
    str r0, [r10, #BENCH_LATENCY]

    ldr r4, =COLD
    ldr r5, =RESIDENT_OTHER_SET
    bl exercise
    add r4, r4, #16
    ldr r5, =RESIDENT_SAME_SET
    bl exercise
    mov r0, #0
    str r0, [r10, #BENCH_LATENCY]
    NOABT
    ldmfd sp!, {r4-r11, pc}
    .ltorg

exercise:
    mov r8, lr
    mov r7, #0
    adr lr, warm_return
    bx r5
warm_return:
    CHECK r7, 1
    mov r7, #0
    str r5, [r10, #WATCH_TARGET]
    str r4, [r10, #WATCH_OTHER_FILL]
    adr lr, cold_return
    bx r4
cold_return:
    CHECK r7, 1
    ldr r0, [r10, #WATCH_OTHER_FILL]
    and r0, r0, #1
    ldr r9, [r10, #FILL_CERTIFICATION]
    CHECKR r0, r9
    bx r8

    .balign 16
target_code:
    add r7, r7, #1
    bx lr
    nop
    nop
cold_code:
    .word 0xea000000 | ((RESIDENT_OTHER_SET - COLD - 8) >> 2)
    nop
    nop
    nop
