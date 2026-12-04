@ SPDX-License-Identifier: GPL-3.0-or-later
@ Block transfers whose condition fails (arm925t_decode, COND_TRIM): the
@ ARM9 spends one cycle on such an instruction; this pipeline issued every
@ word of it, a clock each. Decode ends the instruction at the word it
@ holds once the flags are settled and the condition is false. A copy
@ routine that picks its ldm/stm pairs by condition (four pairs of eight
@ registers here, as for the lengths' upper bits) is the case that
@ matters. Checked besides the clocks: a failing transfer changes no
@ register, no base and no memory, a passing one all of them, and a
@ conditional return returns only when its condition holds.
@@ bench: --arm9-cycles --arm9-cycle-model units/arm9_condblock-cycles.txt
    .include "test.inc"
    .include "mmu.inc"
    .equ SRC, SCRATCH
    .equ DST, SCRATCH + 0x400

    .macro RCASE name
case_\name:
    .rept 8
    mov r10,r10
    .endr
start_\name:
    mov r10,r10
    .endm
    .macro REND name
end_\name:
    mov r10,r10
    mov r10,r10
    bx lr
    .endm

    @ five visits of a case, each from the same state: r1 = SRC, r0 = DST,
    @ r3-r10 = 0x33.., the destination's 32 words zero
    .macro RUN name
    mov r11,#5
1:  bl prepare
    bl case_\name
    subs r11,r11,#1
    bne 1b
    .endm
    .macro UNCHANGED
    ldr r2,=SRC
    eor r2,r2,r1
    CHECK r2,0
    ldr r2,=DST
    eor r2,r2,r0
    CHECK r2,0
    CHECK r3,0x33
    CHECK r6,0x66
    CHECK r10,0xaa
    ldr r2,=DST
    ldr r2,[r2]
    CHECK r2,0
    ldr r2,=DST
    ldr r2,[r2,#124]
    CHECK r2,0
    .endm
    .macro COPIED words
    ldr r2,=(SRC+4*\words)
    eor r2,r2,r1
    CHECK r2,0
    ldr r2,=(DST+4*\words)
    eor r2,r2,r0
    CHECK r2,0
    CHECK r10,\words
    ldr r2,=DST
    ldr r2,[r2]
    CHECK r2,1
    ldr r2,=DST
    ldr r2,[r2,#(4*\words-4)]
    CHECK r2,\words
    .endm

    .text
    .arm
    .global test_main
test_main:
    stmfd sp!,{r4-r11,lr}
    bl mmu_on
    ldr r0,=TTB
    ldr r1,=0x00000c1e
    mov r2,#16
1:  str r1,[r0],#4
    add r1,r1,#0x00100000
    subs r2,r2,#1
    bne 1b
    TLBFLUSH
    mrc p15,0,r0,c1,c0,0
    orr r0,r0,#(CR_C|CR_W)
    orr r0,r0,#CR_I
    mcr p15,0,r0,c1,c0,0
    @ the source: 1 to 32
    ldr r1,=SRC
    mov r0,#1
1:  str r0,[r1],#4
    add r0,r0,#1
    cmp r0,#33
    bne 1b

    RUN fail8
    UNCHANGED
    RUN fail8_near
    UNCHANGED
    RUN fail8_each
    UNCHANGED
    RUN pass8
    COPIED 32
    RUN pass8_near
    COPIED 32
    RUN mixed
    COPIED 16
    RUN fail_user
    UNCHANGED
    CHECKPOINT

    @ a conditional return: not taken (the window), then taken
    mov r11,#5
    mov r12,#0
1:  bl prepare
    mov r2,sp
    bl case_fail_pop
    eor r2,r2,sp
    orr r12,r12,r2
    subs r11,r11,#1
    bne 1b
    mov r7,r12
    CHECK r7,0
    CHECK r4,0x44
    mov r11,#5
    mov r12,#0
1:  bl prepare
    mov r2,sp
    bl take_pop
    eor r2,r2,sp
    orr r12,r12,r2
    subs r11,r11,#1
    bne 1b
    mov r7,r12
    CHECK r7,0
    CHECK r8,0x88
    CHECKPOINT
    ldmfd sp!,{r4-r11,pc}
    .ltorg

prepare:
    ldr r0,=DST
    mov r3,#0
    mov r4,#32
1:  str r3,[r0],#4
    subs r4,r4,#1
    bne 1b
    ldr r1,=SRC
    ldr r0,=DST
    mov r3,#0x33
    mov r4,#0x44
    mov r5,#0x55
    mov r6,#0x66
    mov r7,#0x77
    mov r8,#0x88
    mov r9,#0x99
    mov r10,#0xaa
    bx lr
    .ltorg

    @ the flags set four instructions ahead
    .balign 16
    RCASE fail8
    cmp r1,r1
    mov r10,r10
    mov r10,r10
    mov r10,r10
    .rept 4
    ldmne r1!,{r3-r10}
    stmneia r0!,{r3-r10}
    .endr
    REND fail8

    @ the flags set directly ahead of the first: its first words are
    @ issued before the flags are settled
    .balign 16
    RCASE fail8_near
    cmp r1,r1
    .rept 4
    ldmne r1!,{r3-r10}
    stmneia r0!,{r3-r10}
    .endr
    REND fail8_near

    @ the flags set directly ahead of every one
    .balign 16
    RCASE fail8_each
    .rept 4
    cmp r1,r1
    ldmne r1!,{r3-r10}
    cmp r1,r1
    stmneia r0!,{r3-r10}
    .endr
    REND fail8_each

    .balign 16
    RCASE pass8
    cmp r1,r1
    mov r10,r10
    mov r10,r10
    mov r10,r10
    .rept 4
    ldmeq r1!,{r3-r10}
    stmeqia r0!,{r3-r10}
    .endr
    REND pass8

    .balign 16
    RCASE pass8_near
    cmp r1,r1
    .rept 4
    ldmeq r1!,{r3-r10}
    stmeqia r0!,{r3-r10}
    .endr
    REND pass8_near

    @ as a copy of 64 bytes goes: two pairs fail, two pass, two more fail
    .balign 16
    RCASE mixed
    cmp r1,r1
    mov r10,r10
    .rept 2
    ldmne r1!,{r3-r10}
    stmneia r0!,{r3-r10}
    .endr
    .rept 2
    ldmeq r1!,{r3-r10}
    stmeqia r0!,{r3-r10}
    .endr
    ldmcc r1!,{r3-r10}
    stmccia r0!,{r3-r10}
    ldmvs r1!,{r3-r6}
    stmvsia r0!,{r3-r6}
    REND mixed

    @ the user-bank forms are not ended early; they change nothing either
    .balign 16
    RCASE fail_user
    cmp r1,r1
    mov r10,r10
    mov r10,r10
    mov r10,r10
    stmneia r0,{r3-r10}^
    ldmneia r1,{r3-r10}^
    REND fail_user

    .balign 16
case_fail_pop:
    stmfd sp!,{r4-r6,lr}
    .rept 8
    mov r10,r10
    .endr
start_fail_pop:
    mov r10,r10
    cmp r1,r1
    mov r10,r10
    mov r10,r10
    ldmnefd sp!,{r4-r6,pc}
    ldmnefd sp!,{r4-r6,pc}
end_fail_pop:
    mov r10,r10
    mov r10,r10
    ldmfd sp!,{r4-r6,pc}

    .balign 16
take_pop:
    stmfd sp!,{r4-r6,lr}
    mov r8,#0x88
    cmp r1,r1
    ldmeqfd sp!,{r4-r6,pc}
    mov r8,#0x99
    ldmfd sp!,{r4-r6,pc}

    .section .rodata
    .balign 4
    .word 0x59433941,0x31574f44,8
    .irp n,fail8,fail8_near,fail8_each,pass8,pass8_near,mixed,fail_user,fail_pop
    .word start_\n,end_\n,4,name_\n,5
    .endr
    .irp n,fail8,fail8_near,fail8_each,pass8,pass8_near,mixed,fail_user,fail_pop
name_\n: .asciz "\n"
    .endr
