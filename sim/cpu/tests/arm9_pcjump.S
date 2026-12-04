@ SPDX-License-Identifier: GPL-3.0-or-later
@ A data-processing write of the PC without S (the jump through a register):
@ execute settles it when it is a MOV, or when nothing was predicted for it;
@ a predicted ADD is checked at retirement. Each form with a target that
@ stays, a target that changes at every visit, and a site the predictor has
@ lost between visits (a branch 4 KB away takes its entry: the table has 2,048 entries by the address bits 11:1).
@@ bench: --arm9-cycles --arm9-cycle-model units/arm9_pcjump-cycles.txt
    .include "test.inc"
    .include "mmu.inc"

    @ ARM: the jump reads pc = site + 8. r2 = 0 lands on a_NAME, r2 = 4 on
    @ end_NAME; the word behind the jump is never executed.
    .macro JCASE name, jump:vararg
case_\name:
    .rept 8
    mov r10,r10
    .endr
start_\name:
    mov r10,r10
    \jump
    mov r0,#99
a_\name:
    add r7,r7,#16
end_\name:
    add r7,r7,#1
    mov r10,r10
    bx lr
    .endm
    .macro JEVICT name
evict_\name:
    .rept 9
    mov r10,r10
    .endr
    b 1f
1:  bx lr
    .endm

    @ Thumb: the jump reads pc = site + 4. r2 = 0 lands on ta_NAME, r2 = 2
    @ on tend_NAME.
    .macro TCASE name, jump:vararg
tcase_\name:
    .rept 8
    mov r6,r6
    .endr
tstart_\name:
    mov r6,r6
    \jump
    mov r0,#99
ta_\name:
    add r7,#16
tend_\name:
    add r7,#1
    mov r6,r6
    bx lr
    .endm
    .macro TEVICT name
tevict_\name:
    .rept 9
    mov r6,r6
    .endr
    b 1f
1:  bx lr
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
    mov r0,#0x55
    mov r7,#0
    @ Every case is called five times from a loop, so that what the
    @ pipeline fetches behind a return is code it has run before. A
    @ changing target: end, a, end, a, end.
    mov r2,#4
    mov r4,#5
1:  bl case_add_stable
    subs r4,r4,#1
    bne 1b
    CHECK r7,5
    mov r4,#5
1:  and r2,r4,#1
    mov r2,r2,lsl #2
    bl case_add_change
    subs r4,r4,#1
    bne 1b
    CHECK r7,42
    mov r2,#4
    mov r4,#5
1:  bl evict_add_cold
    bl case_add_cold
    subs r4,r4,#1
    bne 1b
    CHECK r7,47

    ldr r3,=end_mov_stable
    mov r4,#5
1:  bl case_mov_stable
    subs r4,r4,#1
    bne 1b
    CHECK r7,52
    mov r4,#5
1:  ldr r3,=a_mov_change
    and r2,r4,#1
    add r3,r3,r2,lsl #2
    bl case_mov_change
    subs r4,r4,#1
    bne 1b
    CHECK r7,89
    ldr r3,=end_mov_cold
    mov r4,#5
1:  bl evict_mov_cold
    bl case_mov_cold
    subs r4,r4,#1
    bne 1b
    CHECK r7,94
    CHECK r0,0x55
    CHECKPOINT

    mov r7,#0
    adr r11,thumb_done
    ldr r1,=thumb_main+1
    bx r1
thumb_done:
    CHECK r7,94
    CHECK r0,0x55
    CHECKPOINT
    ldmfd sp!,{r4-r11,pc}
    .ltorg

    .balign 16
    JCASE add_stable, add pc,pc,r2
    .balign 16
    JCASE add_change, add pc,pc,r2
    .balign 16
    JCASE mov_stable, mov pc,r3
    .balign 16
    JCASE mov_change, mov pc,r3
    .balign 4096
    JCASE add_cold, add pc,pc,r2
    .balign 4096
    JEVICT add_cold
    .balign 4096
    JCASE mov_cold, mov pc,r3
    .balign 4096
    JEVICT mov_cold

    .thumb
    .balign 4
thumb_main:
    mov r2,#2
    mov r5,#5
1:  bl tcase_add_stable
    sub r5,#1
    bne 1b
    mov r5,#5
1:  mov r2,#1
    and r2,r5
    lsl r2,r2,#1
    bl tcase_add_change
    sub r5,#1
    bne 1b
    mov r2,#2
    mov r5,#5
1:  bl tevict_add_cold
    bl tcase_add_cold
    sub r5,#1
    bne 1b
    ldr r3,=tend_mov_stable
    mov r5,#5
1:  bl tcase_mov_stable
    sub r5,#1
    bne 1b
    mov r5,#5
1:  ldr r3,=ta_mov_change
    mov r2,#1
    and r2,r5
    lsl r2,r2,#1
    add r3,r3,r2
    bl tcase_mov_change
    sub r5,#1
    bne 1b
    ldr r3,=tend_mov_cold
    mov r5,#5
1:  bl tevict_mov_cold
    bl tcase_mov_cold
    sub r5,#1
    bne 1b
    bx r11
    .ltorg

    .balign 16
    TCASE add_stable, add pc,r2
    .balign 16
    TCASE add_change, add pc,r2
    .balign 16
    TCASE mov_stable, mov pc,r3
    .balign 16
    TCASE mov_change, mov pc,r3
    .balign 4096
    TCASE add_cold, add pc,r2
    .balign 4096
    TEVICT add_cold
    .balign 4096
    TCASE mov_cold, mov pc,r3
    .balign 4096
    TEVICT mov_cold

    .section .rodata
    .balign 4
    .word 0x59433941,0x31574f44,12
    .irp n,add_stable,add_change,add_cold,mov_stable,mov_change,mov_cold
    .word start_\n,end_\n,4,name_\n,5
    .endr
    .irp n,add_stable,add_change,add_cold,mov_stable,mov_change,mov_cold
    .word tstart_\n,tend_\n,4,tname_\n,5
    .endr
    .irp n,add_stable,add_change,add_cold,mov_stable,mov_change,mov_cold
name_\n: .asciz "\n"
tname_\n: .asciz "thumb_\n"
    .endr
