@ SPDX-License-Identifier: GPL-3.0-or-later
@ The ARM9's cycle counts (arm925t_execute, ACCOUNT): QDProbe's kernels as
@ the probe runs them on the phone, each a loop of 16 passes, and the
@ clocks of each are what the real QD measured for them (docs/CPU.md):
@ the windows' counts with the phone's caches (units/arm9_phone-arm9.txt)
@ are 16 times the phone's clocks a pass, less two for the last branch,
@ which is not taken, plus 13 for what stands behind every loop here (two
@ multiplies of 6 and an instruction: the pipeline pays 7 clocks more than
@ the ARM9 for leaving a loop, and the multiplies, which it does in two
@ clocks each, let it make them up inside the window; the Thumb loop has
@ two moves and three multiplies there, 21). With the caches as built the
@ account is off and the counts are the pipeline's own
@ (units/arm9_phone-cycles.txt).
@@ bench: --arm9-cycles --arm9-cycle-model units/arm9_phone-cycles.txt
    .include "test.inc"
    .include "mmu.inc"

    .macro KERNEL name
case_\name:
    .rept 8
    mov r10,r10
    .endr
    mov r0,#16
start_\name:
    mov r10,r10
0:
    .endm
    .macro ENDK name
9:  subs r0,r0,#1
    bne 0b
    mul r12,r11,r9
    mul r12,r11,r9
end_\name:
    mov r10,r10
    mov r10,r10
    bx r14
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
    ldr r9,=0x12345678
    mov r11,#3
    @ What the start-up left owed (its redirects) is made up here, so that
    @ the kernels are measured with nothing owed: a multiply of six clocks
    @ and a taken branch gain six clocks a pass on the ARM9.
    ldr r0,=1024
1:  mul r12,r11,r9
    subs r0,r0,#1
    bne 1b
    @ a word that points at itself, for the loads
    ldr r1,=SCRATCH
    str r1,[r1]
    mov r6,#5
1:  ldr r1,=SCRATCH
    mov r3,#0
    bl case_loop
    subs r6,r6,#1
    bne 1b
    mov r6,#5
1:  ldr r1,=SCRATCH
    mov r3,#0
    bl case_add4
    subs r6,r6,#1
    bne 1b
    mov r6,#5
1:  ldr r1,=SCRATCH
    mov r3,#0
    bl case_not_taken4
    subs r6,r6,#1
    bne 1b
    mov r6,#5
1:  ldr r1,=SCRATCH
    mov r3,#0
    bl case_taken4
    subs r6,r6,#1
    bne 1b
    mov r6,#5
1:  ldr r1,=SCRATCH
    mov r3,#0
    mov r2,#0x7f
    bl case_mul8
    subs r6,r6,#1
    bne 1b
    mov r6,#5
1:  ldr r1,=SCRATCH
    mov r3,#0
    ldr r2,=0x7fff
    bl case_mul16
    subs r6,r6,#1
    bne 1b
    mov r6,#5
1:  ldr r1,=SCRATCH
    mov r3,#0
    ldr r2,=0x7fffff
    bl case_mul24
    subs r6,r6,#1
    bne 1b
    mov r6,#5
1:  ldr r1,=SCRATCH
    mov r3,#0
    ldr r2,=0x7fffffff
    bl case_mul32
    subs r6,r6,#1
    bne 1b
    mov r6,#5
1:  ldr r1,=SCRATCH
    mov r3,#0
    mvn r2,#0x7f
    bl case_mul_neg
    subs r6,r6,#1
    bne 1b
    mov r6,#5
1:  ldr r1,=SCRATCH
    mov r3,#0
    mov r2,#0x7f
    bl case_mla8
    subs r6,r6,#1
    bne 1b
    mov r6,#5
1:  ldr r1,=SCRATCH
    mov r3,#0
    mov r2,#0x7f
    bl case_umull8
    subs r6,r6,#1
    bne 1b
    mov r6,#5
1:  ldr r1,=SCRATCH
    mov r3,#0
    ldr r2,=0x7fffffff
    bl case_umull32
    subs r6,r6,#1
    bne 1b
    mov r6,#5
1:  ldr r1,=SCRATCH
    mov r3,#0
    mvn r2,#0x7f
    bl case_umull_neg
    subs r6,r6,#1
    bne 1b
    mov r6,#5
1:  ldr r1,=SCRATCH
    mov r3,#0
    mvn r2,#0x7f
    bl case_smull_neg
    subs r6,r6,#1
    bne 1b
    mov r6,#5
1:  ldr r1,=SCRATCH
    mov r3,#0
    bl case_ldr_use4
    subs r6,r6,#1
    bne 1b
    mov r6,#5
1:  ldr r1,=SCRATCH
    mov r3,#0
    bl case_ldr_nouse4
    subs r6,r6,#1
    bne 1b
    mov r6,#5
1:  ldr r1,=SCRATCH
    mov r3,#0
    bl case_ldrb_use4
    subs r6,r6,#1
    bne 1b
    mov r6,#5
1:  ldr r1,=SCRATCH
    mov r3,#0
    bl case_ldrb_nouse4
    subs r6,r6,#1
    bne 1b
    mov r6,#5
1:  ldr r1,=SCRATCH
    mov r3,#0
    bl case_ldrsh_use4
    subs r6,r6,#1
    bne 1b
    mov r6,#5
1:  ldr r1,=SCRATCH
    mov r3,#0
    bl case_ldr_chase4
    subs r6,r6,#1
    bne 1b
    mov r6,#5
1:  ldr r1,=SCRATCH
    mov r3,#0
    bl case_stm_ldm8
    subs r6,r6,#1
    bne 1b
    mov r6,#5
1:  ldr r1,=SCRATCH
    mov r3,#0
    bl case_call_bx
    subs r6,r6,#1
    bne 1b
    mov r6,#5
1:  ldr r1,=SCRATCH
    mov r3,#0
    bl case_call_mov
    subs r6,r6,#1
    bne 1b
    mov r6,#5
1:  ldr r1,=SCRATCH
    mov r3,#0
    ldr r4,=lit_ldr_pc
    bl case_ldr_pc
    subs r6,r6,#1
    bne 1b
    mov r6,#5
1:  ldr r1,=SCRATCH
    mov r3,#0
    mov r2,#7
    bl case_shift_reg4
    subs r6,r6,#1
    bne 1b
    mov r6,#5
1:  ldr r1,=SCRATCH
    mov r3,#0
    mov r1,#0
    bl case_never
    subs r6,r6,#1
    bne 1b
    mov r6,#5
1:  ldr r1,=SCRATCH
    mov r3,#0
    mvn r1,#0
    bl case_always
    subs r6,r6,#1
    bne 1b
    mov r6,#5
1:  ldr r1,=SCRATCH
    mov r3,#0
    ldr r1,=0x55555555
    bl case_alternate
    subs r6,r6,#1
    bne 1b
    CHECKPOINT
    adr r5,thumb_done
    ldr r0,=thumb_main+1
    bx r0
thumb_done:
    CHECKPOINT
    ldmfd sp!,{r4-r11,pc}
    .ltorg

leaf_bx:
    bx lr
leaf_mov:
    mov pc,lr
    .balign 16
    KERNEL loop
    ENDK loop
    .balign 16
    KERNEL add4
    .rept 4
    add r3,r3,#1
    .endr
    ENDK add4
    .balign 16
    KERNEL not_taken4
    cmp r0,#0
    .rept 4
    beq 9f
    .endr
    ENDK not_taken4
    .balign 16
    KERNEL taken4
    b 1f
1:  b 1f
1:  b 1f
1:  b 1f
1:
    ENDK taken4
    .balign 16
    KERNEL mul8
    .rept 4
    mul r3,r1,r2
    .endr
    ENDK mul8
    .balign 16
    KERNEL mul16
    .rept 4
    mul r3,r1,r2
    .endr
    ENDK mul16
    .balign 16
    KERNEL mul24
    .rept 4
    mul r3,r1,r2
    .endr
    ENDK mul24
    .balign 16
    KERNEL mul32
    .rept 4
    mul r3,r1,r2
    .endr
    ENDK mul32
    .balign 16
    KERNEL mul_neg
    .rept 4
    mul r3,r1,r2
    .endr
    ENDK mul_neg
    .balign 16
    KERNEL mla8
    .rept 4
    mla r3,r1,r2,r3
    .endr
    ENDK mla8
    .balign 16
    KERNEL umull8
    .rept 4
    umull r3,r4,r1,r2
    .endr
    ENDK umull8
    .balign 16
    KERNEL umull32
    .rept 4
    umull r3,r4,r1,r2
    .endr
    ENDK umull32
    .balign 16
    KERNEL umull_neg
    .rept 4
    umull r3,r4,r1,r2
    .endr
    ENDK umull_neg
    .balign 16
    KERNEL smull_neg
    .rept 4
    smull r3,r4,r1,r2
    .endr
    ENDK smull_neg
    .balign 16
    KERNEL ldr_use4
    .rept 4
    ldr r2,[r1]
    add r3,r2,#1
    .endr
    ENDK ldr_use4
    .balign 16
    KERNEL ldr_nouse4
    .rept 4
    ldr r2,[r1]
    add r3,r3,#1
    .endr
    ENDK ldr_nouse4
    .balign 16
    KERNEL ldrb_use4
    .rept 4
    ldrb r2,[r1]
    add r3,r2,#1
    .endr
    ENDK ldrb_use4
    .balign 16
    KERNEL ldrb_nouse4
    .rept 4
    ldrb r2,[r1]
    add r3,r3,#1
    .endr
    ENDK ldrb_nouse4
    .balign 16
    KERNEL ldrsh_use4
    .rept 4
    ldrsh r2,[r1]
    add r3,r2,#1
    .endr
    ENDK ldrsh_use4
    .balign 16
    KERNEL ldr_chase4
    .rept 4
    ldr r1,[r1]
    .endr
    ENDK ldr_chase4
    .balign 16
    KERNEL stm_ldm8
    stmfd sp!,{r1-r8}
    ldmfd sp!,{r1-r8}
    ENDK stm_ldm8
    .balign 16
case_call_bx:
    .rept 8
    mov r10,r10
    .endr
    mov r8,lr
    mov r0,#16
start_call_bx:
    mov r10,r10
0:
    bl leaf_bx
9:  subs r0,r0,#1
    bne 0b
    mul r12,r11,r9
    mul r12,r11,r9
end_call_bx:
    mov r10,r10
    mov r10,r10
    bx r8
    .balign 16
case_call_mov:
    .rept 8
    mov r10,r10
    .endr
    mov r8,lr
    mov r0,#16
start_call_mov:
    mov r10,r10
0:
    bl leaf_mov
9:  subs r0,r0,#1
    bne 0b
    mul r12,r11,r9
    mul r12,r11,r9
end_call_mov:
    mov r10,r10
    mov r10,r10
    bx r8
    .balign 16
lit_ldr_pc:
    .word 8f
    KERNEL ldr_pc
    ldr pc,[r4]
    mov r10,r10
8:
    ENDK ldr_pc
    .balign 16
    KERNEL shift_reg4
    .rept 4
    mov r3,r1,lsl r2
    .endr
    ENDK shift_reg4
    .balign 16
    KERNEL never
    movs r1,r1,ror #1
    bcs 2f
    add r3,r3,#1
2:
    ENDK never
    .balign 16
    KERNEL always
    movs r1,r1,ror #1
    bcs 2f
    add r3,r3,#1
2:
    ENDK always
    .balign 16
    KERNEL alternate
    movs r1,r1,ror #1
    bcs 2f
    add r3,r3,#1
2:
    ENDK alternate

    .thumb
    .balign 4
thumb_main:
    mov r2,r9
    mov r0,#255
1:  mov r3,r9
    mul r3,r2
    sub r0,#1
    bne 1b
    mov r6,#5
1:  bl tcase_loop
    sub r6,#1
    bne 1b
    bx r5
    .ltorg
    .balign 16
tcase_loop:
    .rept 8
    mov r4,r4
    .endr
    mov r0,#16
tstart_loop:
    mov r4,r4
0:  sub r0,#1
    bne 0b
    mov r2,r9
    mov r3,r9
    mul r3,r2
    mul r3,r2
    mul r3,r2
tend_loop:
    mov r4,r4
    mov r4,r4
    bx lr

    .section .rodata
    .balign 4
    .word 0x59433941,0x31574f44,29
    .word start_loop,end_loop,4,name_loop,5
    .word start_add4,end_add4,4,name_add4,5
    .word start_not_taken4,end_not_taken4,4,name_not_taken4,5
    .word start_taken4,end_taken4,4,name_taken4,5
    .word start_mul8,end_mul8,4,name_mul8,5
    .word start_mul16,end_mul16,4,name_mul16,5
    .word start_mul24,end_mul24,4,name_mul24,5
    .word start_mul32,end_mul32,4,name_mul32,5
    .word start_mul_neg,end_mul_neg,4,name_mul_neg,5
    .word start_mla8,end_mla8,4,name_mla8,5
    .word start_umull8,end_umull8,4,name_umull8,5
    .word start_umull32,end_umull32,4,name_umull32,5
    .word start_umull_neg,end_umull_neg,4,name_umull_neg,5
    .word start_smull_neg,end_smull_neg,4,name_smull_neg,5
    .word start_ldr_use4,end_ldr_use4,4,name_ldr_use4,5
    .word start_ldr_nouse4,end_ldr_nouse4,4,name_ldr_nouse4,5
    .word start_ldrb_use4,end_ldrb_use4,4,name_ldrb_use4,5
    .word start_ldrb_nouse4,end_ldrb_nouse4,4,name_ldrb_nouse4,5
    .word start_ldrsh_use4,end_ldrsh_use4,4,name_ldrsh_use4,5
    .word start_ldr_chase4,end_ldr_chase4,4,name_ldr_chase4,5
    .word start_stm_ldm8,end_stm_ldm8,4,name_stm_ldm8,5
    .word start_call_bx,end_call_bx,4,name_call_bx,5
    .word start_call_mov,end_call_mov,4,name_call_mov,5
    .word start_ldr_pc,end_ldr_pc,4,name_ldr_pc,5
    .word start_shift_reg4,end_shift_reg4,4,name_shift_reg4,5
    .word start_never,end_never,4,name_never,5
    .word start_always,end_always,4,name_always,5
    .word start_alternate,end_alternate,4,name_alternate,5
    .word tstart_loop,tend_loop,4,tname_loop,5
name_loop: .asciz "loop"
name_add4: .asciz "add4"
name_not_taken4: .asciz "not_taken4"
name_taken4: .asciz "taken4"
name_mul8: .asciz "mul8"
name_mul16: .asciz "mul16"
name_mul24: .asciz "mul24"
name_mul32: .asciz "mul32"
name_mul_neg: .asciz "mul_neg"
name_mla8: .asciz "mla8"
name_umull8: .asciz "umull8"
name_umull32: .asciz "umull32"
name_umull_neg: .asciz "umull_neg"
name_smull_neg: .asciz "smull_neg"
name_ldr_use4: .asciz "ldr_use4"
name_ldr_nouse4: .asciz "ldr_nouse4"
name_ldrb_use4: .asciz "ldrb_use4"
name_ldrb_nouse4: .asciz "ldrb_nouse4"
name_ldrsh_use4: .asciz "ldrsh_use4"
name_ldr_chase4: .asciz "ldr_chase4"
name_stm_ldm8: .asciz "stm_ldm8"
name_call_bx: .asciz "call_bx"
name_call_mov: .asciz "call_mov"
name_ldr_pc: .asciz "ldr_pc"
name_shift_reg4: .asciz "shift_reg4"
name_never: .asciz "never"
name_always: .asciz "always"
name_alternate: .asciz "alternate"
tname_loop: .asciz "thumb_loop"
