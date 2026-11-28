@ SPDX-License-Identifier: GPL-3.0-or-later
@ Failed register lists must retire once, with no access or writeback.
	.include "test.inc"
	.syntax unified
	.text
	.arm
	.global test_main

	.macro conditional_list cond
	mov r2, #0
	mov r5, #3
	mov r6, #4
	mov r10, r8
	msr cpsr_f, r11
	mov\cond r2, #1
	nop
	ldmia\cond r10!, {r5,r6}
	add r3, r8, r2, lsl #3
	CHECKR r10, r3
	add r3, r2, #3
	CHECKR r5, r3
	add r3, r2, #4
	CHECKR r6, r3
	add r10, r8, #16
	msr cpsr_f, r11
	nop
	nop
	stmdb\cond r10!, {r5,r6}
	sub r3, r8, r2, lsl #3
	add r3, r3, #16
	CHECKR r10, r3
	.endm

test_main:
	stmfd sp!, {r4-r11,lr}
	ldr r8, =SCRATCH
	mov r0, #4
	mov r1, #5
	stmia r8, {r0-r1}
	mov r11, #0
1:
	.irp cond,eq,ne,cs,cc,mi,pl,vs,vc,hi,ls,ge,lt,gt,le,al
	conditional_list \cond
	.endr
	adds r11, r11, #0x10000000
	bcc 1b

	mov r10, r8
	mov r2, #0
	cmp r2, #1
	cmpeq r2, r2			@ failed flag writer
	ldmiaeq r10!, {r5,r6}
	CHECKR r10, r8
	cmp r2, #1
	cmpne r2, r2			@ successful flag writer in front of the list
	ldmiaeq r10!, {r5,r6}
	add r3, r8, #8
	CHECKR r10, r3

	ldr r10, =NOWHERE
	mov r4, #42
	mov r5, #17
	mov r6, #9
	cmp r8, r8
	ldmiane r10!, {r4-r6,pc}^
	stmdbne r10!, {r4-r6}
	CHECK r4, 42
	CHECK r5, 17
	CHECK r6, 9
	CHECK r10, NOWHERE

	@ The long, always-failed path has a deterministic whole-guest cycle count.
	mov r9, #1024
1:	cmp r8, r8
	nop
	nop
	ldmiane r10!, {r4-r7}
	stmdbne r10!, {r4-r7}
	subs r9, r9, #1
	bne 1b
	CHECK r10, NOWHERE
	ldmfd sp!, {r4-r11,pc}
	.ltorg
