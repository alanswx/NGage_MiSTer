@ SPDX-License-Identifier: GPL-3.0-or-later
@ The branch behind a return (arm925t_core, TRAIN_HOLD). The predictor
@ takes one update a clock. A return by mov pc, lr or by a load of the PC
@ is learned at retirement, a branch when it finishes A, and the branch
@ two instructions behind a return finishes A in the clock the return
@ retires: "bl f; cmp r0, #0; bne ...", with the pipeline running freely.
@ Retirement's update went first and the branch's was dropped, every
@ time, so the branch was never learned. It waits a clock now.
@
@ Six calls, each followed by a compare and a taken branch, in two
@ forms: the callee returns by bx lr (learned in A, no meeting) and by
@ mov pc, lr (learned at retirement). On its eighth visit each form's
@ redirects are counted (the bench's registers 0x68 and 0x6C). The second
@ form has no more than the first; with the caches as built it had five
@ more (at the phone's setting the cycle account keeps the two apart).
@ Results: SIG_DATA = redirects with bx lr, + 4 = with mov pc, lr.
@@ qemu: no
	.include "test.inc"
	.include "mmu.inc"
	.equ	BENCH_REDIR_A, 0x68
	.equ	BENCH_REDIR_W, 0x6C
	.text
	.arm
	.global	test_main

	.macro	VISITS form, into
	mov	r8, #8
1:	ldr	r9, [r11, #BENCH_REDIR_A]
	ldr	r0, [r11, #BENCH_REDIR_W]
	add	r9, r9, r0
	bl	\form
	ldr	r10, [r11, #BENCH_REDIR_A]
	ldr	r0, [r11, #BENCH_REDIR_W]
	add	r10, r10, r0
	subs	r8, r8, #1
	bne	1b
	sub	\into, r10, r9
	.endm

	.macro	FORM name, callee
	.balign	16
\name:
	stmfd	sp!, {lr}
	mov	r3, #0
	.rept	6
	bl	\callee
	cmp	r3, #100
	bne	1f			@ taken: two instructions behind the return
	add	r3, r3, #64
1:
	.endr
	ldmfd	sp!, {pc}
	.endm

test_main:
	stmfd	sp!, {r4-r11, lr}
	bl	mmu_on
	ldr	r0, =TTB		@ the RAM cached and buffered
	ldr	r1, =0x00000c1e
	mov	r2, #16
1:	str	r1, [r0], #4
	add	r1, r1, #0x00100000
	subs	r2, r2, #1
	bne	1b
	SECT	r1, BENCH, 3, 0, 0
	SETL1	BENCH, r1
	TLBFLUSH
	mrc	p15, 0, r0, c1, c0, 0
	orr	r0, r0, #(CR_C | CR_W)
	orr	r0, r0, #CR_I
	mcr	p15, 0, r0, c1, c0, 0
	ldr	r11, =BENCH

	VISITS	by_bx, r7
	CHECK	r3, 6
	VISITS	by_mov, r10
	CHECK	r3, 6
	ldr	r0, =SIG_DATA
	str	r7, [r0]
	str	r10, [r0, #4]
	sub	r1, r10, r7
	CHECK	r1, 0
	ldmfd	sp!, {r4-r11, pc}
	.ltorg

	FORM	by_bx, f1
	FORM	by_mov, f2

	.balign	16
f1:	add	r3, r3, #1
	bx	lr
	.balign	16
f2:	add	r3, r3, #1
	mov	pc, lr
