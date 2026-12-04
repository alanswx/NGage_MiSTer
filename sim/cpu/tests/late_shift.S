@ SPDX-License-Identifier: GPL-3.0-or-later
@ A plain shift (arm925t_decode, LATE_SHIFT): MOV with a shift by a
@ constant and no flags takes its Rm late and is shifted in A, by a
@ shifter of A's own. Every kind of shift by a set of amounts, of three
@ values, each with the value coming from the instruction ahead (an
@ addition), from a load ahead, from two instructions ahead and from the
@ register file, against the same shift by a register (which S does).
@ Then what a plain shift must leave alone: the flags, its register when
@ its condition fails; a shift of its own result; and the forms that are
@ not plain shifts beside it (with S, RRX, by a register).
@ Results: SIG_DATA = the shifts compared.
	.include "test.inc"
	.text
	.arm
	.global	test_main

	@ r4 = the value, r5 = 0, r9 = the count, r3 = the differences so far;
	@ \op #\n against \op by r6
	.macro	ONE op, n
	mov	r6, #\n
	mov	r7, r4, \op r6		@ the reference: by a register
	add	r0, r4, r5		@ from the instruction ahead
	mov	r1, r0, \op #\n
	eor	r1, r1, r7
	orr	r3, r3, r1
	ldr	r0, [r8]		@ from a load ahead
	mov	r1, r0, \op #\n
	eor	r1, r1, r7
	orr	r3, r3, r1
	add	r0, r4, r5		@ from two ahead
	add	r2, r5, #1
	mov	r1, r0, \op #\n
	eor	r1, r1, r7
	orr	r3, r3, r1
	mov	r1, r4, \op #\n	@ from the register file
	eor	r1, r1, r7
	orr	r3, r3, r1
	add	r9, r9, #4
	.endm

test_main:
	stmfd	sp!, {r4-r11, lr}
	mov	r5, #0
	mov	r9, #0
	mov	r3, #0
	ldr	r10, =values
	mov	r11, #3
	b	again
	.ltorg
again:	ldr	r4, [r10], #4
	mov	r8, r10
	sub	r8, r8, #4		@ r8 = where the value is
	ONE	lsl, 1
	ONE	lsl, 2
	ONE	lsl, 7
	ONE	lsl, 8
	ONE	lsl, 15
	ONE	lsl, 16
	ONE	lsl, 24
	ONE	lsl, 31
	ONE	lsr, 1
	ONE	lsr, 2
	ONE	lsr, 7
	ONE	lsr, 8
	ONE	lsr, 15
	ONE	lsr, 16
	ONE	lsr, 24
	ONE	lsr, 31
	ONE	lsr, 32
	ONE	asr, 1
	ONE	asr, 2
	ONE	asr, 7
	ONE	asr, 8
	ONE	asr, 15
	ONE	asr, 16
	ONE	asr, 24
	ONE	asr, 31
	ONE	asr, 32
	ONE	ror, 1
	ONE	ror, 2
	ONE	ror, 7
	ONE	ror, 8
	ONE	ror, 15
	ONE	ror, 16
	ONE	ror, 24
	ONE	ror, 31
	subs	r11, r11, #1
	bne	again
	ldr	r0, =SIG_DATA
	str	r9, [r0]
	CHECK	r3, 0			@ no shift differed
	CHECK	r9, 408

	@ the flags stay
	ldr	r4, =0x80000001
	mov	r0, #0
	cmp	r0, #0			@ Z and C set, N and V clear
	add	r1, r4, r5
	mov	r2, r1, lsl #1		@ shifts the top bit out: C must not change
	mrs	r3, cpsr
	mov	r3, r3, lsr #28
	CHECK	r3, 0x6
	CHECK	r2, 0x00000002
	@ the condition fails: the register stays
	mov	r2, #0x55
	cmp	r0, #0
	add	r1, r4, r5
	movne	r2, r1, lsr #4
	CHECK	r2, 0x55
	moveq	r2, r1, lsr #4
	CHECK	r2, 0x08000000
	@ a shift of its own result, three times
	add	r1, r4, r5
	mov	r1, r1, lsr #4
	mov	r1, r1, lsl #4
	mov	r1, r1, asr #2
	CHECK	r1, 0xe0000000
	@ a plain shift into a shifted operand, an index and a store
	add	r1, r4, r5
	mov	r2, r1, lsr #28
	add	r3, r5, r2, lsl #2
	CHECK	r3, 0x20
	ldr	r6, =values
	add	r1, r5, #4
	mov	r2, r1, lsr #2
	ldr	r3, [r6, r2, lsl #2]
	CHECK	r3, 0x12345678
	@ the forms beside it: with S, RRX, by a register
	add	r1, r4, r5
	movs	r2, r1, lsl #1
	mrs	r3, cpsr
	mov	r3, r3, lsr #28
	CHECK	r3, 0x2			@ C from the bit shifted out, Z clear
	CHECK	r2, 0x00000002
	add	r1, r4, r5
	mov	r2, r1, rrx		@ C is set: it comes in at the top
	CHECK	r2, 0xc0000000
	mov	r6, #4
	add	r1, r4, r5
	mov	r2, r1, lsr r6
	CHECK	r2, 0x08000000
	ldmfd	sp!, {r4-r11, pc}
	.ltorg
values:	.word	0x80000001, 0x12345678, 0xffffffff
