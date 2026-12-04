@ SPDX-License-Identifier: GPL-3.0-or-later
@ A call through a pointer (arm925t_decode, LINK_CALL). ARMv4 code has no
@ BLX: it calls through a register or a table with "mov lr, pc" and a
@ write of the PC (mov pc, register; bx; ldr pc). The predictor knew BL
@ alone for a call, so the return from such a call took the return
@ stack's entry of the call around it, and that call's own return found
@ the stack one short. The firmware's kernel calls every executive
@ function this way. The instruction behind ARM's "mov lr, pc" that writes
@ the PC is a call now.
@
@ A routine called by BL makes six calls and returns by ldmfd with the
@ PC; its callees return by bx lr or mov pc, lr. The six calls are BL in
@ the first form of the routine and through a pointer in three more: by
@ mov pc, by bx and by a load of the PC. On its eighth visit each form's
@ redirects are counted (the bench's registers 0x68 and 0x6C: the
@ pipeline emptied from execute and from retirement). With everything
@ learned a form with pointers has no more of them than the form with BL
@ (the form by mov pc had six more, where the test then stopped).
@
@ What is not a call: "mov lr, pc; movs pc, lr", the kernel's way from its
@ dispatcher into user mode (the S form restores the CPSR and goes on at
@ the instruction behind it). Two more forms of the routine begin with
@ that pair, the first with LR set by an addition instead (the same
@ value, not the idiom): the form with mov lr, pc has no more redirects
@ than that one. Taken for a call it had its own address on the return
@ stack, and the routine's return went there.
@ Results: SIG_DATA = redirects in the form with BL, + 4 = by mov pc,
@ + 8 = by bx, + 12 = by a load of the PC, + 16 = behind add lr and
@ movs pc, + 20 = behind mov lr, pc and movs pc.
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
	ldr	r4, =f1
	ldr	r5, =f2
	adr	r6, table
	ldr	r0, [r6]		@ the table's line in the D-cache
	ldr	r0, [r6, #4]

	VISITS	by_bl, r7
	CHECK	r3, 6			@ the six callees ran
	ldr	r1, =SIG_DATA
	str	r7, [r1]
	VISITS	by_mov, r10
	CHECK	r3, 6
	ldr	r1, =SIG_DATA
	str	r10, [r1, #4]
	sub	r1, r10, r7
	CHECK	r1, 0
	VISITS	by_bx, r10
	CHECK	r3, 6
	ldr	r1, =SIG_DATA
	str	r10, [r1, #8]
	sub	r1, r10, r7
	CHECK	r1, 0
	VISITS	by_load, r10
	CHECK	r3, 6
	ldr	r1, =SIG_DATA
	str	r10, [r1, #12]
	sub	r1, r10, r7
	CHECK	r1, 0
	VISITS	switch_add, r7
	CHECK	r3, 6
	ldr	r1, =SIG_DATA
	str	r7, [r1, #16]
	VISITS	switch_mov, r10
	CHECK	r3, 6
	ldr	r1, =SIG_DATA
	str	r10, [r1, #20]
	sub	r1, r10, r7
	CHECK	r1, 0
	ldmfd	sp!, {r4-r11, pc}
	.ltorg

	.balign	16
table:	.word	f1, f2

	.balign	16
by_bl:
	stmfd	sp!, {lr}
	mov	r3, #0
	bl	f1
	bl	f2
	bl	f1
	bl	f2
	bl	f1
	bl	f2
	ldmfd	sp!, {pc}

	.balign	16
by_mov:
	stmfd	sp!, {lr}
	mov	r3, #0
	mov	lr, pc
	mov	pc, r4
	mov	lr, pc
	mov	pc, r5
	mov	lr, pc
	mov	pc, r4
	mov	lr, pc
	mov	pc, r5
	mov	lr, pc
	mov	pc, r4
	mov	lr, pc
	mov	pc, r5
	ldmfd	sp!, {pc}

	.balign	16
by_bx:
	stmfd	sp!, {lr}
	mov	r3, #0
	mov	lr, pc
	bx	r4
	mov	lr, pc
	bx	r5
	mov	lr, pc
	bx	r4
	mov	lr, pc
	bx	r5
	mov	lr, pc
	bx	r4
	mov	lr, pc
	bx	r5
	ldmfd	sp!, {pc}

	.balign	16
by_load:
	stmfd	sp!, {lr}
	mov	r3, #0
	mov	lr, pc
	ldr	pc, [r6]
	mov	lr, pc
	ldr	pc, [r6, #4]
	mov	lr, pc
	ldr	pc, [r6]
	mov	lr, pc
	ldr	pc, [r6, #4]
	mov	lr, pc
	ldr	pc, [r6]
	mov	lr, pc
	ldr	pc, [r6, #4]
	ldmfd	sp!, {pc}

	@ the mode stays as it is: the SPSR is given the CPSR first
	.macro	SWITCH name, how
	.balign	16
\name:
	stmfd	sp!, {lr}
	mov	r3, #0
	mrs	r0, cpsr
	msr	spsr_fsxc, r0
	\how				@ lr = the instruction behind the movs
	movs	pc, lr
	bl	f1
	bl	f2
	bl	f1
	bl	f2
	bl	f1
	bl	f2
	ldmfd	sp!, {pc}
	.endm
	SWITCH	switch_add, "add lr, pc, #0"
	SWITCH	switch_mov, "mov lr, pc"

	.balign	16
f1:	add	r3, r3, #1
	bx	lr
	.balign	16
f2:	add	r3, r3, #1
	mov	pc, lr
