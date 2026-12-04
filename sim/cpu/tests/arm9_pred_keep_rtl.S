@ SPDX-License-Identifier: GPL-3.0-or-later
@ What the predictor keeps (arm925t_core, PRED_KEEP). Until 2026-12-04 a
@ write of the SPSR, an MSR that changes the mode and every coprocessor
@ write emptied the branch predictor and its return stack. The firmware's
@ kernel does all three around every call into it, so the code behind
@ each call learned its branches and returns again, at this pipeline's 7
@ clocks for each one it had not seen.
@
@ A window of four calls and their returns, timed by the bench's clock
@ counter on its sixth visit: alone, behind a write of the SPSR, behind a
@ change of mode and back, and behind a write of the domain register. The
@ three may take what the serial instruction itself costs this pipeline
@ (a refetch) more than the window alone, not the eight transfers'
@ relearning: at most 24 clocks more for one serial instruction and 40
@ for the two mode changes (it was 70 and more).
@ Results: SIG_DATA = the window alone, + 4, + 8, + 12 = behind each.
@@ qemu: no
	.include "test.inc"
	.include "mmu.inc"
	.text
	.arm
	.global	test_main

	.macro	WINDOW name, serial:vararg
w_\name:
	mov	r9, lr
	mov	r8, #6
1:	ldr	r6, [r11, #BENCH_CYCLES]
	\serial
	bl	f1
	bl	f2
	bl	f3
	bl	f4
	ldr	r7, [r11, #BENCH_CYCLES]
	subs	r8, r8, #1
	bne	1b
	sub	r0, r7, r6
	mov	pc, r9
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
	mrs	r4, cpsr
	mov	r5, #1			@ the domain register's value (mmu_on)
	ldr	r10, =SIG_DATA
	.irp	w, alone, spsr, mode, dacr
	bl	w_\w
	str	r0, [r10], #4
	.endr
	ldr	r10, =SIG_DATA
	ldr	r0, [r10]
	ldr	r1, [r10, #4]
	sub	r1, r1, r0
	cmp	r1, #24
	movgt	r3, #1
	movle	r3, #0
	CHECK	r3, 0
	ldr	r1, [r10, #8]
	sub	r1, r1, r0
	cmp	r1, #40
	movgt	r3, #1
	movle	r3, #0
	CHECK	r3, 0
	ldr	r1, [r10, #12]
	sub	r1, r1, r0
	cmp	r1, #24
	movgt	r3, #1
	movle	r3, #0
	CHECK	r3, 0
	ldmfd	sp!, {r4-r11, pc}
	.ltorg

	.balign	16
	WINDOW	alone, mov r0, r0
	.balign	16
	WINDOW	spsr, msr spsr_fc, r4
	.balign	16
w_mode:
	mov	r9, lr
	mov	r8, #6
1:	ldr	r6, [r11, #BENCH_CYCLES]
	msr	cpsr_c, #0xdb		@ Undefined mode, as the kernel's scheduler
	msr	cpsr_c, #0xd3		@ and back
	bl	f1
	bl	f2
	bl	f3
	bl	f4
	ldr	r7, [r11, #BENCH_CYCLES]
	subs	r8, r8, #1
	bne	1b
	sub	r0, r7, r6
	mov	pc, r9
	.balign	16
	WINDOW	dacr, mcr p15, 0, r5, c3, c0, 0

	.balign	16
f1:	bx	lr
	.balign	16
f2:	bx	lr
	.balign	16
f3:	bx	lr
	.balign	16
f4:	bx	lr
