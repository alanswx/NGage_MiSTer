@ SPDX-License-Identifier: GPL-3.0-or-later
@ The line behind a jump (arm925t_core, FILL_GATE). The ARM9 fetches two
@ words behind the instruction it executes, so a jump the pipeline had
@ not predicted costs the phone a fill of the following line only when
@ the jump is one of the last two words of its own line. This pipeline
@ fetches up to a dozen instructions ahead and filled the following line
@ behind every such jump (QDProbe's second sled: 42.5 clocks a stub on
@ the board against the phone's 20.6, 2026-12-04). With the phone's
@ setting a fill waits until the missing word is at most two instructions
@ behind execute.
@
@ Two sleds of 48 stubs, 32 bytes apart (every other line), made at run
@ time as QDProbe makes them. Each stub counts down and jumps to the next
@ by a register; the last returns. Stub A jumps in its third word, stub B
@ in its second:
@	A: subs r1, r1, #1; bxeq lr; add pc, pc, r2; nop
@	B: subs r1, r1, #1; addne pc, pc, r2; bx lr; nop
@ A pass over a sled with nothing of it in the I-cache, the lines counted
@ that the I-cache filled (the bench's register 0x60), less the same
@ count for a pass of one stub (the calling code's own lines are in
@ both). With the phone's setting sled B fills a line a stub and none
@ behind a jump: 47 more than one stub's, give or take the line behind
@ the last stub's return, which is its third word (96 without the gate).
@ Sled A may fill the line behind each stub but the last as well: 47 to
@ 94. How many it does goes by the memory's speed, because this pipeline
@ executes a line's first words while the rest of the line is still
@ arriving and the jump can be gone before the cache is free to look the
@ next line up: all of them at the bench's latencies 0 and 1 and at the
@ phone's SDRAM pace on the system bench (`make -C sim dfill`, sa), none
@ at 3 and more. With the caches as built the gate is off and the counts
@ are recorded only.
@ Results: SIG_DATA = sled A's lines, + 4 = sled B's, + 8 = the setting.
@@ qemu: no
	.include "test.inc"
	.include "mmu.inc"
	.equ	BENCH_IFILLS, 0x60
	.equ	BENCH_PHONE, 0x64
	.equ	SLED_A, 0x00500000
	.equ	SLED_B, 0x00510000
	.equ	STUBS, 48
	.equ	STRIDE, 32
	.text
	.arm
	.global	test_main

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

	@ the sleds: a stub every STRIDE bytes, zeros (andeq r0, r0, r0) between
	ldr	r0, =SLED_A
	adr	r1, stub_a
	bl	make
	ldr	r0, =SLED_B
	adr	r1, stub_b
	bl	make
	mov	r0, #0
	mcr	p15, 0, r0, c7, c10, 0		@ the stubs out of the D-cache
	mcr	p15, 0, r0, c7, c10, 4		@ and out of the write buffer

	ldr	r5, =SLED_A
	ldr	r6, =(STRIDE - 16)
	mov	r7, #STUBS
	bl	pass
	mov	r8, r0
	mov	r7, #1
	bl	pass
	sub	r8, r8, r0
	ldr	r5, =SLED_B
	ldr	r6, =(STRIDE - 12)
	mov	r7, #STUBS
	bl	pass
	mov	r9, r0
	mov	r7, #1
	bl	pass
	sub	r9, r9, r0
	ldr	r10, [r11, #BENCH_PHONE]
	ldr	r0, =SIG_DATA
	str	r8, [r0]
	str	r9, [r0, #4]
	str	r10, [r0, #8]
	cmp	r10, #1
	bne	done
	sub	r0, r9, #(STUBS - 2)		@ sled B: 46 to 48
	cmp	r0, #2
	movhi	r3, #1
	movls	r3, #0
	CHECK	r3, 0
	sub	r0, r8, #(STUBS - 1)		@ sled A: 47 to 94
	cmp	r0, #(STUBS - 1)
	movhi	r3, #1
	movls	r3, #0
	CHECK	r3, 0
done:
	ldmfd	sp!, {r4-r11, pc}
	.ltorg

@ r0 = the sled, r1 = its stub's four words. r2, r3, r4 used.
make:
	mov	r2, #STUBS
1:	ldmia	r1, {r3, r4}
	str	r3, [r0]
	str	r4, [r0, #4]
	ldr	r3, [r1, #8]
	ldr	r4, [r1, #12]
	str	r3, [r0, #8]
	str	r4, [r0, #12]
	mov	r3, #0
	mov	r4, #16
2:	str	r3, [r0, r4]
	add	r4, r4, #4
	cmp	r4, #STRIDE
	blo	2b
	add	r0, r0, #STRIDE
	subs	r2, r2, #1
	bne	1b
	mov	pc, lr

@ r5 = the sled, r6 = the stubs' offset, r7 = stubs to run: one pass
@ behind an invalidation of the I-cache; returns r0 = the lines filled
@ from there to the return, this routine's own among them.
	.balign	16
pass:
	stmfd	sp!, {r4, lr}
	ldr	r4, [r11, #BENCH_IFILLS]
	mov	r0, #0
	mcr	p15, 0, r0, c7, c5, 0		@ invalidate the I-cache
	mov	r1, r7
	mov	r2, r6
	mov	lr, pc
	mov	pc, r5
	ldr	r0, [r11, #BENCH_IFILLS]
	sub	r0, r0, r4
	ldmfd	sp!, {r4, pc}

	.balign	16
stub_a:
	subs	r1, r1, #1
	bxeq	lr
	add	pc, pc, r2
	nop
stub_b:
	subs	r1, r1, #1
	addne	pc, pc, r2
	bx	lr
	nop
