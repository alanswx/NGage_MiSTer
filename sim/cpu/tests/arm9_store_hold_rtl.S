@ SPDX-License-Identifier: GPL-3.0-or-later
@ A store that waits one clock for the write buffer (arm925t_tlb,
@ READ_SAME). The D-TLB's buffers are read for the address in A and the
@ check a clock later is for the access in M. When W's store is held by
@ the full write buffer the check is W's again, and in the first clock of
@ the hold its entries were read for the instruction behind. If the
@ buffer took the store in that very clock, the check registered a miss
@ and the walker read the tables for a megabyte the TLB held: about every
@ 46th store of a stream bound by the bus on the whole core (found
@ 2026-12-04 with the SDRAM at the phone's pace).
@
@ Streams of stores to lines that are not in the cache (posted: W = 1, no
@ line is fetched), all in one megabyte the TLB holds, at every memory
@ latency from 0 to 13 clocks: a store a pass alone, with one and with two
@ instructions more, with a load of a cached word, and bursts of 24
@ stores. No stream may walk.
@ Results: SIG_DATA = D walks during the streams (0), + 4 = streams run.
@@ qemu: no
	.include "test.inc"
	.include "mmu.inc"
	.equ	BENCH_DWALKS, 0x50
	.equ	STREAM, 0x00500000
	.equ	LATENCIES, 14
	.text
	.arm
	.global	test_main

test_main:
	stmfd	sp!, {r4-r11, lr}
	bl	mmu_on
	ldr	r0, =TTB		@ the RAM cached and buffered: the code too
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
	mov	r10, #0			@ walks
	mov	r9, #0			@ streams
	mov	r8, #0			@ latency
latency:
	str	r8, [r11, #BENCH_LATENCY]
	.irp	s, s_plain, s_one, s_two, s_load, s_burst
	ldr	r5, =\s
	bl	stream
	.endr
	add	r8, r8, #1
	cmp	r8, #LATENCIES
	bne	latency
	mov	r0, #0
	str	r0, [r11, #BENCH_LATENCY]
	ldr	r0, =SIG_DATA
	str	r10, [r0]
	str	r9, [r0, #4]
	CHECK	r10, 0
	CHECK	r9, (5 * LATENCIES)
	ldmfd	sp!, {r4-r11, pc}
	.ltorg

@ r5 = the stream. The megabyte's entry is in the TLB and the word at r4
@ in the cache before the walks are read; r0 = the first line, r2 = 240
@ stores.
stream:
	stmfd	sp!, {lr}
	ldr	r0, =STREAM
	add	r4, r0, #0x8000
	ldr	r1, [r4]
	mov	r2, #240
	mov	r3, #0
	ldr	r6, [r11, #BENCH_DWALKS]
	mov	lr, pc
	mov	pc, r5
	ldr	r7, [r11, #BENCH_DWALKS]
	sub	r7, r7, r6
	add	r10, r10, r7
	add	r9, r9, #1
	ldmfd	sp!, {pc}
	.ltorg

	.balign	16
s_plain:
1:	str	r6, [r0], #16
	subs	r2, r2, #1
	bne	1b
	mov	pc, lr
	.balign	16
s_one:
1:	str	r6, [r0], #16
	add	r3, r3, #1
	subs	r2, r2, #1
	bne	1b
	mov	pc, lr
	.balign	16
s_two:
1:	str	r6, [r0], #16
	add	r3, r3, #1
	add	r3, r3, #1
	subs	r2, r2, #1
	bne	1b
	mov	pc, lr
	.balign	16
s_load:
1:	str	r6, [r0], #16
	ldr	r1, [r4]
	subs	r2, r2, #1
	bne	1b
	mov	pc, lr
	.balign	16
s_burst:
1:	.rept	24
	str	r6, [r0], #16
	.endr
	subs	r2, r2, #24
	bne	1b
	mov	pc, lr
