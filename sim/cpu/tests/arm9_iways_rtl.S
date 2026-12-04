@ SPDX-License-Identifier: GPL-3.0-or-later
@ Three lines of one I-cache set, used in turn (arm925t_cache_tag_ram,
@ VICTIM_RANDOM). The cache has two ways. With the way to replace named by
@ an LRU bit every one of the three misses, each line being the one put
@ out just before; the phone's I-cache misses two times in three (QDProbe's
@ j.ways rows: 23.7 clocks a stub for three stubs 8 KB apart, which is 0.7
@ fills a stub), as a replacement by chance does. This cache takes the way
@ from a shift register that steps at every fill.
@
@ Three stubs 32 KB apart (one set at either cache size), each a
@ countdown and a jump to the next in its second word (so that with the
@ phone's setting no line behind it is fetched, arm925t_core FILL_GATE),
@ 600 turns; the lines the I-cache fills are counted (the bench's
@ register 0x60). By chance 400; with the phone's setting the test asks
@ 330 to 470 (600 with the LRU bit). Two stubs 32 KB apart fit the two
@ ways and fill nothing more once they are in. With the caches as built
@ the lines behind the jumps are filled as well and the counts are
@ recorded only.
@ Results: SIG_DATA = fills for three stubs, + 4 = for two, + 8 = the setting.
@@ qemu: no
	.include "test.inc"
	.include "mmu.inc"
	.equ	BENCH_IFILLS, 0x60
	.equ	BENCH_PHONE, 0x64
	.equ	STUBS, 0x00500000
	.equ	APART, 0x8000
	.equ	TURNS, 600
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

	@ stub n at STUBS + n * APART:  subs r1, r1, #1 / movne pc, r(4 + n) / bx lr
	@ with r4, r5, r6 = the stub each one goes to
	ldr	r0, =STUBS
	mov	r2, #0
1:	ldr	r3, =0xE2511001			@ subs r1, r1, #1
	str	r3, [r0]
	ldr	r3, =0x11A0F004			@ movne pc, r4
	add	r3, r3, r2
	str	r3, [r0, #4]
	ldr	r3, =0xE12FFF1E			@ bx lr
	str	r3, [r0, #8]
	mov	r3, #0
	str	r3, [r0, #12]
	add	r0, r0, #APART
	add	r2, r2, #1
	cmp	r2, #3
	bne	1b
	mov	r0, #0
	mcr	p15, 0, r0, c7, c10, 0		@ the stubs out of the D-cache
	mcr	p15, 0, r0, c7, c10, 4		@ and out of the write buffer

	@ three in turn: 0 -> 1 -> 2 -> 0
	ldr	r4, =(STUBS + APART)
	ldr	r5, =(STUBS + 2 * APART)
	ldr	r6, =STUBS
	bl	turns
	mov	r8, r0
	@ two in turn: 0 -> 1 -> 0
	ldr	r4, =(STUBS + APART)
	ldr	r5, =STUBS
	bl	turns
	mov	r9, r0
	ldr	r10, [r11, #BENCH_PHONE]
	ldr	r0, =SIG_DATA
	str	r8, [r0]
	str	r9, [r0, #4]
	str	r10, [r0, #8]
	cmp	r10, #1
	bne	done
	ldr	r0, =330
	sub	r0, r8, r0
	cmp	r0, #140
	movhi	r3, #1
	movls	r3, #0
	CHECK	r3, 0
	cmp	r9, #4
	movhi	r3, #1
	movls	r3, #0
	CHECK	r3, 0
done:
	ldmfd	sp!, {r4-r11, pc}
	.ltorg

@ TURNS stubs from stub 0; returns r0 = the lines filled meanwhile.
	.balign	16
turns:
	stmfd	sp!, {r7, lr}
	mov	r1, #8				@ the stubs in the cache as far as they fit
	ldr	r7, =STUBS
	mov	lr, pc
	mov	pc, r7
	ldr	r7, [r11, #BENCH_IFILLS]
	ldr	r1, =TURNS
	ldr	r0, =STUBS
	mov	lr, pc
	mov	pc, r0
	ldr	r0, [r11, #BENCH_IFILLS]
	sub	r0, r0, r7
	ldmfd	sp!, {r7, pc}
	.ltorg
