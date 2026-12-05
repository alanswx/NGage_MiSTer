@ SPDX-License-Identifier: GPL-3.0-or-later
@ The phone's 64 TLB entries (arm925t_tlb, TLB_64). The ARM925T has a TLB
@ of 64 entries a side, fully associative, for pages of every size, and
@ replaces at random: QDProbe on the phone walks for none of 64 pages
@ used by turns, for 3 % of the accesses with 65, 37 % with 80, 80 % with
@ 128, which are the rates of a random choice among 64. This core's
@ buffers hold 512 small pages and 64 sections; with the phone's setting
@ they are kept to 64 entries between them, the entry to go taken by a
@ shift register.
@
@ Pages by turns from empty TLBs, a warm-up pass and then 16 passes
@ counted (the bench's walk counters):
@   * 56 data pages (with the test's own sections under 64): no walk;
@   * 80 data pages: 1,280 accesses, 474 walks by a random choice (444 to
@     498 in 200 trials); the test asks 380 to 570;
@   * two sections with one row of the section buffer by turns, 200
@     times (each puts the other out, a walk an access at either setting),
@     then the 56 pages without an invalidation between: no walk. The
@     slot of an entry that its own buffer put out goes to the entry that
@     took its place; if it were lost, or kept pointing at the row, the
@     56 pages would no longer fit or would be dropped for nothing;
@   * small pages and sections together, 28 and 28: no walk; 40 and 40:
@     the same 380 to 570. The 64 are counted over all the buffers;
@   * 56 and 80 code pages, a call of a stub in each: the same.
@ With the caches as built nothing is limited and no pass may walk (but
@ the two sections).
@ Results: SIG_DATA = walks for 56 data pages, + 4 = 80, + 8 = 56 behind
@ the two sections, + 12 = 28 and 28, + 16 = 40 and 40, + 20 = 56 code
@ pages, + 24 = 80, + 28 = the setting.
@@ qemu: no
	.include "test.inc"
	.include "mmu.inc"
	.equ	BENCH_DWALKS, 0x50
	.equ	BENCH_IWALKS, 0x58
	.equ	BENCH_PHONE, 0x64
	.equ	COARSE, L2_AREA			@ two coarse tables, 1 KB each
	.equ	DATA_VA, 0x30000000		@ small pages, one megabyte
	.equ	CODE_VA, 0x31000000
	.equ	SECT_VA, 0x41000000		@ sections, rows 16 and up of the buffer
	.equ	TWIN_A, 0x43C00000		@ two sections with row 60
	.equ	TWIN_B, 0x47C00000
	.equ	DATA_PA, 0x00400000
	.equ	CODE_PA, 0x00410000
	.equ	PASSES, 16
	.equ	LOW, 380
	.equ	HIGH, 570
	.text
	.arm
	.global	test_main

	@ r0 (walks) must be LOW to HIGH with the phone's setting (r4 = 1), 0 without
	.macro	LIMITED
	cmp	r4, #1
	bne	8f
	sub	r0, r0, #LOW
	cmp	r0, #(HIGH - LOW)
	movhi	r0, #1
	movls	r0, #0
8:	CHECK	r0, 0
	.endm

test_main:
	stmfd	sp!, {r4-r11, lr}
	bl	mmu_on
	SECT	r1, BENCH, 3, 0, 0
	SETL1	BENCH, r1
	@ 128 small pages of data and of code (AP 11 in every subpage,
	@ uncached): the data on sixteen pages of memory, the code all on one
	ldr	r0, =COARSE
	mov	r2, #0
1:	and	r3, r2, #15
	ldr	r1, =(DATA_PA | 0xFF2)
	add	r1, r1, r3, lsl #12
	str	r1, [r0, r2, lsl #2]
	ldr	r1, =(CODE_PA | 0xFF2)
	add	r3, r0, #0x400
	str	r1, [r3, r2, lsl #2]
	add	r2, r2, #1
	cmp	r2, #128
	bne	1b
	ldr	r1, =(COARSE | 0x10 | 1)
	SETL1	DATA_VA, r1
	ldr	r1, =((COARSE + 0x400) | 0x10 | 1)
	SETL1	CODE_VA, r1
	@ 40 sections, and the two with one row; all on the data's megabyte
	SECT	r1, DATA_PA, 3, 0, 0
	ldr	r0, =(TTB + ((SECT_VA >> 20) << 2))
	mov	r2, #40
1:	str	r1, [r0], #4
	subs	r2, r2, #1
	bne	1b
	SETL1	TWIN_A, r1
	SETL1	TWIN_B, r1
	@ the stub, on the code's page
	ldr	r0, =stub
	ldr	r1, =stub_end
	ldr	r2, =CODE_PA
2:	ldr	r3, [r0], #4
	str	r3, [r2], #4
	cmp	r0, r1
	blo	2b
	TLBFLUSH

	ldr	r4, =BENCH
	ldr	r4, [r4, #BENCH_PHONE]
	ldr	r5, =SIG_DATA
	str	r4, [r5, #28]

	TLBFLUSH
	mov	r0, #56				@ 56 data pages
	adr	r1, d_passes
	mov	r2, #BENCH_DWALKS
	ldr	r3, =DATA_VA
	bl	measure
	str	r0, [r5, #0]
	CHECK	r0, 0
	TLBFLUSH
	mov	r0, #80				@ 80
	adr	r1, d_passes
	mov	r2, #BENCH_DWALKS
	ldr	r3, =DATA_VA
	bl	measure
	str	r0, [r5, #4]
	LIMITED

	TLBFLUSH
	ldr	r0, =TWIN_A			@ the two sections of one row
	ldr	r1, =TWIN_B
	mov	r2, #200
1:	ldr	r3, [r0]
	ldr	r3, [r1]
	subs	r2, r2, #1
	bne	1b
	mov	r0, #56				@ and 56 data pages behind them
	adr	r1, d_passes
	mov	r2, #BENCH_DWALKS
	ldr	r3, =DATA_VA
	bl	measure
	str	r0, [r5, #8]
	CHECK	r0, 0

	TLBFLUSH
	mov	r0, #28				@ 28 small pages and 28 sections
	adr	r1, m_passes
	mov	r2, #BENCH_DWALKS
	ldr	r3, =DATA_VA
	bl	measure
	str	r0, [r5, #12]
	CHECK	r0, 0
	TLBFLUSH
	mov	r0, #40				@ 40 and 40
	adr	r1, m_passes
	mov	r2, #BENCH_DWALKS
	ldr	r3, =DATA_VA
	bl	measure
	str	r0, [r5, #16]
	LIMITED

	TLBFLUSH
	mov	r0, #56				@ 56 code pages
	adr	r1, i_passes
	mov	r2, #BENCH_IWALKS
	ldr	r3, =CODE_VA
	bl	measure
	str	r0, [r5, #20]
	CHECK	r0, 0
	TLBFLUSH
	mov	r0, #80				@ 80
	adr	r1, i_passes
	mov	r2, #BENCH_IWALKS
	ldr	r3, =CODE_VA
	bl	measure
	str	r0, [r5, #24]
	LIMITED
	NOABT
	ldmfd	sp!, {r4-r11, pc}
	.ltorg

@ r0 = N, r1 = the pass routine, r2 = the bench's walk counter, r3 = the
@ first small page. One warm-up pass, then PASSES passes counted; returns
@ r0 = walks in them. Between the two counter reads the data side touches
@ nothing but the pages (no literal: the code's section has the bench's
@ row of the section buffer, and the two would walk by turns).
measure:
	stmfd	sp!, {r4-r11, lr}
	mov	r11, r0
	mov	r8, r1
	mov	r7, r2
	mov	r9, r3
	ldr	r5, =SECT_VA
	ldr	r4, =BENCH
	mov	r10, #1
	mov	lr, pc
	mov	pc, r8
	ldr	r3, [r4, r7]
	mov	r10, #PASSES
	mov	lr, pc
	mov	pc, r8
	ldr	r0, [r4, r7]
	sub	r0, r0, r3
	ldmfd	sp!, {r4-r11, pc}
	.ltorg

@ r10 passes over r11 data pages from r9: a load from each
d_passes:
1:	mov	r6, r9
	mov	ip, r11
2:	ldr	r1, [r6]
	add	r6, r6, #0x1000
	subs	ip, ip, #1
	bne	2b
	subs	r10, r10, #1
	bne	1b
	mov	pc, lr

@ r10 passes over r11 small pages from r9 and r11 sections from r5, one
@ of each by turns
m_passes:
1:	mov	r6, r9
	mov	r2, r5
	mov	ip, r11
2:	ldr	r1, [r6]
	ldr	r1, [r2]
	add	r6, r6, #0x1000
	add	r2, r2, #0x00100000
	subs	ip, ip, #1
	bne	2b
	subs	r10, r10, #1
	bne	1b
	mov	pc, lr

@ r10 passes over r11 code pages from r9: a call of the stub in each (it
@ leaves r3 and the registers above it alone)
i_passes:
	stmfd	sp!, {lr}
1:	mov	r6, r9
	mov	ip, r11
2:	mov	lr, pc
	mov	pc, r6
	add	r6, r6, #0x1000
	subs	ip, ip, #1
	bne	2b
	subs	r10, r10, #1
	bne	1b
	ldmfd	sp!, {pc}

@ Position-independent; the padding keeps the fetches that run on past
@ the return inside the page.
stub:
	eor	r2, r2, r1
	add	r1, r1, r2, ror #11
	mov	pc, lr
	.rept	12
	mov	r0, r0
	.endr
stub_end:
