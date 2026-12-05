@ SPDX-License-Identifier: GPL-3.0-or-later
@ More pages than the phone's TLB holds, in use as a program uses them
@ (arm925t_tlb, TLB_64): 96 pages of data, cached and bufferable, each on
@ memory of its own, and 96 pages of code, cached, each with a routine
@ that returns its own page's number. Pages are taken by a shift
@ register's choice: a word is stored (the page's own value, so that a
@ line is dirty and the write buffer in use), another page's word is
@ loaded and compared with what that page must hold, a third page's
@ routine is called and its answer compared, and every eighth turn a
@ block of four words is stored and loaded back across a line's end.
@ With the phone's setting an entry is dropped for most of the walks
@ (64 of 192 pages are held at a time); a dropped entry must cost a walk
@ and nothing else: no wrong word, no wrong routine, no abort.
@ arm9_tlb64_rtl counts the walks; this test holds what the pages hold.
@ Results: SIG_DATA = turns done, + 4 = D walks, + 8 = I walks, + 12 = the
@ setting.
@@ qemu: no
	.include "test.inc"
	.include "mmu.inc"
	.equ	BENCH_DWALKS, 0x50
	.equ	BENCH_IWALKS, 0x58
	.equ	BENCH_PHONE, 0x64
	.equ	COARSE, L2_AREA			@ two coarse tables, 1 KB each
	.equ	DATA_VA, 0x30000000
	.equ	CODE_VA, 0x31000000
	.equ	DATA_PA, 0x00400000		@ 96 pages
	.equ	CODE_PA, 0x00500000		@ 96 pages
	.equ	PAGES, 96
	.equ	TURNS, 3000
	.text
	.arm
	.global	test_main

	@ r0 = the next choice of page, 0 to PAGES - 1 (r8 = the shift register; r1 used)
	.macro	CHOOSE
	movs	r8, r8, lsr #1
	eorcs	r8, r8, r9
	and	r0, r8, #0x7F
	cmp	r0, #PAGES
	subhs	r0, r0, #PAGES
	.endm

test_main:
	stmfd	sp!, {r4-r11, lr}
	bl	mmu_on
	SECT	r1, BENCH, 3, 0, 0
	SETL1	BENCH, r1
	@ the pages: data cached and bufferable, code cached; AP 11
	ldr	r0, =COARSE
	mov	r2, #0
1:	ldr	r1, =(DATA_PA | 0xFFE)
	add	r1, r1, r2, lsl #12
	str	r1, [r0, r2, lsl #2]
	ldr	r1, =(CODE_PA | 0xFFA)
	add	r1, r1, r2, lsl #12
	add	r3, r0, #0x400
	str	r1, [r3, r2, lsl #2]
	add	r2, r2, #1
	cmp	r2, #PAGES
	bne	1b
	ldr	r1, =(COARSE | 0x10 | 1)
	SETL1	DATA_VA, r1
	ldr	r1, =((COARSE + 0x400) | 0x10 | 1)
	SETL1	CODE_VA, r1
	@ each data page's words hold its number in the top byte and the word's
	@ offset below; each code page has a routine at an offset of its own
	@ (four lines on from the page before's) that returns the page's number
	@ (through the memory's own addresses, before the caches are on)
	mov	r2, #0
2:	ldr	r0, =DATA_PA
	add	r0, r0, r2, lsl #12
	mov	r3, #0
3:	orr	r1, r3, r2, lsl #24
	str	r1, [r0, r3]
	add	r3, r3, #4
	cmp	r3, #0x1000
	bne	3b
	ldr	r0, =CODE_PA
	add	r0, r0, r2, lsl #12
	and	r3, r2, #31
	add	r0, r0, r3, lsl #6
	ldr	r1, =0xE3A00000			@ mov r0, #page
	orr	r1, r1, r2
	str	r1, [r0]
	ldr	r1, =0xE2800C01			@ add r0, r0, #0x100
	str	r1, [r0, #4]
	ldr	r1, =0xE1A0F00E			@ mov pc, lr
	str	r1, [r0, #8]
	mov	r1, #0
	mov	r3, #12
4:	str	r1, [r0, r3]			@ padding: the fetches past the return
	add	r3, r3, #4
	cmp	r3, #64
	bne	4b
	add	r2, r2, #1
	cmp	r2, #PAGES
	bne	2b
	TLBFLUSH
	mrc	p15, 0, r0, c1, c0, 0
	orr	r0, r0, #(CR_C | CR_W)
	orr	r0, r0, #CR_I
	mcr	p15, 0, r0, c1, c0, 0

	ldr	r11, =BENCH
	ldr	r4, [r11, #BENCH_DWALKS]
	ldr	r5, [r11, #BENCH_IWALKS]
	ldr	r8, =0xACE1
	ldr	r9, =0xB400
	ldr	r10, =DATA_VA
	mov	r7, #0				@ turns
turn:
	@ a store of the word's own value: page r0, offset from the register
	CHOOSE
	and	r2, r8, #0xFC0
	orr	r2, r2, #0x8
	orr	r1, r2, r0, lsl #24
	add	r3, r10, r0, lsl #12
	str	r1, [r3, r2]
	@ a load from another page, compared
	CHOOSE
	mov	r2, r8, lsr #4
	and	r2, r2, #0xFF0
	orr	r2, r2, #0x4
	add	r3, r10, r0, lsl #12
	ldr	r1, [r3, r2]
	orr	r3, r2, r0, lsl #24
	cmp	r1, r3
	bne	wrong
	@ a call into a third page
	CHOOSE
	mov	r6, r0
	ldr	r3, =CODE_VA
	add	r3, r3, r0, lsl #12
	and	r2, r0, #31
	add	r3, r3, r2, lsl #6
	mov	lr, pc
	mov	pc, r3
	sub	r0, r0, #0x100
	cmp	r0, r6
	bne	wrong
	@ every eighth turn four words across a line's end, stored and loaded
	tst	r7, #7
	bne	5f
	CHOOSE
	and	r2, r8, #0xF00
	orr	r2, r2, #0x38
	add	r3, r10, r0, lsl #12
	add	r3, r3, r2
	orr	r1, r2, r0, lsl #24
	add	r6, r1, #4
	add	r12, r1, #8
	add	lr, r1, #12
	stmia	r3, {r1, r6, r12, lr}
	ldmia	r3, {r0, r2, r6, r12}
	cmp	r0, r1
	addeq	r1, r1, #4
	cmpeq	r2, r1
	addeq	r1, r1, #4
	cmpeq	r6, r1
	addeq	r1, r1, #4
	cmpeq	r12, r1
	bne	wrong
5:	add	r7, r7, #1
	ldr	r0, =TURNS
	cmp	r7, r0
	bne	turn

	ldr	r0, [r11, #BENCH_DWALKS]
	sub	r4, r0, r4
	ldr	r0, [r11, #BENCH_IWALKS]
	sub	r5, r0, r5
	ldr	r6, [r11, #BENCH_PHONE]
	ldr	r0, =SIG_DATA
	str	r7, [r0, #0]
	str	r4, [r0, #4]
	str	r5, [r0, #8]
	str	r6, [r0, #12]
	NOABT
	@ every page's words once more, through the memory's own addresses
	@ (the caches' dirty lines written back first)
	mrc	p15, 0, r0, c1, c0, 0
	bic	r0, r0, #(CR_C | CR_W)
	bic	r0, r0, #CR_I
	mov	r1, #0
	mcr	p15, 0, r1, c7, c10, 0		@ clean the D-cache
	mcr	p15, 0, r1, c7, c10, 4
	mcr	p15, 0, r0, c1, c0, 0
	mov	r2, #0
6:	ldr	r0, =DATA_PA
	add	r0, r0, r2, lsl #12
	mov	r3, #0
7:	ldr	r1, [r0, r3]
	orr	r6, r3, r2, lsl #24
	cmp	r1, r6
	bne	wrong
	add	r3, r3, #4
	cmp	r3, #0x1000
	bne	7b
	add	r2, r2, #1
	cmp	r2, #PAGES
	bne	6b
	ldmfd	sp!, {r4-r11, pc}
wrong:
	mov	r3, r7
	CHECK	r3, 0xFFFFFFFF			@ fails, with the turn in the record
	ldmfd	sp!, {r4-r11, pc}
	.ltorg
