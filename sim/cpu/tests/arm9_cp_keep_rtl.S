@ SPDX-License-Identifier: GPL-3.0-or-later
@ CP15 writes that act on the data side alone (arm925t_core, CP_KEEP): a
@ line of the D-cache or all of it invalidated or cleaned, the write
@ buffer drained, the D-TLB invalidated. The pipeline does not fetch again
@ behind one of these and lets the next instruction come as far as A while
@ the operation runs, so what stands directly behind the operation is what
@ this test is about: the instruction must see the operation done, and
@ nothing of the operation may be lost to it.
@   1. c7,c14,2 on a set with its two lines dirty or clean in every
@      combination, a load through an uncached alias directly behind it:
@      what was dirty is in memory, and both lines are gone from the cache.
@   2. A store into the line directly behind its invalidation, and a load.
@   3. A page given other memory, the D-TLB invalidated, and a load and a
@      store directly behind: the new memory's.
@   4. The operations by condition (carried out and not), in a row, between
@      reads and writes of other CP15 registers, behind and ahead of
@      branches, calls and returns, and ahead of SWI and of a load that
@      aborts.
@   5. The kernel's loop, c7,c14,2 over 256 sets with every line dirty:
@      every word is in memory afterwards.
@   6. The loop over 32 sets with an interrupt on its way, at 47 clock
@      offsets: each is taken once and the lines are all written back.
@   7. What the operations cost: 256 drains of an empty write buffer, each
@      with its loop, in fewer clocks than the fetch again alone took.
@ Results: SIG_DATA = clocks for the 256 drains, + 4 = interrupts taken in 6.
@@ qemu: no
	.include "test.inc"
	.include "mmu.inc"
	.equ	LA,  0x00421E00		@ set 0xE0, two tags
	.equ	LB,  0x00431E00
	.equ	UNC, 0x20000000		@ uncached alias of PA 0x00400000
	.equ	UA,  UNC + 0x21E00
	.equ	UB,  UNC + 0x31E00
	.equ	IDX, 0x00000E00		@ TI index operand: set 0xE0
	.equ	IDX_W0, 0x00000E00
	.equ	IDX_W1, 0x80000E00
	.equ	COARSE, L2_AREA
	.equ	PV,  0x30005000		@ a small page, by turns on PA and PB
	.equ	PA_, 0x00460000
	.equ	PB_, 0x00461000
	.equ	AREA, 0x00480000	@ 8 KB for the loop: every set, both ways
	.equ	UAREA, UNC + 0x80000
	.text
	.arm
	.global	test_main

@ POOL: the literals so far
	.macro	POOL
	b	.Lpool\@
	.ltorg
.Lpool\@:
	.endm

@ MEM alias, value: memory behind the cache
	.macro	MEM alias, val
	ldr	r0, =\val
	str	r0, [\alias]
	.endm

@ SET2 da, db: the set holds A in way 0 and B in way 1, dirty (1) or not;
@ memory holds 0xA0 and 0xB0, a dirty line 0xA1 or 0xB1
	.macro	SET2 da, db
	MEM	r7, 0xA0
	MEM	r8, 0xB0
	mov	r0, #0
	mcr	p15, 0, r0, c7, c10, 0
	mcr	p15, 0, r0, c7, c6, 0
	ldr	r1, [r4]
	ldr	r1, [r5]
	.if \da
	mov	r0, #0xA1
	str	r0, [r4]
	.endif
	.if \db
	mov	r0, #0xB1
	str	r0, [r5]
	.endif
	.endm

@ BOTH da, db: c7,c14,2 on that set, the alias read directly behind it
	.macro	BOTH da, db
	SET2	\da, \db
	ldr	r0, =IDX
	mcr	p15, 0, r0, c7, c14, 2
	ldr	r1, [r7]
	ldr	r2, [r8]
	CHECK	r1, 0xA0 + \da
	CHECK	r2, 0xB0 + \db
	MEM	r7, 0xA8		@ and neither line is in the cache
	MEM	r8, 0xB8
	ldr	r1, [r4]
	ldr	r2, [r5]
	CHECK	r1, 0xA8
	CHECK	r2, 0xB8
	.endm

test_main:
	stmfd	sp!, {r4-r11, lr}
	bl	mmu_on
	ldr	r0, =TTB
	ldr	r1, =0x00000C1E		@ RAM write-back
	mov	r2, #16
1:	str	r1, [r0], #4
	add	r1, r1, #0x00100000
	subs	r2, r2, #1
	bne	1b
	SECT	r1, 0x00400000, 3, 0, 0
	SETL1	UNC, r1
	SECT	r1, BENCH, 3, 0, 0
	SETL1	BENCH, r1
	ldr	r0, =COARSE
	mov	r1, #0
	mov	r2, #256
1:	str	r1, [r0], #4
	subs	r2, r2, #1
	bne	1b
	ldr	r1, =(COARSE | 0x10 | 1)
	SETL1	PV, r1
	TLBFLUSH
	mrc	p15, 0, r0, c1, c0, 0
	orr	r0, r0, #(CR_C | CR_W)
	orr	r0, r0, #CR_I
	mcr	p15, 0, r0, c1, c0, 0
	ldr	r4, =LA
	ldr	r5, =LB
	ldr	r7, =UA
	ldr	r8, =UB
	ldr	r11, =BENCH

	@ 1. the set's two lines, dirty or not
	BOTH	1, 1
	BOTH	1, 0
	BOTH	0, 1
	BOTH	0, 0
	CHECKPOINT
	POOL
	@ one line of the two only: A alone, then B alone (way 0 taken out
	@ with the way named, TI configuration C = 1)
	SET2	1, 0
	mov	r0, #0x04
	mcr	p15, 0, r0, c15, c1, 0
	ldr	r0, =IDX_W1
	mcr	p15, 0, r0, c7, c6, 2
	mov	r0, #0x01
	mcr	p15, 0, r0, c15, c1, 0
	ldr	r0, =IDX
	mcr	p15, 0, r0, c7, c14, 2
	ldr	r1, [r7]
	CHECK	r1, 0xA1
	SET2	0, 1
	mov	r0, #0x04
	mcr	p15, 0, r0, c15, c1, 0
	ldr	r0, =IDX_W0
	mcr	p15, 0, r0, c7, c6, 2
	mov	r0, #0x01
	mcr	p15, 0, r0, c15, c1, 0
	ldr	r0, =IDX
	mcr	p15, 0, r0, c7, c14, 2
	ldr	r1, [r8]
	CHECK	r1, 0xB1
	MEM	r8, 0xB9
	ldr	r1, [r5]
	CHECK	r1, 0xB9
	CHECKPOINT
	POOL

	@ 2. a store into the line directly behind its invalidation
	SET2	1, 1
	mov	r2, #0xA2
	mov	r3, #0xA3
	str	r3, [r4, #4]
	ldr	r0, =IDX
	mcr	p15, 0, r0, c7, c14, 2
	str	r2, [r4]
	ldr	r1, [r4]
	CHECK	r1, 0xA2
	ldr	r1, [r4, #4]
	CHECK	r1, 0xA3
	mcr	p15, 0, r4, c7, c10, 1	@ cleaned by its address
	ldr	r1, [r7]
	CHECK	r1, 0xA2
	ldr	r1, [r7, #4]
	CHECK	r1, 0xA3
	@ ... and directly behind an invalidation without a clean: the old
	@ line's store is lost, the new one is not
	mov	r2, #0xA4
	str	r2, [r4]
	mov	r2, #0xA5
	mcr	p15, 0, r4, c7, c6, 1
	str	r2, [r4, #8]
	mcr	p15, 0, r4, c7, c10, 1
	ldr	r1, [r7]
	CHECK	r1, 0xA2
	ldr	r1, [r7, #8]
	CHECK	r1, 0xA5
	CHECKPOINT
	POOL

	@ 3. a page moved and the D-TLB invalidated: the load and the store
	@ directly behind it are the new memory's
	ldr	r0, =PA_
	ldr	r1, =0x1111
	str	r1, [r0]
	ldr	r0, =PB_
	ldr	r1, =0x2222
	str	r1, [r0]
	mov	r0, #0
	mcr	p15, 0, r0, c7, c10, 0
	ldr	r10, =(COARSE + 5 * 4)
	ldr	r6, =PV
	ldr	r1, =(PA_ | 0xFFE)
	str	r1, [r10]
	mov	r0, #0
	mcr	p15, 0, r10, c7, c10, 1	@ the table's line into memory
	mcr	p15, 0, r0, c7, c10, 4
	mcr	p15, 0, r0, c8, c6, 0
	ldr	r2, [r6]
	CHECK	r2, 0x1111
	ldr	r1, =(PB_ | 0xFFE)
	str	r1, [r10]
	mov	r0, #0
	mcr	p15, 0, r0, c7, c14, 0	@ nothing of the page stays in the cache
	mcr	p15, 0, r0, c7, c10, 4
	mcr	p15, 0, r0, c8, c6, 0
	ldr	r2, [r6]
	CHECK	r2, 0x2222
	ldr	r1, =(PA_ | 0xFFE)
	ldr	r3, =0x3333
	str	r1, [r10]
	mcr	p15, 0, r0, c7, c14, 0
	mcr	p15, 0, r0, c7, c10, 4
	mcr	p15, 0, r6, c8, c6, 1	@ the page's entry alone
	str	r3, [r6, #4]
	ldr	r2, [r6]
	CHECK	r2, 0x1111
	mov	r0, #0
	mcr	p15, 0, r0, c7, c10, 0
	ldr	r0, =(UNC + 0x60000)
	ldr	r2, [r0, #4]
	CHECK	r2, 0x3333
	ldr	r0, =(UNC + 0x61000)
	ldr	r2, [r0]
	CHECK	r2, 0x2222
	NOABT
	CHECKPOINT
	POOL

	@ 4. by condition, in a row, among other CP15 instructions, at branches
	SET2	1, 1
	ldr	r0, =IDX
	cmp	r0, r0
	mcrne	p15, 0, r0, c7, c14, 2	@ not carried out
	ldr	r1, [r7]
	CHECK	r1, 0xA0
	ldr	r0, =IDX
	cmp	r0, r0
	mcreq	p15, 0, r0, c7, c14, 2	@ carried out
	ldr	r1, [r7]
	CHECK	r1, 0xA1
	ldr	r1, [r8]
	CHECK	r1, 0xB1
	SET2	1, 1
	ldr	r0, =IDX
	mov	r2, #0
	mcr	p15, 0, r0, c7, c10, 2	@ in a row: cleaned, drained, invalidated,
	mcr	p15, 0, r2, c7, c10, 4	@ the D-TLB, and the domains read and written
	mcr	p15, 0, r0, c7, c6, 2
	mcr	p15, 0, r2, c8, c6, 0
	mrc	p15, 0, r3, c3, c0, 0
	mcr	p15, 0, r4, c7, c10, 1
	mcr	p15, 0, r3, c3, c0, 0
	mcr	p15, 0, r5, c7, c14, 1
	mrc	p15, 0, r6, c3, c0, 0
	ldr	r1, [r7]
	ldr	r2, [r8]
	CHECK	r1, 0xA1
	CHECK	r2, 0xB1
	CHECK	r3, 1
	CHECK	r6, 1
	@ an operation as the last instruction ahead of a return, as the first
	@ of a routine, ahead of a branch that is taken, and ahead of one whose
	@ direction changes at every turn
	mov	r6, #0
	mov	r9, #12
4:	SET2	1, 1
	ldr	r0, =IDX
	bl	op_first
	ldr	r1, [r7]
	CHECK	r1, 0xA1
	SET2	1, 1
	ldr	r0, =IDX
	bl	op_last
	ldr	r2, [r8]
	CHECK	r2, 0xB1
	CHECK	r3, 0x77
	SET2	1, 0
	ldr	r0, =IDX
	mcr	p15, 0, r0, c7, c14, 2
	b	5f
	mov	r6, #0x100		@ not run
5:	ldr	r1, [r7]
	CHECK	r1, 0xA1
	SET2	0, 1
	ldr	r0, =IDX
	tst	r9, #1
	mcr	p15, 0, r0, c7, c14, 2
	beq	6f
	add	r6, r6, #1
6:	ldr	r2, [r8]
	CHECK	r2, 0xB1
	subs	r9, r9, #1
	bne	4b
	CHECK	r6, 6
	@ ahead of SWI and of a load that aborts
	VECTOR	VEC_SWI, swi_handler
	SET2	1, 1
	ldr	r0, =IDX
	mov	r3, #0
	mcr	p15, 0, r0, c7, c14, 2
	swi	0x12
	CHECK	r3, 0xA1		@ the handler read the alias
	SET2	1, 1
	ldr	r0, =IDX
	ldr	r6, =0x50000000		@ no mapping
	mov	r2, #0x5A
	mcr	p15, 0, r0, c7, c14, 2
	ldr	r2, [r6]
	ldr	r1, [r7]
	CHECK	r2, 0x5A
	CHECK	r1, 0xA1
	DABT	0x05, 0x50000000
	CHECKPOINT
	POOL

	@ 5. the kernel's loop: every line of the cache dirty, then c7,c14,2
	@ over the 256 sets
	mov	r2, #0x1000
	bl	fill_area
	mov	r0, #0
1:	mcr	p15, 0, r0, c7, c14, 2
	add	r0, r0, #16
	cmp	r0, #0x1000
	bne	1b
	mov	r2, #0x1000
	bl	check_area
	CHECKPOINT
	POOL

	@ 6. the same with an interrupt on its way, at every offset
	VECTOR	VEC_IRQ, irq_handler
	mov	r9, #1
	mov	r10, #0			@ interrupts taken
7:	mov	r2, #0x200
	bl	fill_area
	ldr	r0, =irq_seen
	mov	r1, #0
	str	r1, [r0]
	add	r1, r9, #40
	str	r1, [r11, #BENCH_IRQ_IN]
	msr	cpsr_c, #(M_SVC | PSR_F)
	mov	r0, #0
1:	mcr	p15, 0, r0, c7, c14, 2
	add	r0, r0, #16
	cmp	r0, #0x200
	bne	1b
	msr	cpsr_c, #(M_SVC | PSR_I | PSR_F)
	ldr	r0, =irq_seen
	ldr	r1, [r0]
	CHECK	r1, 1
	add	r10, r10, r1
	mov	r2, #0x200
	bl	check_area
	add	r9, r9, #1
	cmp	r9, #48
	bne	7b
	ldr	r0, =SIG_DATA
	str	r10, [r0, #4]
	CHECK	r10, 47
	CHECKPOINT
	POOL

	@ 7. 256 drains with nothing to drain. With the fetch again behind
	@ each (17 clocks and the loop's 4) the loop took 5,400 clocks; the
	@ bound is the fetch again alone.
	mov	r9, #2
8:	mov	r2, #256
	mov	r0, #0
	ldr	r6, [r11, #BENCH_CYCLES]
1:	mcr	p15, 0, r0, c7, c10, 4
	add	r0, r0, #16
	subs	r2, r2, #1
	bne	1b
	ldr	r3, [r11, #BENCH_CYCLES]
	sub	r3, r3, r6
	subs	r9, r9, #1
	bne	8b
	ldr	r0, =SIG_DATA
	str	r3, [r0]
	ldr	r0, =4352		@ 256 * 17
	cmp	r3, r0
	movlo	r3, #0
	CHECK	r3, 0
	NOABT
	ldmfd	sp!, {r4-r11, pc}
	.ltorg

@ the operation as a routine's first instruction, and as its last ahead
@ of the return
	.balign	16
op_first:
	mcr	p15, 0, r0, c7, c14, 2
	mov	r3, #0x55
	mov	pc, lr
	.balign	16
op_last:
	mov	r3, #0x77
	mcr	p15, 0, r0, c7, c14, 2
	mov	pc, lr

@ r2 = bytes of each way (0x1000: all of it). The words at AREA and at
@ AREA + 4 KB (the two lines of each set) take their own addresses through
@ the cache, all dirty, memory having been cleared through the alias.
fill_area:
	mov	r12, #0
1:	ldr	r0, =UAREA
	add	r0, r0, r12
	mov	r1, #0
	mov	r3, r2
2:	str	r1, [r0], #4
	subs	r3, r3, #4
	bne	2b
	ldr	r0, =AREA
	add	r0, r0, r12
	mov	r3, r2
3:	str	r0, [r0]
	add	r0, r0, #4
	subs	r3, r3, #4
	bne	3b
	add	r12, r12, #0x1000
	cmp	r12, #0x2000
	bne	1b
	mov	pc, lr

@ r2 = bytes of each way: memory holds every word (read through the alias)
check_area:
	stmfd	sp!, {r4, r5, lr}
	mov	r5, #0
1:	ldr	r0, =UAREA
	add	r0, r0, r5
	ldr	r1, =AREA
	add	r1, r1, r5
	mov	r4, r2
2:	ldr	r3, [r0], #4
	cmp	r3, r1
	bne	3f
	add	r1, r1, #4
	subs	r4, r4, #4
	bne	2b
	add	r5, r5, #0x1000
	cmp	r5, #0x2000
	bne	1b
	ldmfd	sp!, {r4, r5, pc}
3:	FAIL
	ldmfd	sp!, {r4, r5, pc}
	.ltorg

swi_handler:
	ldr	r3, [r7]
	movs	pc, lr

irq_handler:
	stmfd	sp!, {r0, r1, lr}
	ldr	r0, =BENCH
	mov	r1, #0
	str	r1, [r0, #BENCH_INT]
	ldr	r0, =irq_seen
	ldr	r1, [r0]
	add	r1, r1, #1
	str	r1, [r0]
	ldmfd	sp!, {r0, r1, lr}
	subs	pc, lr, #4
	.ltorg
	.data
	.align	2
irq_seen: .word 0
