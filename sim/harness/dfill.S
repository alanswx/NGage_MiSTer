@ SPDX-License-Identifier: GPL-3.0-or-later
@ What a data line fill costs on the whole core (sim/harness/
@ coreboot_main.cpp, `make -C sim dfill`): this program is the CS0 image.
@ It maps the SDRAM cached (C = B = 1), switches the MMU and both caches
@ on with the write buffer, and times loops of loads with UPP timer 1
@ (34.67 MHz, three clocks a tick), so the CPU's real request stream goes
@ through the cache, the bus, the SDRAM controller and the chip model.
@
@ Every loop makes N loads and is run twice (the second run has the loop's
@ code in the I-cache; its ticks are reported). The loops:
@   hit    the same line every time: the loop's own cost
@   seq    a new line each load, 16 bytes on (a walk through a buffer)
@   use    the same, the loaded word added up at once
@   row    a new line each load, 1040 bytes on: another SDRAM row each
@          time (the controller's rows are 1 KB), another bank every fourth
@   copy   seq, with a store of the word to a second buffer, 16 bytes on
@          each time (a store miss a load: posted, no line is fetched)
@   two    two loads a pass from two buffers, a new line each
@   rmw    seq, with a store of the word back to its own line (a hit once
@          the line is in): every line leaves the cache dirty, so every
@          fill but the first thousand has a victim to write back
@   hit8, seq8    hit and seq with eight adds of the loaded word after it
@   hit8i, seq8i  the same with eight adds that do not use the word: what
@          of a fill the instructions behind the load can run under
@   wseq, wfar  no loads: a store a pass to a line that is not in the
@          cache (posted, no line is fetched), 16 and 256 bytes on: what
@          the write buffer and the bus give a stream of stores, and a
@          change of row behind a write (every fourth store of wfar)
@   wkb    the same over 64 lines of one row, 128 times (QDProbe's
@          m.write_hit): until 2026-12-04 the D-TLB walked again for
@          about every 46th of these stores (arm925t_tlb, READ_SAME)
@   b0, b16, b24, b32  64 bursts of that many stores, one after another,
@          each followed by 64 passes of an empty loop in which the write
@          buffer empties (QDProbe's m.burst): clocks a burst = ticks *
@          3 / 64, less b0's; the phone's are 17.7, 66.4 and 115.6 (its
@          seventeenth store is the first to wait)
@   sa, sb  no loads: two sleds of 2048 stubs of code, 32 bytes apart
@          (64 KB, every other line; made at the start), as QDProbe's:
@          a stub counts down and jumps to the next by a register. Stub
@          A's jump is its third word, stub B's its second. The ARM9
@          fetches two words behind what it executes, so the phone fills
@          the line behind A's jump too (40.6 clocks a stub) and not
@          behind B's (20.6); this pipeline fetches further ahead and
@          filled it behind both until 2026-12-04 (arm925t_core,
@          FILL_GATE). Clocks a stub = ticks * 3 / 2048
@   ifill  no loads: 1024 lines of straight code (16 KB) behind an
@          invalidate of the I-cache, so every line is fetched from flash
@          again (from the flash cache: the first run put the lines there).
@          Clocks a code line = ticks * 3 / 1024, less 4 for its instructions
@   fseq, ffar, fword  loads from the flash (CS0, 1 MB up, read as data
@          through the D-cache): a new line each load 16 bytes on, 256
@          bytes on, and a word each load (a line every fourth). QDProbe's
@          m.read_rom: the phone 51.8, 51.0 and 16.5 clocks a load with
@          5.1 for a load that hits, so a line from the flash is 46
@          clocks at the CPU with `--status 0x20000`, the menu's "Flash:
@          Real" (without it the core answers as soon as it has the words)
@   tw3h, tw3, tw3x  three loads a pass (2730 passes) from three small
@          pages, a megabyte apart, that are in the cache: in three sets
@          of the small-page TLB (no walk), and at the same offset in
@          their megabytes, in one set of two ways, where every load
@          walks the tables (two levels). Clocks a walk = (tw3 - tw3h) *
@          3 / 8190. tw3's second-level tables are in the first-level
@          table's bank of the SDRAM (a change of row for either read);
@          tw3x's three megabytes share one second-level table in another
@          bank (no change of row). The phone's walk is 28.7 clocks
@          (QDProbe's d.tlb beyond 64 pages), and was 45 in one run of two
@   t60, t80  8,160 loads from 60 and from 80 small pages by turns, each
@          from a line of its own that is in the cache (arm925t_tlb,
@          TLB_64). 60 pages are in the TLB's 64 entries; of 80 a load
@          finds its page gone 37 times in 100 and walks (the tables in
@          two banks, as tw3x). The phone's d.tlb rows: 2.75 clocks a load
@          for up to 64 pages and 13.72 for 80, 11.0 more. Here 6.30 and
@          15.40, 9.1 more: 3,056 of the 8,160 loads walk (the bus log),
@          24 clocks each, the walk's two reads; the pipeline's own
@          clocks around a walk come out of what it is ahead of the ARM9
@          in this loop (4.37 clocks a pass without the cycle account).
@          With the caches as built (`--status 0x10000`) nothing is
@          limited: 4.37 and 4.39
@ Output on the STI window (kern.log): "dfill: NAME ticks", then
@ "dfill: done" and "#END". Clocks a load = ticks * 3 / N; a fill's cost
@ is a loop's clocks a load less hit's.

	.equ	SD,	0x0A000000		@ SDRAM, cached (VA = PA)
	.equ	STI,	0x0DE00000		@ the STI text window
	.equ	TTB,	0x0A100000
	.equ	STACK,	0x0B200000		@ the SDRAM's mirror, uncached: the D-cache is
						@ invalidated between loops, so nothing of the
						@ program's own may sit dirty in it
	.equ	BUFA,	0x0A400000
	.equ	BUFB,	0x0A600000
	.equ	SLEDA,	0x0A900000
	.equ	SLEDB,	0x0A940000
	.equ	TMR1,	0x0C120A20		@ UPP timer 1
	.equ	FLD,	0x00100000		@ flash read as data (CS0, cached)
	.equ	TWV,	0x10000000		@ three megabytes of small pages (VA)
	.equ	TWP,	0x0AD00000		@ ... of the SDRAM
	.equ	COARSE,	0x0A110000		@ their three coarse tables
	.equ	COARSEX, 0x0A700000		@ one more, in another bank, for megabytes 8 to 10
						@ (where no loop stores: wkb's reach 0x0A5FFFFF)
	.equ	N,	8192
	.equ	CR_M, 0x0001
	.equ	CR_C, 0x0004
	.equ	CR_W, 0x0008
	.equ	CR_I, 0x1000

	.text
	.arm
	.global	_start
_start:
	b	start
	.rept	7
	b	exception
	.endr

exception:
	ldr	r0, =s_exc
	bl	puts
	ldr	r0, =s_end
	bl	puts
1:	b	1b

start:
	ldr	sp, =STACK
	@ the level-1 table: everything identity, uncached, AP 11, domain 0
	ldr	r0, =TTB
	ldr	r1, =0xC12
	mov	r2, #0
1:	orr	r3, r1, r2, lsl #20
	str	r3, [r0, r2, lsl #2]
	add	r2, r2, #1
	cmp	r2, #4096
	bne	1b
	@ CS0 (the code) and the SDRAM cached and bufferable
	mov	r2, #0
1:	add	r3, r1, r2, lsl #20
	orr	r3, r3, #0xC
	str	r3, [r0, r2, lsl #2]
	add	r3, r1, #(SD >> 20) << 20
	add	r3, r3, r2, lsl #20
	orr	r3, r3, #0xC
	add	r5, r0, #(SD >> 20) << 2
	str	r3, [r5, r2, lsl #2]
	add	r2, r2, #1
	cmp	r2, #16
	bne	1b
	@ three megabytes at TWV by small pages (cached and bufferable)
	ldr	r5, =COARSE
	mov	r2, #0
1:	add	r3, r5, r2, lsl #10		@ megabyte r2's coarse table
	orr	r4, r3, #0x11
	add	r6, r0, #(TWV >> 20) << 2
	str	r4, [r6, r2, lsl #2]
	ldr	r4, =(TWP + 0xFFE)		@ a small page, AP 11, C and B
	add	r4, r4, r2, lsl #20
	mov	r6, #256
2:	str	r4, [r3], #4
	add	r4, r4, #4096
	subs	r6, r6, #1
	bne	2b
	add	r2, r2, #1
	cmp	r2, #3
	bne	1b
	@ megabytes 8 to 10 at TWV through one table in another bank (aliases
	@ of megabyte 0's pages)
	ldr	r3, =COARSEX
	orr	r4, r3, #0x11
	add	r6, r0, #(TWV >> 20) << 2
	str	r4, [r6, #(8 << 2)]
	str	r4, [r6, #(9 << 2)]
	str	r4, [r6, #(10 << 2)]
	ldr	r4, =(TWP + 0xFFE)
	mov	r6, #256
2:	str	r4, [r3], #4
	add	r4, r4, #4096
	subs	r6, r6, #1
	bne	2b
	mcr	p15, 0, r0, c2, c0, 0		@ TTB
	mvn	r1, #0
	mcr	p15, 0, r1, c3, c0, 0		@ every domain manager
	mov	r1, #0
	mcr	p15, 0, r1, c8, c7, 0		@ TLBs
	mcr	p15, 0, r1, c7, c7, 0		@ caches
	mrc	p15, 0, r1, c1, c0, 0
	orr	r1, r1, #(CR_M | CR_C | CR_W)
	orr	r1, r1, #CR_I
	mcr	p15, 0, r1, c1, c0, 0
	nop
	nop
	@ timer 1: free-running down from all ones
	ldr	r0, =TMR1
	mvn	r1, #0
	str	r1, [r0, #0x18]
	str	r1, [r0, #0x10]
	mov	r1, #2
	str	r1, [r0, #0x04]

	@ the sleds (stores to lines that are not in the cache: posted)
	ldr	r0, =SLEDA
	ldr	r1, =stub_a
	bl	mksled
	ldr	r0, =SLEDB
	ldr	r1, =stub_b
	bl	mksled

	ldr	r0, =s_hello
	bl	puts
	ldr	r4, =table
1:	ldr	r5, [r4], #4			@ the loop
	cmp	r5, #0
	beq	2f
	ldr	r6, [r4], #4			@ its name
	bl	once				@ warm the code
	bl	once
	mov	r7, r0
	ldr	r0, =s_name
	bl	puts
	mov	r0, r6
	bl	puts
	mov	r0, #' '
	bl	putc
	mov	r0, r7
	bl	puthex
	mov	r0, #'\n'
	bl	putc
	b	1b
2:	bl	mix
	movs	r7, r0
	ldreq	r0, =s_mixok
	ldrne	r0, =s_mixbad
	bl	puts
	cmp	r7, #0
	beq	3f
	mov	r0, r7
	bl	puthex
	mov	r0, #'\n'
	bl	putc
3:	ldr	r0, =s_done
	bl	puts
	ldr	r0, =s_end
	bl	puts
1:	b	1b

@ More pages than the phone's TLB holds, in use as a program uses them
@ (arm925t_tlb, TLB_64; the CPU bench's arm9_tlb64_mix_rtl on the whole
@ core, where the walker's reads go through the memory bus at the phone's
@ pace between the caches' own). MIXPAGES pages of data in megabyte 0 at
@ TWV, each word its page's number and its own offset, and as many pages
@ of code in megabyte 1, each with a routine that returns its page's
@ number. MIXTURNS turns by a shift register's choice: a word stored (its
@ own value), another page's word loaded and compared, a third page's
@ routine called and its answer compared, and every eighth turn four words
@ stored and loaded back across a line's end; then every word of every
@ page once more. Returns r0 = 0, or the turn with bit 31 set.
	.equ	MIXPAGES, 96
	.equ	MIXTURNS, 3000
	.macro	CHOOSE
	movs	r8, r8, lsr #1
	eorcs	r8, r8, r9
	and	r0, r8, #0x7F
	cmp	r0, #MIXPAGES
	subhs	r0, r0, #MIXPAGES
	.endm
mix:
	stmfd	sp!, {r4-r11, lr}
	mov	r2, #0
1:	ldr	r0, =TWV
	add	r0, r0, r2, lsl #12
	mov	r3, #0
2:	orr	r1, r3, r2, lsl #24
	str	r1, [r0, r3]
	add	r3, r3, #4
	cmp	r3, #0x1000
	bne	2b
	ldr	r0, =(TWV + 0x100000)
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
3:	str	r1, [r0, r3]
	add	r3, r3, #4
	cmp	r3, #64
	bne	3b
	add	r2, r2, #1
	cmp	r2, #MIXPAGES
	bne	1b
	mov	r0, #0
	mcr	p15, 0, r0, c7, c10, 0		@ the routines into the memory
	mcr	p15, 0, r0, c7, c10, 4
	mcr	p15, 0, r0, c7, c5, 0
	ldr	r8, =0xACE1
	ldr	r9, =0xB400
	ldr	r10, =TWV
	mov	r7, #0
4:	CHOOSE					@ a store of the word's own value
	and	r2, r8, #0xFC0
	orr	r2, r2, #0x8
	orr	r1, r2, r0, lsl #24
	add	r3, r10, r0, lsl #12
	str	r1, [r3, r2]
	CHOOSE					@ a load from another page
	mov	r2, r8, lsr #4
	and	r2, r2, #0xFF0
	orr	r2, r2, #0x4
	add	r3, r10, r0, lsl #12
	ldr	r1, [r3, r2]
	orr	r3, r2, r0, lsl #24
	cmp	r1, r3
	bne	8f
	CHOOSE					@ a call into a third
	mov	r6, r0
	add	r3, r10, #0x100000
	add	r3, r3, r0, lsl #12
	and	r2, r0, #31
	add	r3, r3, r2, lsl #6
	mov	lr, pc
	mov	pc, r3
	sub	r0, r0, #0x100
	cmp	r0, r6
	bne	8f
	tst	r7, #7
	bne	5f
	CHOOSE					@ four words across a line's end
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
	bne	8f
5:	add	r7, r7, #1
	ldr	r0, =MIXTURNS
	cmp	r7, r0
	bne	4b
	mov	r2, #0				@ every word once more
6:	add	r0, r10, r2, lsl #12
	mov	r3, #0
7:	ldr	r1, [r0, r3]
	orr	r6, r3, r2, lsl #24
	cmp	r1, r6
	bne	8f
	add	r3, r3, #4
	cmp	r3, #0x1000
	bne	7b
	add	r2, r2, #1
	cmp	r2, #MIXPAGES
	bne	6b
	mov	r0, #0
	ldmfd	sp!, {r4-r11, pc}
8:	orr	r0, r7, #0x80000000
	ldmfd	sp!, {r4-r11, pc}
	.ltorg

@ r5 = the loop. Both caches' data are put out first (the D-cache
@ invalidated, so every line of the buffers is absent), then the loop is
@ timed; returns r0 = ticks.
once:
	stmfd	sp!, {r4-r11, lr}
	mov	r0, #0
	mcr	p15, 0, r0, c7, c10, 4		@ drain the write buffer
	mcr	p15, 0, r0, c7, c6, 0		@ invalidate the D-cache
	ldr	r8, =TMR1
	ldr	r0, =BUFA
	ldr	r3, =BUFB
	mov	r2, #N
	mov	r4, #0
	ldr	r9, [r8, #0x10]
	mov	lr, pc
	mov	pc, r5
	ldr	r10, [r8, #0x10]
	sub	r0, r9, r10
	ldmfd	sp!, {r4-r11, pc}
	.ltorg

@ The loops: r0 = BUFA, r3 = BUFB, r2 = N, r4 = 0; r1, r6, r7 free.
	.align	5
l_hit:
1:	ldr	r1, [r0]
	add	r6, r6, #16
	subs	r2, r2, #1
	bne	1b
	mov	pc, lr
	.align	5
l_seq:
1:	ldr	r1, [r0], #16
	add	r6, r6, #16
	subs	r2, r2, #1
	bne	1b
	mov	pc, lr
	.align	5
l_use:
1:	ldr	r1, [r0], #16
	add	r4, r4, r1
	subs	r2, r2, #1
	bne	1b
	mov	pc, lr
	.align	5
l_row:
	ldr	r7, =1040
1:	ldr	r1, [r0], r7
	add	r6, r6, #16
	subs	r2, r2, #1
	bne	1b
	mov	pc, lr
	.ltorg
	.align	5
l_copy:
1:	ldr	r1, [r0], #16
	str	r1, [r3], #16
	subs	r2, r2, #1
	bne	1b
	mov	pc, lr
	.align	5
l_two:
1:	ldr	r1, [r0], #16
	ldr	r6, [r3], #16
	subs	r2, r2, #2
	bne	1b
	mov	pc, lr

	.align	5
l_rmw:
1:	ldr	r1, [r0]
	str	r1, [r0], #16
	subs	r2, r2, #1
	bne	1b
	mov	pc, lr

	.align	5
l_hit8:
1:	ldr	r1, [r0]
	.rept	8
	add	r4, r4, r1
	.endr
	subs	r2, r2, #1
	bne	1b
	mov	pc, lr
	.align	5
l_seq8:
1:	ldr	r1, [r0], #16
	.rept	8
	add	r4, r4, r1
	.endr
	subs	r2, r2, #1
	bne	1b
	mov	pc, lr
	.align	5
l_hit8i:
1:	ldr	r1, [r0]
	.rept	8
	add	r6, r6, #1
	.endr
	subs	r2, r2, #1
	bne	1b
	mov	pc, lr
	.align	5
l_seq8i:
1:	ldr	r1, [r0], #16
	.rept	8
	add	r6, r6, #1
	.endr
	subs	r2, r2, #1
	bne	1b
	mov	pc, lr

	.align	5
l_wseq:
1:	str	r6, [r0], #16
	subs	r2, r2, #1
	bne	1b
	mov	pc, lr
	.align	5
l_wfar:
1:	str	r6, [r0], #256
	subs	r2, r2, #1
	bne	1b
	mov	pc, lr
	.align	5
l_wkb:
	mov	r7, #128
1:	ldr	r4, =BUFA
	mov	r1, #64
2:	str	r6, [r4], #16
	subs	r1, r1, #1
	bne	2b
	subs	r7, r7, #1
	bne	1b
	mov	pc, lr
	.ltorg
	.macro	BURST n
	.align	5
l_b\n:
	mov	r7, #64
1:	.rept	\n
	str	r6, [r0], #16
	.endr
	mov	r1, #64
3:	subs	r1, r1, #1
	bne	3b
	subs	r7, r7, #1
	bne	1b
	mov	pc, lr
	.endm
	BURST	0
	BURST	16
	BURST	24
	BURST	32

	.align	5
l_sa:
	mov	r6, lr
	ldr	r7, =SLEDA
	mov	r1, #2048
	mov	r2, #(32 - 16)
	mov	lr, pc
	mov	pc, r7
	mov	pc, r6
	.ltorg
	.align	5
l_sb:
	mov	r6, lr
	ldr	r7, =SLEDB
	mov	r1, #2048
	mov	r2, #(32 - 12)
	mov	lr, pc
	mov	pc, r7
	mov	pc, r6
	.ltorg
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
@ r0 = a sled, r1 = its stub's four words
mksled:
	mov	r2, #2048
1:	ldr	r3, [r1]
	str	r3, [r0]
	ldr	r3, [r1, #4]
	str	r3, [r0, #4]
	ldr	r3, [r1, #8]
	str	r3, [r0, #8]
	ldr	r3, [r1, #12]
	str	r3, [r0, #12]
	add	r0, r0, #32
	subs	r2, r2, #1
	bne	1b
	mov	pc, lr

	.align	5
l_ifill:
	mov	r1, #0
	mcr	p15, 0, r1, c7, c5, 0		@ invalidate the I-cache
	.rept	4093
	add	r6, r6, #1
	.endr
	mov	pc, lr

putc:
	ldr	r1, =STI
	strb	r0, [r1]
	mov	pc, lr
puts:
	ldr	r1, =STI
1:	ldrb	r2, [r0], #1
	cmp	r2, #0
	strneb	r2, [r1]
	bne	1b
	mov	pc, lr
puthex:
	ldr	r1, =STI
	mov	r3, #28
1:	mov	r2, r0, lsr r3
	and	r2, r2, #15
	cmp	r2, #10
	addlo	r2, r2, #'0'
	addhs	r2, r2, #('a' - 10)
	strb	r2, [r1]
	subs	r3, r3, #4
	bpl	1b
	mov	pc, lr
	.ltorg

	.align	5
l_fseq:
	ldr	r0, =FLD
1:	ldr	r1, [r0], #16
	add	r6, r6, #16
	subs	r2, r2, #1
	bne	1b
	mov	pc, lr
	.ltorg
	.align	5
l_ffar:
	ldr	r0, =FLD
1:	ldr	r1, [r0], #256
	add	r6, r6, #16
	subs	r2, r2, #1
	bne	1b
	mov	pc, lr
	.ltorg
	.align	5
l_fword:
	ldr	r0, =FLD
1:	ldr	r1, [r0], #4
	add	r6, r6, #16
	subs	r2, r2, #1
	bne	1b
	mov	pc, lr
	.ltorg
	.align	2
	.align	5
l_tw3h:
	ldr	r0, =(TWV + 0x005000)
	ldr	r3, =(TWV + 0x106010)
	ldr	r7, =(TWV + 0x207020)
	b	tw
	.ltorg
	.align	5
l_tw3:
	ldr	r0, =(TWV + 0x005000)
	ldr	r3, =(TWV + 0x105010)
	ldr	r7, =(TWV + 0x205020)
	b	tw
	.ltorg
	.align	5
l_tw3x:
	ldr	r0, =(TWV + 0x805000)
	ldr	r3, =(TWV + 0x905010)
	ldr	r7, =(TWV + 0xA05020)
	b	tw
	.ltorg
	.align	5
l_t60:	mov	r7, #60
	mov	r2, #136
	b	t64
	.align	5
l_t80:	mov	r7, #80
	mov	r2, #102
	b	t64
	.align	5
t64:	ldr	r0, =(TWV + 0x800000)
	ldr	r3, =0x1010			@ the next page, the next line of the cache
1:	mov	r6, r0
	mov	r4, r7
2:	ldr	r1, [r6]
	add	r6, r6, r3
	subs	r4, r4, #1
	bne	2b
	subs	r2, r2, #1
	bne	1b
	mov	pc, lr
	.ltorg
	.align	5
tw:	ldr	r2, =2730
	ldr	r1, [r0]			@ the three lines into the D-cache
	ldr	r1, [r3]
	ldr	r1, [r7]
1:	ldr	r1, [r0]
	ldr	r1, [r3]
	ldr	r1, [r7]
	subs	r2, r2, #1
	bne	1b
	mov	pc, lr
	.ltorg
	.align	2
table:
	.word	l_hit, n_hit, l_seq, n_seq, l_use, n_use, l_row, n_row
	.word	l_copy, n_copy, l_two, n_two, l_rmw, n_rmw
	.word	l_hit8, n_hit8, l_seq8, n_seq8, l_hit8i, n_hit8i, l_seq8i, n_seq8i
	.word	l_wseq, n_wseq, l_wfar, n_wfar, l_wkb, n_wkb
	.word	l_b0, n_b0, l_b16, n_b16, l_b24, n_b24, l_b32, n_b32
	.word	l_sa, n_sa, l_sb, n_sb
	.word	l_ifill, n_ifill
	.word	l_fseq, n_fseq, l_ffar, n_ffar, l_fword, n_fword
	.word	l_tw3h, n_tw3h, l_tw3, n_tw3, l_tw3x, n_tw3x
	.word	l_t60, n_t60, l_t80, n_t80, 0
n_hit:	.asciz	"hit"
n_seq:	.asciz	"seq"
n_use:	.asciz	"use"
n_row:	.asciz	"row"
n_copy:	.asciz	"copy"
n_two:	.asciz	"two"
n_rmw:	.asciz	"rmw"
n_hit8:	.asciz	"hit8"
n_seq8:	.asciz	"seq8"
n_hit8i: .asciz	"hit8i"
n_seq8i: .asciz	"seq8i"
n_wseq:	.asciz	"wseq"
n_wfar:	.asciz	"wfar"
n_wkb:	.asciz	"wkb"
n_b0:	.asciz	"b0"
n_b16:	.asciz	"b16"
n_b24:	.asciz	"b24"
n_b32:	.asciz	"b32"
n_sa:	.asciz	"sa"
n_sb:	.asciz	"sb"
n_ifill: .asciz	"ifill"
n_fseq:	.asciz	"fseq"
n_ffar:	.asciz	"ffar"
n_fword: .asciz	"fword"
n_tw3h:	.asciz	"tw3h"
n_tw3:	.asciz	"tw3"
n_tw3x:	.asciz	"tw3x"
n_t60:	.asciz	"t60"
n_t80:	.asciz	"t80"
s_hello: .asciz	"dfill: start\n"
s_name:	.asciz	"dfill: "
s_mixok: .asciz	"dfill: mix ok\n"
s_mixbad: .asciz "dfill: mix FAILED "
s_done:	.asciz	"dfill: done\n"
s_exc:	.asciz	"dfill: exception\n"
s_end:	.asciz	"\n#END\n"
	.align	2
