@ SPDX-License-Identifier: GPL-3.0-or-later
@ The inner loop of SPMark04's FillRate test, as the benchmark generates it
@ on the phone (the block at 0x0042ACF4 in the model's run of 2026-12-04,
@ model/plugins/hotblocks.c: a quarter of the test's instructions). A
@ pixel of two textures, each texel multiplied by a colour: 60
@ instructions, 15 of them loads (13 of the renderer's state, 2 texels),
@ 6 multiplies by a byte, two shifts by a register, a halfword store, the
@ loop's branch. Eleven of the loads are used by the instruction behind
@ them. The ARM9 takes 87 cycles a pixel: 60, 11 for the interlocks, 2
@ for the shifts by a register, 12 for the multiplies, 2 for the branch.
@
@ The window is 64 pixels with everything in the caches (the textures
@ are 16 by 16 here); the stores go to lines that are not in the D-cache,
@ as the frame buffer's.
@@ bench: --arm9-cycles --arm9-cycle-model units/arm9_texel-cycles.txt
	.include "test.inc"
	.include "mmu.inc"
	.equ	STATE, SCRATCH
	.equ	TEX1, SCRATCH + 0x400
	.equ	TEX2, SCRATCH + 0x800
	.equ	DEST, SCRATCH + 0x2000
	.equ	PIXELS, 64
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
	TLBFLUSH
	mrc	p15, 0, r0, c1, c0, 0
	orr	r0, r0, #(CR_C | CR_W)
	orr	r0, r0, #CR_I
	mcr	p15, 0, r0, c1, c0, 0

	@ the textures: 256 words each
	ldr	r0, =TEX1
	ldr	r1, =0x00406080
	ldr	r2, =0x00030507
	mov	r3, #512
1:	str	r1, [r0], #4
	add	r1, r1, r2
	bic	r1, r1, #0xff000000
	subs	r3, r3, #1
	bne	1b
	@ the renderer's state
	ldr	r0, =STATE
	ldr	r1, =TEX1
	str	r1, [r0, #112]
	ldr	r1, =TEX2
	str	r1, [r0, #140]
	mov	r1, #4
	str	r1, [r0, #136]
	str	r1, [r0, #164]
	mov	r1, #15
	str	r1, [r0, #156]
	mov	r1, #200
	str	r1, [r0, #296]
	mov	r1, #180
	str	r1, [r0, #300]
	mov	r1, #160
	str	r1, [r0, #304]
	ldr	r1, =0x00012345
	str	r1, [r0, #232]
	ldr	r1, =0x00004321
	str	r1, [r0, #236]
	ldr	r1, =0x00023456
	str	r1, [r0, #240]
	ldr	r1, =0x00007654
	str	r1, [r0, #244]
	ldr	r1, =(DEST + 2 * PIXELS)
	str	r1, [r0, #292]

	mov	r11, #5
1:	stmfd	sp!, {r11}
	bl	case_texel
	ldmfd	sp!, {r11}
	subs	r11, r11, #1
	bne	1b
	@ the last pixel written: a 4-4-4 colour, the same on every visit
	ldr	r0, =(DEST + 2 * PIXELS - 2)
	ldrh	r1, [r0]
	ldr	r0, =SIG_DATA
	str	r1, [r0]
	CHECKPOINT
	ldmfd	sp!, {r4-r11, pc}
	.ltorg

	.balign	16
case_texel:
	stmfd	sp!, {r4-r11, lr}
	ldr	r0, =STATE
	mov	r1, #15
	mov	r3, #0
	mov	r5, #0
	mov	r6, #0x8000
	mov	r7, #0x4000
	mvn	r8, #(PIXELS - 1)
	.rept	8
	mov	r10, r10
	.endr
start_texel:
	mov	r10, r10
pixel:
	.word	0xe001b843
	.word	0xe001c845
	.word	0xe590e088
	.word	0xe18bce1c
	.word	0xe590e070
	.word	0xe79ec10c
	.word	0xe1a0e82c
	.word	0xe20ea0ff
	.word	0xe1a0e42c
	.word	0xe20eb0ff
	.word	0xe590e128
	.word	0xe00e0e9a
	.word	0xe08ee00a
	.word	0xe1a0942e
	.word	0xe590e12c
	.word	0xe00e0e9b
	.word	0xe08ee00b
	.word	0xe1a0a42e
	.word	0xe590e130
	.word	0xe20cc0ff
	.word	0xe00e0e9c
	.word	0xe08ee00c
	.word	0xe1a0b42e
	.word	0xe590e09c
	.word	0xe00e4846
	.word	0xe00ec847
	.word	0xe590e0a4
	.word	0xe184ce1c
	.word	0xe590e08c
	.word	0xe79ec10c
	.word	0xe1a0e82c
	.word	0xe20e20ff
	.word	0xe1a0e42c
	.word	0xe20e40ff
	.word	0xe20cc0ff
	.word	0xe00e0992
	.word	0xe08e9002
	.word	0xe00e0a94
	.word	0xe08ea004
	.word	0xe00e0b9c
	.word	0xe08eb00c
	.word	0xe1a0e629
	.word	0xe1a0c40e
	.word	0xe1a0e62a
	.word	0xe18cc20e
	.word	0xe18cb62b
	.word	0xe590e124
	.word	0xe1a0c088
	.word	0xe18eb0bc
	.word	0xe590e0e8
	.word	0xe083300e
	.word	0xe590e0ec
	.word	0xe085500e
	.word	0xe590e0f0
	.word	0xe086600e
	.word	0xe590e0f4
	.word	0xe2888001
	.word	0xe087700e
	.word	0xe3580000
	bne	pixel
end_texel:
	mov	r10, r10
	mov	r10, r10
	ldmfd	sp!, {r4-r11, pc}
	.ltorg

	.section .rodata
	.balign	4
	.word	0x59433941, 0x31574f44, 1
	.word	start_texel, end_texel, 4, name_texel, 5
name_texel: .asciz "texel"
