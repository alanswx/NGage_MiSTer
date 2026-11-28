@ SPDX-License-Identifier: GPL-3.0-or-later
@ Keep writeback ordered when two independent loads write the same register.
	.include "test.inc"
	.include "mmu.inc"
	.text
	.arm
	.global test_main
test_main:
	stmfd sp!, {r4-r11,lr}
	bl mmu_on
	SECT r1, 0x00000000, 3, 0, 3
	SETL1 0x00000000, r1
	SECT r1, SCRATCH, 3, 0, 3
	SETL1 SCRATCH, r1
	TLBFLUSH
	mrc p15, 0, r0, c1, c0, 0
	orr r0, r0, #(CR_C | CR_W)
	orr r0, r0, #CR_I
	mcr p15, 0, r0, c1, c0, 0
	ldr r4, =SCRATCH
	add r5, r4, #16
	mov r0, #3
	str r0, [r4]
	mov r0, #5
	str r0, [r5]

	@ Force the older load down the miss path while the second line is hot.
	ldr r0, [r5]
	mcr p15, 0, r4, c7, c14, 1
	ldr r2, [r4]
	ldr r2, [r5]
	nop
	nop
	CHECK r2, 5
	NOABT
	cmp r4, r4
	ldr r2, [r4]
	ldrne r2, [r5]
	CHECK r2, 3
	cmp r4, r4
	ldrne r2, [r4]
	ldr r2, [r5]
	CHECK r2, 5
	ldr r7, =0x20000000
	ldr r2, [r7]
	ldr r2, [r5]
	CHECK r2, 5
	DABT 5, 0x20000000
	ldr r2, [r4]
	ldr r2, [r7]
	CHECK r2, 3
	DABT 5, 0x20000000

	mov r9, #1024
1:
	ldr r2, [r4]
	ldr r2, [r5]
	ldr r2, [r4]
	ldr r2, [r5]
	subs r9, r9, #1
	bne 1b
	CHECK r2, 5
	NOABT
	ldmfd sp!, {r4-r11,pc}
	.ltorg
