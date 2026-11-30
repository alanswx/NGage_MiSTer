	.include "test.inc"
	.include "mmu.inc"
	.text
	.arm
	.global test_main
test_main:
	stmfd sp!, {r4-r11, lr}
	bl mmu_on

	ldr r0, =0x00400010
	ldr r1, =0x12345678
	str r1, [r0]
	ldr r0, =0x00500010
	ldr r1, =0x89abcdef
	str r1, [r0]
	SECT r1, 0x00400000, 1, 0, 0
	SETL1 0x10000000, r1
	SECT r1, 0x00500000, 3, 0, 0
	SETL1 0x14000000, r1
	TLBFLUSH
	ldr r4, =0x10000010
	ldr r5, =0x14000010
	mov r6, #16
1:
	ldr r0, [r4]
	CHECK r0, 0x12345678
	ldr r0, [r5]
	CHECK r0, 0x89abcdef
	subs r6, r6, #1
	bne 1b
	NOABT
	CHECKPOINT

	@ A restored descriptor still checks the current user permissions.
	ldrt r0, [r4]
	DABT 0x0d, 0x10000010

	@ Recreate the victim, change its descriptor, then invalidate it.
	ldr r0, [r4]
	CHECK r0, 0x12345678
	ldr r0, [r5]
	CHECK r0, 0x89abcdef
	SECT r1, 0x00500000, 3, 0, 0
	SETL1 0x10000000, r1
	mov r0, #0
	mcr p15, 0, r0, c8, c6, 0
	ldrt r0, [r4]
	CHECK r0, 0x89abcdef
	NOABT
	CHECKPOINT
	ldmfd sp!, {r4-r11, pc}
	.ltorg
