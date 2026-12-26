/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Minimal bare-metal RV32 vectored trap table and ISR entry/exit.
 * Saves only caller-saved registers, mstatus, and mepc (80-byte frame).
 */
	.option norelax

	.section .text.vectors, "ax"
	.balign 256
	.option push
	.option norvc
	.globl scp_vectors
scp_vectors:
	.rept 32
	j	scp_trap_entry
	.endr
	.option pop

	.section .text, "ax"
	.globl scp_trap_entry
	.type scp_trap_entry, %function
scp_trap_entry:
	addi	sp, sp, -80
	sw	ra,  0(sp)
	sw	t0,  4(sp)
	sw	t1,  8(sp)
	sw	t2, 12(sp)
	sw	a0, 16(sp)
	sw	a1, 20(sp)
	sw	a2, 24(sp)
	sw	a3, 28(sp)
	sw	a4, 32(sp)
	sw	a5, 36(sp)
	sw	a6, 40(sp)
	sw	a7, 44(sp)
	sw	t3, 48(sp)
	sw	t4, 52(sp)
	sw	t5, 56(sp)
	sw	t6, 60(sp)
	csrr	t0, mepc
	csrr	t1, mstatus
	sw	t0, 64(sp)
	sw	t1, 68(sp)

	csrr	a0, mcause
	bgez	a0, 1f
	slli	a0, a0, 1
	srli	a0, a0, 1
	call	scp_irq_handler
	j	2f
1:
	mv	a1, t0
	call	scp_exception_handler
	sw	a0, 64(sp)
2:
	lw	t0, 64(sp)
	lw	t1, 68(sp)
	csrw	mepc, t0
	csrw	mstatus, t1
	lw	ra,  0(sp)
	lw	t0,  4(sp)
	lw	t1,  8(sp)
	lw	t2, 12(sp)
	lw	a0, 16(sp)
	lw	a1, 20(sp)
	lw	a2, 24(sp)
	lw	a3, 28(sp)
	lw	a4, 32(sp)
	lw	a5, 36(sp)
	lw	a6, 40(sp)
	lw	a7, 44(sp)
	lw	t3, 48(sp)
	lw	t4, 52(sp)
	lw	t5, 56(sp)
	lw	t6, 60(sp)
	addi	sp, sp, 80
	mret
