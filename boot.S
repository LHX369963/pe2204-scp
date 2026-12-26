/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Bare-metal RV32 bootstrap for Phytium PE2204 SCP.
 *
 * BootROM enters at 0x60000000 and reads the 16-byte header at 0x600000f0.
 * Bytes [0x1b8, 0x8000) are left completely untouched for MBR/GPT tables.
 * Stage-2 at 0x60008000 runs early clock/QSPI setup, copies the SCP runtime
 * payload from 0x60008400 into SRAM 0x20000000, zeroes .bss, and enters
 * scp_main().
 */
	.option norelax
	.option rvc

	.section .boot, "ax"
	.globl _start
_start:
	csrci	mstatus, 8
	lla	a0, scp_stage2
	jr	a0

	.section .boot_header, "a"
	.word	_start, scp_image_end - 0x60000000, metadata, metadata_size

	.section .scp, "ax"
	.globl scp_stage2
scp_stage2:
	csrci	mstatus, 8
	lla	gp, scp_gp
	lla	sp, stack
	call	scp_early

	/* Copy .text + .rodata + .data from flash payload to SRAM. */
	lla	a0, scp_payload
	lla	a1, sram
	lla	a2, scp_data_end
	bgeu	a1, a2, 2f
1:
	lw	t0, 0(a0)
	sw	t0, 0(a1)
	addi	a0, a0, 4
	addi	a1, a1, 4
	bltu	a1, a2, 1b
2:
	/* Zero .bss [scp_data_end, scp_bss_end). */
	lla	a0, scp_data_end
	lla	a1, scp_bss_end
	bgeu	a0, a1, 4f
3:
	sw	zero, 0(a0)
	addi	a0, a0, 4
	bltu	a0, a1, 3b
4:
	fence	rw, rw
	fence.i
	call	scp_main
5:
	wfi
	j	5b
