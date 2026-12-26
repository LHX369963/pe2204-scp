/* SPDX-License-Identifier: GPL-2.0-only */
/* Linker script for bare-metal PE2204 RV32 SCP runtime (128 KiB SRAM). */
OUTPUT_ARCH(riscv)
ENTRY(scp_main)

MEMORY {
	SRAM (rwx) : ORIGIN = 0x20000000, LENGTH = 128K
}

SECTIONS {
	.text 0x20000000 : {
		KEEP(*(.text.vectors))
		*(.text .text.*)
	} > SRAM

	.rodata : ALIGN(4) {
		*(.rodata .rodata.* .srodata .srodata.*)
		. = ALIGN(4);
	} > SRAM

	.data : ALIGN(4) {
		*(.data .data.*)
		scp_gp = . + 0x800;
		*(.sdata .sdata.*)
		. = ALIGN(4);
		scp_data_end = .;
	} > SRAM

	.bss (NOLOAD) : ALIGN(4) {
		*(.sbss .sbss.*)
		*(.bss .bss.*)
		*(COMMON)
		. = ALIGN(4);
		scp_bss_end = .;
	} > SRAM

	ASSERT(scp_bss_end <= 0x2001e000, "SCP runtime overflows SRAM stack reserve")

	/DISCARD/ : {
		*(.comment)
		*(.eh_frame*)
		*(.riscv.attributes)
	}
}
