/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * BootROM flash/SD image layout for bare-metal PE2204 RV32 SCP.
 *
 *   0x60000000 .. 0x600000ef : RV32 boot stub (jumps directly to 0x60008000)
 *   0x600000f0 .. 0x600000ff : 16-byte BootROM header
 *   0x60000100 .. 0x60007fff : Empty (preserves MBR [0x1b8, 0x200) and GPT [0x200, 0x4400))
 *   0x60008000 .. 0x600083ff : Stage-2 early init + SRAM relocator
 *   0x60008400 ..            : SCP SRAM payload (.text + .rodata + .data)
 */
SECTIONS {
	.boot 0x60000000 : {
		*(.boot)
		. = 0x600000f0;
		*(.boot_header)
		ASSERT(. <= 0x600001b8, "Boot stub overlaps MBR partition table")
	}

	.scp 0x60008000 : {
		*(.scp)
		*(.latch)
		*(.text .text.*)
		*(.rodata .rodata.* .srodata .srodata.*)
		ASSERT(. <= 0x60008400, "Stage-2 early init exceeds 1 KiB slot")
		. = 0x60008400;
	}

	/DISCARD/ : {
		*(.comment)
		*(.eh_frame*)
		*(.riscv.attributes)
	}
}

metadata      = 0x6003fc00;
metadata_size = 0xa0;
sram          = 0x20000000;
stack         = 0x20020000;
scp_payload   = 0x60008400;
scp_image_end = scp_payload + (scp_data_end - sram);
