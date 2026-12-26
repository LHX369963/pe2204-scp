# SPDX-License-Identifier: GPL-2.0-only
# Standalone bare-metal RV32 SCP firmware for Phytium PE2204 (Phytium Pi)

CC      := riscv64-unknown-elf-gcc
AS      := llvm-mc-19
LD      := ld.lld-19
OBJCOPY := llvm-objcopy-19
OBJDUMP := riscv64-unknown-elf-objdump
SIZE    := riscv64-unknown-elf-size

BUILD   := build
CFLAGS  := -std=gnu11 -Os -march=rv32imc_zicsr -mabi=ilp32 -mno-relax \
           -ffreestanding -fno-common -fomit-frame-pointer -fno-strict-aliasing \
           -ffunction-sections -fdata-sections \
           -Wall -Wextra -Werror -Wmissing-prototypes -Wstrict-prototypes \
           -Wshadow -Wundef -MMD -MP
ASFLAGS := -march=rv32imc_zicsr -mabi=ilp32 -mno-relax -ffreestanding \
           -Wall -Wextra -Werror
LIBGCC  := $(shell $(CC) $(CFLAGS) -print-libgcc-file-name)

SRCS    := main.c scmi.c clock.c power.c reset.c thermal.c vendor.c
OBJS    := $(BUILD)/vectors.o $(addprefix $(BUILD)/,$(SRCS:.c=.o))

.PHONY: all clean check

all: $(BUILD)/pe2204_scp.bin

$(BUILD):
	mkdir -p $(BUILD)

$(BUILD)/vectors.o: vectors.S | $(BUILD)
	$(CC) $(ASFLAGS) -c $< -o $@

$(BUILD)/%.o: %.c scp.h | $(BUILD)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD)/early.o: early.c scp.h | $(BUILD)
	$(CC) $(CFLAGS) -mcmodel=medany -c $< -o $@

$(BUILD)/scp.elf: $(OBJS) scp.ld | $(BUILD)
	$(LD) -m elf32lriscv --no-relax --gc-sections -T scp.ld -o $@ $(OBJS) $(LIBGCC)

$(BUILD)/scp.bin: $(BUILD)/scp.elf
	$(OBJCOPY) -O binary $< $@

$(BUILD)/boot.o: boot.S | $(BUILD)
	$(AS) -triple=riscv32 -mattr=+c,+zicsr -filetype=obj $< -o $@

$(BUILD)/boot.bin: $(BUILD)/boot.o $(BUILD)/early.o $(BUILD)/scp.elf boot.ld | $(BUILD)
	$(LD) -m elf32lriscv --no-relax -T boot.ld --just-symbols=$(BUILD)/scp.elf \
		--oformat=binary -o $@ $(BUILD)/boot.o $(BUILD)/early.o

$(BUILD)/pe2204_scp.bin: $(BUILD)/boot.bin $(BUILD)/scp.bin
	python3 -c 'boot = open("$(BUILD)/boot.bin", "rb").read(); scp = open("$(BUILD)/scp.bin", "rb").read(); assert len(boot) == 0x8400, f"boot.bin size {hex(len(boot))} != 0x8400"; open("$@", "wb").write(boot + scp)'

check: $(BUILD)/pe2204_scp.bin $(BUILD)/scp.elf
	$(SIZE) $(BUILD)/scp.elf
	python3 -c 'import struct; d = open("$(BUILD)/pe2204_scp.bin", "rb").read(); hdr = struct.unpack_from("<4I", d, 0xf0); print(f"total={len(d)} B ({len(d)/1024:.1f} KiB) hdr=({hex(hdr[0])}, {hex(hdr[1])}, {hex(hdr[2])}, {hex(hdr[3])})"); assert hdr[0] == 0x60000000; assert hdr[1] == len(d); assert hdr[2] == 0x6003fc00; assert hdr[3] == 0xa0; assert all(b == 0 for b in d[0x1b8:0x8000]), "MBR/GPT region [0x1b8, 0x8000) is not empty!"'

clean:
	rm -rf $(BUILD)

-include $(OBJS:.o=.d) $(BUILD)/early.d
