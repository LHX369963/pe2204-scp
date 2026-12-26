# pe2204-scp

Standalone bare-metal RISC-V (RV32IMC) System Control Processor (SCP) firmware for the Phytium PE2204 (E2000Q) SoC / Phytium Pi V3.0, written in C and RISC-V assembly without an RTOS.

## Features

- **SCMI Server**: Mailbox transport and SCMI protocols for clock management, DVFS performance domains, power domains, reset domains, and thermal sensors.
- **Clock & PLL Control**: Fractional/integer PLL configuration, CPU cluster DVFS, OCN, DMU (DDR4), display controller (DC0/DC1) IRQ-driven pixel clock requests, and SE clock management.
- **Power & Reset Management**: Core/cluster power-on, power-off, and `CPU_SUSPEND` low-power transitions coordinated with TF-A BL31 PSCI v1.1; SoC cold/warm reset and `SE_WDT0` watchdog recovery.
- **Thermal Monitoring**: On-die PVT sensor polling and reporting over SCMI.
- **Boot Layout**: Produces a single `pe2204_scp.bin` image (`0x000000` flash offset) with the boot header at `0xf0` and a zero-filled `[0x1b8, 0x8000)` reserved window for the MBR/GPT partition table. When flashing an already-partitioned SD/eMMC card, skip `[0x1b8, 0x8000)` rather than overwriting it as one block.

## Requirements

- `riscv64-unknown-elf-gcc` (RV32IMC/ILP32 capable)
- LLVM 19 tools (`llvm-mc-19`, `ld.lld-19`, `llvm-objcopy-19`)
- `python3`

## Build & Verify

```sh
make
make check
```

Output image: `build/pe2204_scp.bin`.

## Related Repositories

- Documentation & full-stack build scripts: [phytiumpi-mainline](https://github.com/LHX369963/phytiumpi-mainline)
- Trusted Firmware-A (`pe2204` branch): [trusted-firmware-a](https://github.com/LHX369963/trusted-firmware-a)
- U-Boot (`pe2204-v3` branch): [u-boot](https://github.com/LHX369963/u-boot)
- Mainline Linux (`pe2204-v7.4` branch): [linux](https://github.com/LHX369963/linux)

## License

GPL-2.0-only. See [LICENSE](LICENSE).
