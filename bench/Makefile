# Builds the benchmark program and the simavr host that measures it.
#   make            build
#   make run        measure the bench envs of ../../RISC-V-emulator-AVR

OUT      := build
HEX      := ../../RISC-V-emulator-AVR/hex
RVFLAGS  := --target=riscv32 -mabi=ilp32 -O2 -ffreestanding -fno-builtin -nostdlib -fuse-ld=lld -T program.ld
PROGRAMS := $(OUT)/rv32im.bin $(OUT)/rv32imc.bin $(OUT)/rv32im-ram.bin

all: $(OUT)/spi-bench $(PROGRAMS)

$(OUT)/spi-bench: spi-bench.c
	mkdir -p $(OUT)
	$(CC) -O2 -Wall -Wextra -o $@ $< $$(pkg-config --cflags --libs simavr)

$(OUT)/rv32im.elf: ARCH = -march=rv32im -Wl,--defsym=CODE_ORIGIN=0x20000000
$(OUT)/rv32imc.elf: ARCH = -march=rv32imc -Wl,--defsym=CODE_ORIGIN=0x20000000
$(OUT)/rv32im-ram.elf: ARCH = -march=rv32im -Wl,--defsym=CODE_ORIGIN=0x80000000

.SECONDARY:

$(OUT)/%.elf: start.S program.c program.ld
	mkdir -p $(OUT)
	clang $(RVFLAGS) $(ARCH) -o $@ start.S program.c

$(OUT)/%.bin: $(OUT)/%.elf
	llvm-objcopy -O binary -j .text $< $@

run: all
	$(OUT)/spi-bench $(HEX)/bench_RV32IM.hex $(OUT)/rv32im.bin
	$(OUT)/spi-bench $(HEX)/bench_RV32IMC.hex $(OUT)/rv32imc.bin
	$(OUT)/spi-bench $(HEX)/bench_RV32IM_Zicsr.hex $(OUT)/rv32im.bin

.PHONY: all run
