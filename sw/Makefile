# ==============================================================================
#  sw/Makefile - build firmware.hex for the RV32I SoC
#    make                              -> build/firmware.{elf,bin,hex,dis,map}
#    make PREFIX=riscv64-unknown-elf-  (other toolchain prefix)
#    make install                      -> copy firmware.hex to ../fpga and ../tb
# ==============================================================================
PREFIX  ?= riscv-none-elf-
CC      := $(PREFIX)gcc
OBJCOPY := $(PREFIX)objcopy
OBJDUMP := $(PREFIX)objdump
SIZE    := $(PREFIX)size
PY      ?= python3

BUILD   := build
TARGET  := $(BUILD)/firmware
SRCS_S  := crt0.S
SRCS_C  := main.c

# rv32i: no M extension -> multiply/divide come from libgcc (__mulsi3 ...)
ARCH    := -march=rv32i -mabi=ilp32
CFLAGS  := $(ARCH) -O2 -g -Wall -Wextra -ffreestanding -fno-builtin \
           -ffunction-sections -fdata-sections -mstrict-align
LDFLAGS := $(ARCH) -nostartfiles -nostdlib -T link.ld -Wl,--gc-sections \
           -Wl,-Map=$(TARGET).map
LIBS    := -lgcc

.PHONY: all clean install

all: $(TARGET).hex $(TARGET).dis
	$(SIZE) $(TARGET).elf

$(BUILD):
	mkdir -p $(BUILD)

$(TARGET).elf: $(SRCS_S) $(SRCS_C) link.ld soc.h | $(BUILD)
	$(CC) $(CFLAGS) $(LDFLAGS) $(SRCS_S) $(SRCS_C) $(LIBS) -o $@

$(TARGET).bin: $(TARGET).elf
	$(OBJCOPY) -O binary -j .text -j .rodata -j .data $< $@

$(TARGET).hex: $(TARGET).bin bin2hex.py
	$(PY) bin2hex.py $< $@ 4096

$(TARGET).dis: $(TARGET).elf
	$(OBJDUMP) -d -S $< > $@

install: $(TARGET).hex
	cp $(TARGET).hex ../fpga/firmware.hex
	cp $(TARGET).hex ../tb/firmware.hex

clean:
	rm -rf $(BUILD)
