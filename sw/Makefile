# ==============================================================================
#  sw/Makefile - build firmware.hex for the RV32I SoC
#    make                              -> build/firmware.{elf,bin,hex,dis,map}
#    make PREFIX=riscv64-unknown-elf-  (other toolchain prefix)
#    make install                      -> copy firmware.hex to ../fpga and ../tb
#    make SRCS_C="..." EXTRA=-DNO_F32  -> bench firmware, 16 KB IMEM
#    make SRCS_C="..." LDS=link_sim32k.ld HEX_WORDS=8192
#                                      -> 32 KB IMEM image, SIMULATION ONLY (no install)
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
SRCS_C  ?= main.c
LDS     ?= link.ld
HEX_WORDS ?= 4096
EXTRA   ?=

# rv32i: no M extension -> multiply/divide come from libgcc (__mulsi3 ...)
ARCH    := -march=rv32i -mabi=ilp32
CFLAGS  := $(ARCH) -O2 -g -Wall -Wextra -ffreestanding -fno-builtin \
           -ffunction-sections -fdata-sections -mstrict-align $(EXTRA)
LDFLAGS := $(ARCH) -nostartfiles -nostdlib -T $(LDS) -Wl,--gc-sections \
           -Wl,-Map=$(TARGET).map
LIBS    := -lgcc

.PHONY: all clean install

all: $(TARGET).hex $(TARGET).dis
	$(SIZE) $(TARGET).elf

$(BUILD):
	$(PY) -c "import os; os.makedirs('$(BUILD)', exist_ok=True)"

$(TARGET).elf: $(SRCS_S) $(SRCS_C) $(LDS) soc.h | $(BUILD)
	$(CC) $(CFLAGS) $(LDFLAGS) $(SRCS_S) $(SRCS_C) $(LIBS) -o $@

$(TARGET).bin: $(TARGET).elf
	$(OBJCOPY) -O binary -j .text -j .rodata -j .data $< $@

$(TARGET).hex: $(TARGET).bin bin2hex.py
	$(PY) bin2hex.py $< $@ $(HEX_WORDS)

$(TARGET).dis: $(TARGET).elf
	$(OBJDUMP) -d -S $< > $@

install: $(TARGET).hex
	cp $(TARGET).hex ../fpga/firmware.hex
	cp $(TARGET).hex ../tb/firmware.hex

clean:
	rm -rf $(BUILD)
