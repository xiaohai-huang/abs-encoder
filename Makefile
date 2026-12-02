# awesome-abs-encoder firmware
#
# Pure GNU Make build for the STM32F103C8Tx (Cortex-M3).
#
#   make                     Debug build   -> build/Debug/awesome-abs-encoder.elf
#   make CONFIG=Release      Release build -> build/Release/awesome-abs-encoder.elf
#   make flash               build Debug and program via OpenOCD/ST-Link
#   make clean               remove build/
#   make size                show section sizes
#
# Toolchain:
#   By default arm-none-eabi-* must be on PATH.
#   Set GCC_PATH to another toolchain's bin directory if needed:
#       make GCC_PATH=/path/to/arm-none-eabi/bin
#
# The CubeMX-generated Makefile is not used by this project; this file is the
# authoritative firmware build.

TARGET      ?= awesome-abs-encoder
CONFIG      ?= Debug

BUILD_DIR   := build/$(CONFIG)
OBJ_DIR     := $(BUILD_DIR)/obj

PREFIX      ?= arm-none-eabi-
GCC_PATH    ?=
ifneq ($(GCC_PATH),)
CC          := $(GCC_PATH)/$(PREFIX)gcc
CXX         := $(GCC_PATH)/$(PREFIX)g++
AS          := $(GCC_PATH)/$(PREFIX)gcc -x assembler-with-cpp
OBJCOPY     := $(GCC_PATH)/$(PREFIX)objcopy
SIZE        := $(GCC_PATH)/$(PREFIX)size
else
CC          := $(PREFIX)gcc
CXX         := $(PREFIX)g++
AS          := $(PREFIX)gcc -x assembler-with-cpp
OBJCOPY     := $(PREFIX)objcopy
SIZE        := $(PREFIX)size
endif

CPU         := -mcpu=cortex-m3
MCU         := $(CPU) -mthumb

DEFS        := -DUSE_HAL_DRIVER -DSTM32F103xB
INCLUDES    := -ICore/Inc \
               -IDrivers/STM32F1xx_HAL_Driver/Inc \
               -IDrivers/STM32F1xx_HAL_Driver/Inc/Legacy \
               -IDrivers/CMSIS/Device/ST/STM32F1xx/Include \
               -IDrivers/CMSIS/Include \
               -IApp

OPT         := -Og
DEBUG_DEFS  := -DDEBUG
ifeq ($(CONFIG),Release)
OPT         := -Os
DEBUG_DEFS  :=
endif

COMMONFLAGS := $(MCU) $(DEFS) $(DEBUG_DEFS) $(INCLUDES) $(OPT) -Wall -g \
               -ffunction-sections -fdata-sections -funsigned-char \
               --specs=nano.specs --specs=nosys.specs

CFLAGS      := $(COMMONFLAGS) -std=c11
CXXFLAGS    := $(COMMONFLAGS) -std=c++11 -fno-exceptions -fno-rtti \
               -fno-threadsafe-statics -fno-unwind-tables
ASFLAGS     := $(MCU) $(DEFS) $(DEBUG_DEFS) $(INCLUDES) -g \
               --specs=nano.specs --specs=nosys.specs

LDSCRIPT    := STM32F103XX_FLASH.ld
LDFLAGS     := $(MCU) -T$(LDSCRIPT) -Wl,--gc-sections \
               -Wl,--print-memory-usage \
               -Wl,-Map=$(BUILD_DIR)/$(TARGET).map,--cref \
               --specs=nano.specs --specs=nosys.specs -lm

C_SOURCES   := $(wildcard Core/Src/*.c) \
               $(wildcard Drivers/STM32F1xx_HAL_Driver/Src/*.c)
CXX_SOURCES := $(wildcard App/*.cpp)
ASM_SOURCES := startup_stm32f103xb.s

C_OBJS      := $(patsubst %.c,$(OBJ_DIR)/%.o,$(C_SOURCES))
CXX_OBJS    := $(patsubst %.cpp,$(OBJ_DIR)/%.o,$(CXX_SOURCES))
ASM_OBJS    := $(patsubst %.s,$(OBJ_DIR)/%.o,$(ASM_SOURCES))
OBJS        := $(C_OBJS) $(CXX_OBJS) $(ASM_OBJS)
DEPS        := $(OBJS:.o=.d)

ELF         := $(BUILD_DIR)/$(TARGET).elf
HEX         := $(BUILD_DIR)/$(TARGET).hex
BIN         := $(BUILD_DIR)/$(TARGET).bin

OPENOCD           ?= openocd
OPENOCD_INTERFACE ?= interface/stlink.cfg
OPENOCD_TARGET    ?= target/stm32f1x.cfg

.PHONY: all clean flash size debug release

all: $(ELF) $(HEX) $(BIN)

$(ELF): $(OBJS)
	$(CXX) $(OBJS) $(LDFLAGS) -o $@
	$(SIZE) $@

$(HEX): $(ELF)
	$(OBJCOPY) -O ihex $< $@

$(BIN): $(ELF)
	$(OBJCOPY) -O binary -S $< $@

$(OBJ_DIR)/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -MMD -MP -c $< -o $@

$(OBJ_DIR)/%.o: %.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) -MMD -MP -c $< -o $@

$(OBJ_DIR)/%.o: %.s
	@mkdir -p $(dir $@)
	$(AS) $(ASFLAGS) -c $< -o $@

$(OBJ_DIR)/%.o: %.S
	@mkdir -p $(dir $@)
	$(AS) $(ASFLAGS) -c $< -o $@

flash: $(ELF)
	$(OPENOCD) -f $(OPENOCD_INTERFACE) -f $(OPENOCD_TARGET) \
		-c "program $(ELF) verify reset exit"

size: $(ELF)
	$(SIZE) $(ELF)

debug:
	$(MAKE) CONFIG=Debug all

release:
	$(MAKE) CONFIG=Release all

clean:
	rm -rf build

-include $(DEPS)
