# ============================================================
# STM32G474 Bare-Metal Firmware Build System
# ============================================================

.DEFAULT_GOAL := build
.DELETE_ON_ERROR:

# ------------------------------------------------------------
# Project Configuration
# ------------------------------------------------------------

TARGET    := stm32g4_baremetal_template
BUILD_DIR := build

ELF := $(BUILD_DIR)/$(TARGET).elf
BIN := $(BUILD_DIR)/$(TARGET).bin
HEX := $(BUILD_DIR)/$(TARGET).hex
MAP := $(BUILD_DIR)/$(TARGET).map

# ------------------------------------------------------------
# Toolchain
# ------------------------------------------------------------

PREFIX  := arm-none-eabi-

CC      := $(PREFIX)gcc
GDB     := $(PREFIX)gdb
SIZE    := $(PREFIX)size
OBJCOPY := $(PREFIX)objcopy
OBJDUMP := $(PREFIX)objdump

OPENOCD := openocd
CMAKE   := cmake

# ------------------------------------------------------------
# CMSIS Configuration
# Override with: make build CMSIS_ROOT=/path/to/CMSIS
# ------------------------------------------------------------

ifeq ($(OS),Windows_NT)
    CMSIS_ROOT ?= C:/STM32/Drivers/CMSIS
else
    CMSIS_ROOT ?= CMSIS
endif

CMSIS_CORE   := $(CMSIS_ROOT)/Include
CMSIS_DEVICE := $(CMSIS_ROOT)/Device/ST/cmsis-device-g4/Include

# ------------------------------------------------------------
# Source Discovery
# ------------------------------------------------------------

SOURCE_DIRS := Algorithms \
               App \
               Board \
               Controllers \
               Core \
               Devices \
               Peripherals

# Recursive wildcard function
rwildcard = $(foreach d,$(wildcard $(1)/*),\
            $(call rwildcard,$(d),$(2)) \
            $(filter $(subst *,%,$(2)),$(d)))

C_SOURCES := $(sort $(foreach dir,$(SOURCE_DIRS),\
             $(call rwildcard,$(dir),*.c)))

ASM_SOURCES := Startup/startup_stm32g474ceux.s

C_OBJECTS := $(patsubst %.c,$(BUILD_DIR)/%.o,$(C_SOURCES))

ASM_OBJECTS := $(patsubst %.s,$(BUILD_DIR)/%.o,$(ASM_SOURCES))

OBJECTS := $(C_OBJECTS) $(ASM_OBJECTS)
DEPS    := $(OBJECTS:.o=.d)

# ------------------------------------------------------------
# Linker Script
# ------------------------------------------------------------

LINKER_SCRIPT ?= $(firstword $(wildcard *FLASH.ld))

# ------------------------------------------------------------
# Processor Configuration
# ------------------------------------------------------------

CPU_FLAGS := -mcpu=cortex-m4 \
             -mthumb \
             -mfpu=fpv4-sp-d16 \
             -mfloat-abi=hard

DEFINES := -DDEBUG \
           -DSTM32G474xx \
           -DSTM32 \
           -DSTM32G474CEUx \
           -DSTM32G4

# ------------------------------------------------------------
# Include Directories
# ------------------------------------------------------------

INCLUDE_DIRS := . \
                Inc \
                Algorithms \
                App \
                Board \
                Controllers \
                Core \
                Devices \
                Peripherals

INCLUDES := $(addprefix -I,$(INCLUDE_DIRS)) \
            -I"$(CMSIS_CORE)" \
            -I"$(CMSIS_DEVICE)"

# ------------------------------------------------------------
# Compiler Configuration
# ------------------------------------------------------------

OPT ?= -O0
APP_CHARACTERIZATION ?= 1
DEFINES += -DAPP_CHARACTERIZATION_MODE=$(APP_CHARACTERIZATION)

CFLAGS := $(CPU_FLAGS) \
          $(DEFINES) \
          $(INCLUDES) \
          $(OPT) \
          -std=gnu11 \
          -g3 \
          -Wall \
          -ffunction-sections \
          -fdata-sections \
          -fstack-usage \
          --specs=nano.specs

ASFLAGS := $(CPU_FLAGS) \
           $(DEFINES) \
           $(INCLUDES) \
           -g3 \
           -x assembler-with-cpp

# ------------------------------------------------------------
# Linker Configuration
# ------------------------------------------------------------

LDFLAGS = $(CPU_FLAGS) \
          -T"$(LINKER_SCRIPT)" \
          --specs=nano.specs \
          --specs=nosys.specs \
          -Wl,-Map=$(MAP) \
          -Wl,--gc-sections

LDLIBS := -Wl,--start-group \
          -lc \
          -lm \
          -Wl,--end-group

# Uncomment if printf needs floating-point support:
# LDFLAGS += -u _printf_float

# ------------------------------------------------------------
# OpenOCD Configuration
# ------------------------------------------------------------

OPENOCD_FLAGS := -f interface/stlink.cfg \
                 -f target/stm32g4x.cfg

# ------------------------------------------------------------
# Phony Targets
# ------------------------------------------------------------

.PHONY: all build clean check \
        build--pristine \
        flash flash--pristine flash--only \
        debug gdb reset erase \
        size info sources help

# ------------------------------------------------------------
# Build Operations
# ------------------------------------------------------------

all: build

build: check $(ELF) $(BIN) $(HEX)
	@echo Firmware build complete.

check:
	$(if $(LINKER_SCRIPT),,$(error No FLASH linker script found))
	$(if $(wildcard $(LINKER_SCRIPT)),,$(error Linker script not found))
	$(if $(wildcard $(CMSIS_CORE)/core_cm4.h),,$(error CMSIS core headers not found))
	$(if $(wildcard $(CMSIS_DEVICE)/stm32g474xx.h),,$(error STM32G474 device headers not found))
	$(if $(wildcard $(ASM_SOURCES)),,$(error Startup assembly not found))

# Compile C source files

$(BUILD_DIR)/%.o: %.c Makefile | check
	@$(CMAKE) -E make_directory "$(@D)"
	@echo CC $<
	@$(CC) $(CFLAGS) -MMD -MP \
		-MF "$(@:.o=.d)" \
		-MT "$@" \
		-c "$<" -o "$@"

# Compile assembly source files

$(BUILD_DIR)/%.o: %.s Makefile | check
	@$(CMAKE) -E make_directory "$(@D)"
	@echo AS $<
	@$(CC) $(ASFLAGS) -MMD -MP \
		-MF "$(@:.o=.d)" \
		-MT "$@" \
		-c "$<" -o "$@"

# Link firmware

$(ELF): $(OBJECTS) $(LINKER_SCRIPT) Makefile | check
	@$(CMAKE) -E make_directory "$(BUILD_DIR)"
	@echo LD $@
	@$(CC) $(OBJECTS) $(LDFLAGS) $(LDLIBS) -o "$@"
	@$(SIZE) "$@"

# Generate binary

$(BIN): $(ELF)
	@echo BIN $@
	@$(OBJCOPY) -O binary "$<" "$@"

# Generate Intel HEX

$(HEX): $(ELF)
	@echo HEX $@
	@$(OBJCOPY) -O ihex "$<" "$@"

# Automatically generated header dependencies

-include $(DEPS)

# ------------------------------------------------------------
# Cleaning Operations
# ------------------------------------------------------------

clean:
	@echo Cleaning standalone build artifacts...
	@$(CMAKE) -E rm -rf "$(BUILD_DIR)"

build--pristine:
	$(MAKE) clean
	$(MAKE) build

# ------------------------------------------------------------
# Flash Operations
# ------------------------------------------------------------

flash: build
	@echo Flashing firmware...
	$(OPENOCD) $(OPENOCD_FLAGS) \
		-c "program $(ELF) verify reset exit"

flash--only:
	@echo Flashing existing firmware without rebuilding...
	$(OPENOCD) $(OPENOCD_FLAGS) \
		-c "program $(ELF) verify reset exit"

flash--pristine:
	$(MAKE) clean
	$(MAKE) flash

# ------------------------------------------------------------
# Debug Operations
# ------------------------------------------------------------

debug: build
	@echo Starting OpenOCD debug server...
	$(OPENOCD) $(OPENOCD_FLAGS)

gdb:
	$(GDB) -q "$(ELF)" \
		-ex "set pagination off" \
		-ex "set remotetimeout 10" \
		-ex "target extended-remote 127.0.0.1:3333"

# ------------------------------------------------------------
# Target Operations
# ------------------------------------------------------------

reset:
	$(OPENOCD) $(OPENOCD_FLAGS) \
		-c "init; reset run; shutdown"

erase:
	@echo WARNING: Erasing all 512 KiB of main flash.
	$(OPENOCD) $(OPENOCD_FLAGS) \
		-c "init; reset halt; flash erase_address 0x08000000 0x80000; shutdown"

# ------------------------------------------------------------
# Information
# ------------------------------------------------------------

size: build
	@$(SIZE) "$(ELF)"

sources:
	@echo C source files:
	@$(foreach src,$(C_SOURCES),$(CMAKE) -E echo "$(src)" &&) $(CMAKE) -E echo "End of C sources"
	@echo Assembly sources:
	@echo $(ASM_SOURCES)

info:
	@echo ARM GCC:
	@$(CC) --version
	@echo ARM GDB:
	@$(GDB) --version
	@echo GNU Make:
	@$(MAKE) --version
	@echo OpenOCD:
	@$(OPENOCD) --version
	@echo CMake:
	@$(CMAKE) --version
	@echo CMSIS root: $(CMSIS_ROOT)
	@echo Linker script: $(LINKER_SCRIPT)

# ------------------------------------------------------------
# Help
# ------------------------------------------------------------

help:
	@echo ================================================
	@echo       STM32G474 Firmware Build System
	@echo ================================================
	@$(CMAKE) -E echo ""
	@echo BUILD COMMANDS
	@echo   make                  Build firmware
	@echo   make build            Incremental build
	@echo   make build--pristine  Clean and rebuild
	@echo   make clean            Remove build artifacts
	@$(CMAKE) -E echo ""
	@echo FLASH COMMANDS
	@echo   make flash            Build and flash
	@echo   make flash--only      Flash without building
	@echo   make flash--pristine  Clean, build and flash
	@$(CMAKE) -E echo ""
	@echo DEBUG COMMANDS
	@echo   make debug            Start OpenOCD server
	@echo   make gdb              Connect GDB
	@$(CMAKE) -E echo ""
	@echo TARGET COMMANDS
	@echo   make reset            Reset MCU
	@echo   make erase            Erase all main flash
	@$(CMAKE) -E echo ""
	@echo INFORMATION
	@echo   make size             Display firmware size
	@echo   make sources          List discovered sources
	@echo   make info             Display configuration
	@echo   make help             Display this menu
	@$(CMAKE) -E echo ""
	@echo ================================================
