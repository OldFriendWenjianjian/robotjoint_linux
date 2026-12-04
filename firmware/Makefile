# FOC joint servo firmware, CP2624 V02 (STM32G473CET6).
#   make        build build/foc_joint.elf/.hex/.bin and print the size
#   make test   build and run the PC unit tests in tests/
#   make flash  program over J-Link SWD with OpenOCD (pages of the image only)
#   make clean

TARGET   := foc_joint
BUILD    := build
PREFIX   ?= arm-none-eabi-
CC       := $(PREFIX)gcc
OBJCOPY  := $(PREFIX)objcopy
SIZE     := $(PREFIX)size
HOSTCC   ?= gcc
OPENOCD  ?= openocd

LDSCRIPT := linker/stm32g473ce_bank1.ld
SRCS     := $(sort $(wildcard src/*.c))
ASMS     := startup/startup_stm32g473xx.s
OBJS     := $(SRCS:src/%.c=$(BUILD)/%.o) $(ASMS:startup/%.s=$(BUILD)/%.o)

CPU      := -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
CFLAGS   := $(CPU) -std=gnu11 -O2 -g3 -ffunction-sections -fdata-sections \
            -fno-common -Wall -Wextra -DSTM32G473xx \
            -Iinclude -Icmsis/Include -Icmsis/Core -MMD -MP
ASFLAGS  := $(CPU) -g3
LDFLAGS  := $(CPU) -T$(LDSCRIPT) -Wl,--gc-sections -Wl,--no-warn-rwx-segments \
            -Wl,-Map=$(BUILD)/$(TARGET).map --specs=nano.specs -nostartfiles
LDLIBS   := -lm

# PC unit tests: pure C protocol, parser, storage and motor-model modules.
TEST_BIN    := $(BUILD)/tests/run_tests
TEST_SRCS   := $(sort $(wildcard tests/*.c)) src/joint_rs485.c src/joint_can.c \
               src/joint_command.c src/parameter_store.c src/calibration_store.c \
               src/position_store.c src/joint_arm.c src/arm_store.c
TEST_CFLAGS := -std=c11 -O1 -g -Wall -Wextra -Werror -Iinclude -Itests
# make test SANITIZE=1 adds ASan/UBSan (needs libasan and libubsan).
ifeq ($(SANITIZE),1)
TEST_CFLAGS += -fsanitize=address,undefined -fno-sanitize-recover=all
endif

.PHONY: all size test flash clean

all: $(BUILD)/$(TARGET).elf $(BUILD)/$(TARGET).hex $(BUILD)/$(TARGET).bin size

$(BUILD)/%.o: src/%.c Makefile | $(BUILD)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD)/%.o: startup/%.s Makefile | $(BUILD)
	$(CC) $(ASFLAGS) -c $< -o $@

$(BUILD)/$(TARGET).elf: $(OBJS) $(LDSCRIPT)
	$(CC) $(OBJS) $(LDFLAGS) $(LDLIBS) -o $@

$(BUILD)/$(TARGET).hex: $(BUILD)/$(TARGET).elf
	$(OBJCOPY) -O ihex $< $@

$(BUILD)/$(TARGET).bin: $(BUILD)/$(TARGET).elf
	$(OBJCOPY) -O binary $< $@

size: $(BUILD)/$(TARGET).elf
	$(SIZE) --format=berkeley $<

$(BUILD):
	@mkdir -p $@

test: $(TEST_BIN)
	$(TEST_BIN)

$(TEST_BIN): $(TEST_SRCS) $(wildcard tests/*.h) $(wildcard include/*.h) Makefile
	@mkdir -p $(dir $@)
	$(HOSTCC) $(TEST_CFLAGS) $(TEST_SRCS) -o $@ -lm

# OpenOCD "program" erases only the flash pages the ELF image covers (bank 1);
# it never mass-erases, so bank 2 storage and the reserved pages stay intact.
flash: $(BUILD)/$(TARGET).elf
	$(OPENOCD) -f interface/jlink.cfg -c "transport select swd" \
	    -f target/stm32g4x.cfg \
	    -c "program $< verify reset" -c shutdown

clean:
	rm -rf $(BUILD)

-include $(OBJS:.o=.d)
