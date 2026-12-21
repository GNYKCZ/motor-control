# Bare-metal STM32F103C8 Flexible Joint PIL + DWT->CYCCNT WCET Firmware
CC      := arm-none-eabi-gcc
OBJCOPY := arm-none-eabi-objcopy
SIZE    := arm-none-eabi-size

BUILD_DIR ?= ../../build/stm32f103_flex_pil
TARGET    := $(BUILD_DIR)/stm32f103_flex_pil

CMSIS_INC := ../stm32f103/Drivers/CMSIS/Include
DEV_INC   := ../stm32f103/Drivers/CMSIS/Device/ST/STM32F1xx/Include
CORE_DIR  := ../../control_core

CFLAGS := -mcpu=cortex-m3 -mthumb -mfloat-abi=soft \
          -std=c99 -O2 -g \
          -ffunction-sections -fdata-sections -fno-common \
          -Wall -Wextra -Werror -pedantic -fstack-usage \
          -DSTM32F103xB \
          -Isrc -I$(CORE_DIR) -isystem $(CMSIS_INC) -isystem $(DEV_INC)

ifdef PIL_UART_BAUD
CFLAGS += -DPIL_UART_BAUD=$(PIL_UART_BAUD)u
endif

LDFLAGS := -mcpu=cortex-m3 -mthumb -mfloat-abi=soft \
           -T stm32f103c8.ld \
           -nostartfiles -Wl,--gc-sections -Wl,-Map=$(TARGET).map \
           --specs=nano.specs --specs=nosys.specs -lm

SRCS := src/startup_stm32f103c8_gcc.c \
        src/board_pil.c \
        src/main_pil.c \
        $(CORE_DIR)/flex_joint_ctrl.c \
        $(CORE_DIR)/flex_pil_protocol.c

OBJS := $(patsubst %.c,$(BUILD_DIR)/%.o,$(notdir $(SRCS)))

vpath %.c src $(CORE_DIR)

.PHONY: all clean budget

all: $(TARGET).elf $(TARGET).hex $(TARGET).bin budget

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(BUILD_DIR)/%.o: %.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) -c $< -o $@

$(TARGET).elf: $(OBJS) stm32f103c8.ld
	$(CC) $(OBJS) $(LDFLAGS) -o $@

$(TARGET).hex: $(TARGET).elf
	$(OBJCOPY) -O ihex $< $@

$(TARGET).bin: $(TARGET).elf
	$(OBJCOPY) -O binary $< $@

budget: $(TARGET).elf
	@echo "=== STM32F103C8 Memory Size Report ==="
	$(SIZE) -A -d $(TARGET).elf
	$(SIZE) $(TARGET).elf
	@echo "=== Per-Function Static Stack Usage (.su) ==="
	@cat $(BUILD_DIR)/*.su | sort -k2 -nr | head -n 25
	@python3 -c "import subprocess, sys; out=subprocess.check_output(['$(SIZE)', '$(TARGET).elf'], text=True).splitlines()[1].split(); text,data,bss=int(out[0]),int(out[1]),int(out[2]); flash=text+data; ram=data+bss; print(f'Budget check: Flash={flash}/65536 B ({100*flash/65536:.1f}%), StaticRAM={ram}/18432 B (+2048 B stack = {ram+2048}/20480 B)'); sys.exit(0 if flash<=65536 and ram<=18432 else 1)"

clean:
	rm -rf $(BUILD_DIR)
