ROOT      := ..
TCH       := $(ROOT)/toolchain

CC        := $(TCH)/gcc/bin/arm-none-eabi-gcc.exe
OBJCOPY   := $(TCH)/gcc/bin/arm-none-eabi-objcopy.exe
SIZE      := $(TCH)/gcc/bin/arm-none-eabi-size.exe

OPENOCD   := $(TCH)/xpack-openocd-0.12.0-7/bin/openocd.exe
OPENOCD_SCRIPTS := $(TCH)/xpack-openocd-0.12.0-7/openocd/scripts
OPENOCD_CFG := openocd

TARGET    := gccdemo
BUILD     := build

LDSCRIPT  := $(ROOT)/Firmware/CMSIS/GD/GD32F30x/Source/GCC/Ld/gd32f303xB_flash.ld

INCS      := -I$(ROOT)/Firmware/CMSIS \
             -I$(ROOT)/Firmware/CMSIS/GD/GD32F30x/Include \
             -I$(ROOT)/Firmware/GD32F30x_standard_peripheral/Include \
             -I$(ROOT)/Utilities -I.

CFLAGS    := -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard \
             -Wall -Werror -Os -ffunction-sections -fdata-sections \
             -DUSE_STDPERIPH_DRIVER -DGD32F30X_HD -DARM_MATH_CM4 $(INCS)

ASFLAGS   := $(CFLAGS) -x assembler-with-cpp

LDFLAGS   := -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard \
             -T$(LDSCRIPT) -Wl,--gc-sections -Wl,-Map=$(BUILD)/$(TARGET).map \
             -specs=nano.specs -specs=nosys.specs

# source files (relative paths)
SRCS      := main.c systick.c gd32f30x_it.c \
             $(ROOT)/Firmware/CMSIS/GD/GD32F30x/Source/system_gd32f30x.c \
             $(ROOT)/Firmware/CMSIS/GD/GD32F30x/Source/GCC/startup_gd32f30x_hd.S \
             $(ROOT)/Firmware/GD32F30x_standard_peripheral/Source/gd32f30x_rcu.c \
             $(ROOT)/Firmware/GD32F30x_standard_peripheral/Source/gd32f30x_gpio.c \
             $(ROOT)/Firmware/GD32F30x_standard_peripheral/Source/gd32f30x_usart.c \
             $(ROOT)/Firmware/GD32F30x_standard_peripheral/Source/gd32f30x_misc.c \
             $(ROOT)/Firmware/GD32F30x_standard_peripheral/Source/gd32f30x_exti.c \
             $(ROOT)/Utilities/gd32f303CB_eval.c

# flat object list in build dir (no subdirs)
OBJS      := $(addprefix $(BUILD)/, $(notdir $(SRCS:.c=.o)))
OBJS      := $(OBJS:.S=.o)

.PHONY: all clean flash dirs

all: dirs $(BUILD)/$(TARGET).elf $(BUILD)/$(TARGET).hex $(BUILD)/$(TARGET).bin

dirs:
	cmd /c "if not exist $(BUILD) mkdir $(BUILD)"

# compile C - use vpath and flat build
$(BUILD)/main.o: main.c | $(BUILD)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD)/systick.o: systick.c | $(BUILD)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD)/gd32f30x_it.o: gd32f30x_it.c | $(BUILD)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD)/system_gd32f30x.o: $(ROOT)/Firmware/CMSIS/GD/GD32F30x/Source/system_gd32f30x.c | $(BUILD)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD)/startup_gd32f30x_hd.o: $(ROOT)/Firmware/CMSIS/GD/GD32F30x/Source/GCC/startup_gd32f30x_hd.S | $(BUILD)
	$(CC) $(ASFLAGS) -c $< -o $@

$(BUILD)/gd32f30x_rcu.o: $(ROOT)/Firmware/GD32F30x_standard_peripheral/Source/gd32f30x_rcu.c | $(BUILD)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD)/gd32f30x_gpio.o: $(ROOT)/Firmware/GD32F30x_standard_peripheral/Source/gd32f30x_gpio.c | $(BUILD)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD)/gd32f30x_usart.o: $(ROOT)/Firmware/GD32F30x_standard_peripheral/Source/gd32f30x_usart.c | $(BUILD)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD)/gd32f30x_misc.o: $(ROOT)/Firmware/GD32F30x_standard_peripheral/Source/gd32f30x_misc.c | $(BUILD)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD)/gd32f30x_exti.o: $(ROOT)/Firmware/GD32F30x_standard_peripheral/Source/gd32f30x_exti.c | $(BUILD)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD)/gd32f303CB_eval.o: $(ROOT)/Utilities/gd32f303CB_eval.c | $(BUILD)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD)/$(TARGET).elf: $(OBJS)
	$(CC) $(LDFLAGS) $(OBJS) -o $@
	$(SIZE) $@

$(BUILD)/$(TARGET).hex: $(BUILD)/$(TARGET).elf
	$(OBJCOPY) -O ihex $< $@

$(BUILD)/$(TARGET).bin: $(BUILD)/$(TARGET).elf
	$(OBJCOPY) -O binary $< $@

flash-pyocd: $(BUILD)/$(TARGET).hex
	pyocd flash -t gd32f303cb $<

flash: $(BUILD)/$(TARGET).elf
	$(OPENOCD) -s "$(OPENOCD_SCRIPTS)" -s "$(OPENOCD_CFG)" \
		-f openocd.cfg \
		-c "init; halt; flash write_image erase $(subst \,/,$(abspath $<)); reset run; exit"

clean:
	cmd /c "if exist $(BUILD) rmdir /s /q $(BUILD)"