##############################################################################
# Makefile для v2 — STM32F302R8, чистий C, GNU Tools for STM32 14.3
# Використання:
#   make          — зібрати
#   make clean    — очистити
#   make flash    — прошити через st-flash
##############################################################################

TARGET = v2

# ── Шляхи ──────────────────────────────────────────────────────────────────
PROJECT_ROOT = /home/vlad/STM32CubeIDE/workspace_new1/v2
BUILD_DIR    = $(PROJECT_ROOT)/Debug

TOOLCHAIN    = /home/vlad/.local/share/stm32cube/bundles/gnu-tools-for-stm32/14.3.1+st.2/bin/arm-none-eabi

CC      = $(TOOLCHAIN)-gcc
AS      = $(TOOLCHAIN)-gcc -x assembler-with-cpp
LD      = $(TOOLCHAIN)-gcc
OBJCOPY = $(TOOLCHAIN)-objcopy
SIZE    = $(TOOLCHAIN)-size

LINKER_SCRIPT = $(PROJECT_ROOT)/STM32F302R8TX_FLASH.ld

# ── Вихідні файли ──────────────────────────────────────────────────────────

# Startup (асемблер)
S_SOURCES = \
	$(PROJECT_ROOT)/Drivers/CMSIS/Device/ST/STM32F3xx/Source/Templates/gcc/startup_stm32f302x8.s

# Код проекту
C_SOURCES = \
	$(PROJECT_ROOT)/Core/Src/main.c \
	$(PROJECT_ROOT)/Core/Src/encoder.c \
	$(PROJECT_ROOT)/Core/Src/esp8266.c \
	$(PROJECT_ROOT)/Core/Src/motor_control.c \
	$(PROJECT_ROOT)/Core/Src/stm32f3xx_hal_msp.c \
	$(PROJECT_ROOT)/Core/Src/stm32f3xx_it.c \
	$(PROJECT_ROOT)/Core/Src/system_stm32f3xx.c

# HAL драйвери — тільки ті що реально використовуються
C_SOURCES += \
	$(PROJECT_ROOT)/Drivers/STM32F3xx_HAL_Driver/Src/stm32f3xx_hal.c \
	$(PROJECT_ROOT)/Drivers/STM32F3xx_HAL_Driver/Src/stm32f3xx_hal_cortex.c \
	$(PROJECT_ROOT)/Drivers/STM32F3xx_HAL_Driver/Src/stm32f3xx_hal_rcc.c \
	$(PROJECT_ROOT)/Drivers/STM32F3xx_HAL_Driver/Src/stm32f3xx_hal_rcc_ex.c \
	$(PROJECT_ROOT)/Drivers/STM32F3xx_HAL_Driver/Src/stm32f3xx_hal_gpio.c \
	$(PROJECT_ROOT)/Drivers/STM32F3xx_HAL_Driver/Src/stm32f3xx_hal_dma.c \
	$(PROJECT_ROOT)/Drivers/STM32F3xx_HAL_Driver/Src/stm32f3xx_hal_pwr.c \
	$(PROJECT_ROOT)/Drivers/STM32F3xx_HAL_Driver/Src/stm32f3xx_hal_pwr_ex.c \
	$(PROJECT_ROOT)/Drivers/STM32F3xx_HAL_Driver/Src/stm32f3xx_hal_flash.c \
	$(PROJECT_ROOT)/Drivers/STM32F3xx_HAL_Driver/Src/stm32f3xx_hal_flash_ex.c \
	$(PROJECT_ROOT)/Drivers/STM32F3xx_HAL_Driver/Src/stm32f3xx_hal_tim.c \
	$(PROJECT_ROOT)/Drivers/STM32F3xx_HAL_Driver/Src/stm32f3xx_hal_tim_ex.c \
	$(PROJECT_ROOT)/Drivers/STM32F3xx_HAL_Driver/Src/stm32f3xx_hal_uart.c \
	$(PROJECT_ROOT)/Drivers/STM32F3xx_HAL_Driver/Src/stm32f3xx_hal_uart_ex.c \
	$(PROJECT_ROOT)/Drivers/STM32F3xx_HAL_Driver/Src/stm32f3xx_hal_i2c.c \
	$(PROJECT_ROOT)/Drivers/STM32F3xx_HAL_Driver/Src/stm32f3xx_hal_i2c_ex.c \
	$(PROJECT_ROOT)/Drivers/STM32F3xx_HAL_Driver/Src/stm32f3xx_hal_exti.c

# ── Include шляхи ──────────────────────────────────────────────────────────
C_INCLUDES = \
	-I$(PROJECT_ROOT)/Core/Inc \
	-I$(PROJECT_ROOT)/Drivers/STM32F3xx_HAL_Driver/Inc \
	-I$(PROJECT_ROOT)/Drivers/STM32F3xx_HAL_Driver/Inc/Legacy \
	-I$(PROJECT_ROOT)/Drivers/CMSIS/Device/ST/STM32F3xx/Include \
	-I$(PROJECT_ROOT)/Drivers/CMSIS/Include

# ── Дефайни ────────────────────────────────────────────────────────────────
C_DEFS = \
	-DUSE_HAL_DRIVER \
	-DSTM32F302x8

# ── Прапори компілятора ─────────────────────────────────────────────────────
CPU     = -mcpu=cortex-m4
FPU     = -mfpu=fpv4-sp-d16
FLOAT   = -mfloat-abi=hard
THUMB   = -mthumb

CFLAGS  = $(CPU) $(FPU) $(FLOAT) $(THUMB)
CFLAGS += $(C_DEFS) $(C_INCLUDES)
CFLAGS += -Wall -Wextra -fdata-sections -ffunction-sections
CFLAGS += -g -gdwarf-2 -O0        # Debug: без оптимізації, з відладочними символами

ASFLAGS = $(CPU) $(FPU) $(FLOAT) $(THUMB) $(C_DEFS) $(C_INCLUDES)

LDFLAGS  = $(CPU) $(FPU) $(FLOAT) $(THUMB)
LDFLAGS += -T$(LINKER_SCRIPT)
LDFLAGS += --specs=nosys.specs --specs=nano.specs
LDFLAGS += -Wl,-Map=$(BUILD_DIR)/$(TARGET).map,--cref
LDFLAGS += -Wl,--gc-sections
LDFLAGS += -Wl,--start-group -lc -lm -Wl,--end-group
LDFLAGS += -u _write

# ── Генерація списку об'єктів ───────────────────────────────────────────────
OBJECTS  = $(addprefix $(BUILD_DIR)/,$(notdir $(C_SOURCES:.c=.o)))
OBJECTS += $(addprefix $(BUILD_DIR)/,$(notdir $(S_SOURCES:.s=.o)))

# vpath — щоб make знаходив .c і .s файли з різних директорій
vpath %.c $(sort $(dir $(C_SOURCES)))
vpath %.s $(sort $(dir $(S_SOURCES)))

# ── Правила збірки ──────────────────────────────────────────────────────────
.PHONY: all clean flash

all: $(BUILD_DIR)/$(TARGET).elf $(BUILD_DIR)/$(TARGET).bin
	$(SIZE) $(BUILD_DIR)/$(TARGET).elf

# Компіляція C файлів
$(BUILD_DIR)/%.o: %.c | $(BUILD_DIR)
	@echo "[CC] $<"
	$(CC) -c $(CFLAGS) -std=gnu11 -MMD -MP -MF"$(BUILD_DIR)/$(*F).d" -o $@ $<

# Компіляція startup асемблера
$(BUILD_DIR)/%.o: %.s | $(BUILD_DIR)
	@echo "[AS] $<"
	$(AS) -c $(ASFLAGS) -o $@ $<

# Лінкування
$(BUILD_DIR)/$(TARGET).elf: $(OBJECTS)
	@echo "[LD] $@"
	$(LD) $(OBJECTS) $(LDFLAGS) -o $@
	@echo "Done: $@"

# Бінарник для прошивки
$(BUILD_DIR)/$(TARGET).bin: $(BUILD_DIR)/$(TARGET).elf
	$(OBJCOPY) -O binary $< $@

# Створення директорії
$(BUILD_DIR):
	mkdir -p $@

# Підтягуємо автоматично згенеровані залежності
-include $(wildcard $(BUILD_DIR)/*.d)

clean:
	rm -rf $(BUILD_DIR)

# ── Прошивка ────────────────────────────────────────────────────────────────
flash: $(BUILD_DIR)/$(TARGET).bin
	sudo st-flash write $(BUILD_DIR)/$(TARGET).bin 0x08000000