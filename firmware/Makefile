# STM32F411CEU6 Makefile - Native Toolchain
TARGET = dual_imu

BUILD_DIR = build

# Sources
C_SOURCES = \
Core/Src/main.c \
Core/Src/system_stm32f4xx.c \
Core/Src/usbd_cdc_if.c \
Core/Src/usbd_conf.c \
Core/Src/usbd_desc.c \
Core/Src/usb_device.c \
Drivers/Src/stm32f4xx_hal.c \
Drivers/Src/stm32f4xx_hal_cortex.c \
Drivers/Src/stm32f4xx_hal_dma.c \
Drivers/Src/stm32f4xx_hal_gpio.c \
Drivers/Src/stm32f4xx_hal_i2c.c \
Drivers/Src/stm32f4xx_hal_pcd.c \
Drivers/Src/stm32f4xx_hal_pcd_ex.c \
Drivers/Src/stm32f4xx_hal_rcc.c \
Drivers/Src/stm32f4xx_hal_rcc_ex.c \
Drivers/Src/stm32f4xx_hal_pwr.c \
Drivers/Src/stm32f4xx_hal_pwr_ex.c \
Drivers/Src/stm32f4xx_hal_flash.c \
Drivers/Src/stm32f4xx_hal_flash_ex.c \
Drivers/Src/stm32f4xx_ll_usb.c \
Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_core.c \
Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_ctlreq.c \
Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_ioreq.c \
Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Src/usbd_cdc.c

ASM_SOURCES = \
startup_stm32f411xe.s

# Toolchain
PREFIX = arm-none-eabi-
CC = $(PREFIX)gcc
AS = $(PREFIX)gcc -x assembler-with-cpp
CP = $(PREFIX)objcopy
SZ = $(PREFIX)size

# MCU
CPU = -mcpu=cortex-m4
FPU = -mfpu=fpv4-sp-d16
FLOAT-ABI = -mfloat-abi=hard
MCU = $(CPU) -mthumb $(FPU) $(FLOAT-ABI)

# C flags
C_DEFS = \
-DUSE_HAL_DRIVER \
-DSTM32F411xE \
-DHSE_VALUE=25000000

C_INCLUDES = \
-ICore/Inc \
-IDrivers/Inc \
-IDrivers/CMSIS/Device/ST/STM32F4xx/Include \
-IDrivers/CMSIS/Include \
-IMiddlewares/ST/STM32_USB_Device_Library/Core/Inc \
-IMiddlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc

CFLAGS = $(MCU) $(C_DEFS) $(C_INCLUDES) -O2 -Wall -fdata-sections -ffunction-sections -g

# Linker
LDSCRIPT = STM32F411CEUx_FLASH.ld
LIBS = -lc -lm -lnosys
LDFLAGS = $(MCU) -specs=nano.specs -T$(LDSCRIPT) $(LIBS) -Wl,--gc-sections -Wl,-Map=$(BUILD_DIR)/$(TARGET).map,--cref

# Build
all: $(BUILD_DIR)/$(TARGET).elf $(BUILD_DIR)/$(TARGET).bin

OBJECTS = $(addprefix $(BUILD_DIR)/,$(notdir $(C_SOURCES:.c=.o)))
vpath %.c $(sort $(dir $(C_SOURCES)))
OBJECTS += $(addprefix $(BUILD_DIR)/,$(notdir $(ASM_SOURCES:.s=.o)))
vpath %.s $(sort $(dir $(ASM_SOURCES)))

$(BUILD_DIR)/%.o: %.c Makefile | $(BUILD_DIR)
	$(CC) -c $(CFLAGS) $< -o $@

$(BUILD_DIR)/%.o: %.s Makefile | $(BUILD_DIR)
	$(AS) -c $(CFLAGS) $< -o $@

$(BUILD_DIR)/$(TARGET).elf: $(OBJECTS) Makefile
	$(CC) $(OBJECTS) $(LDFLAGS) -o $@
	$(SZ) $@

$(BUILD_DIR)/%.bin: $(BUILD_DIR)/%.elf | $(BUILD_DIR)
	$(CP) -O binary $< $@

$(BUILD_DIR):
	mkdir -p $@

clean:
	rm -rf $(BUILD_DIR)

flash: $(BUILD_DIR)/$(TARGET).bin
	dfu-util -a 0 -s 0x08000000:leave -D $<

.PHONY: all clean flash
