TARGET := omnihand_bootloader
BUILD_DIR := build

CC := arm-none-eabi-gcc
OBJCOPY := arm-none-eabi-objcopy
SIZE := arm-none-eabi-size

ROOT := ..
LINKER := STM32G474CETX_BOOT.ld

CFLAGS := -mcpu=cortex-m4 -mthumb -Og -g3 -ffunction-sections -fdata-sections
CFLAGS += -Wall -Wextra -Wno-unused-parameter
CFLAGS += -DSTM32G474xx -DUSE_HAL_DRIVER -DOMNIHAND_BOOTLOADER -DHSE_VALUE=8000000
CFLAGS += -IInc
CFLAGS += -I$(ROOT)/Core/Inc
CFLAGS += -I$(ROOT)/Drivers/CMSIS/Include
CFLAGS += -I$(ROOT)/Drivers/CMSIS/Device/ST/STM32G4xx/Include
CFLAGS += -I$(ROOT)/Drivers/STM32G4xx_HAL_Driver/Inc
CFLAGS += -I$(ROOT)/Drivers/STM32G4xx_HAL_Driver/Inc/Legacy
CFLAGS += -I$(ROOT)/Middlewares/ST/STM32_USB_Device_Library/Core/Inc
CFLAGS += -I$(ROOT)/Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc
CFLAGS += -I$(ROOT)/USB_Device/App
CFLAGS += -I$(ROOT)/USB_Device/Target

LDFLAGS := -T$(LINKER) -Wl,--gc-sections -Wl,-Map=$(BUILD_DIR)/$(TARGET).map
LDFLAGS += -mcpu=cortex-m4 -mthumb --specs=nano.specs --specs=nosys.specs

SOURCES := \
	Src/omnihand_bootloader.c \
	$(ROOT)/Core/Startup/startup_stm32g474cetx.s \
	$(ROOT)/Core/Src/system_stm32g4xx.c \
	$(ROOT)/Core/Src/syscalls.c \
	$(ROOT)/Core/Src/sysmem.c \
	$(ROOT)/USB_Device/App/usb_device.c \
	$(ROOT)/USB_Device/App/usbd_desc.c \
	$(ROOT)/USB_Device/App/usbd_cdc_if.c \
	$(ROOT)/USB_Device/Target/usbd_conf.c \
	$(ROOT)/Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_core.c \
	$(ROOT)/Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_ctlreq.c \
	$(ROOT)/Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_ioreq.c \
	$(ROOT)/Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Src/usbd_cdc.c \
	$(ROOT)/Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal.c \
	$(ROOT)/Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_cortex.c \
	$(ROOT)/Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_flash.c \
	$(ROOT)/Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_flash_ex.c \
	$(ROOT)/Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_gpio.c \
	$(ROOT)/Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_pcd.c \
	$(ROOT)/Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_pcd_ex.c \
	$(ROOT)/Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_pwr.c \
	$(ROOT)/Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_pwr_ex.c \
	$(ROOT)/Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_rcc.c \
	$(ROOT)/Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_rcc_ex.c \
	$(ROOT)/Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_uart.c \
	$(ROOT)/Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_uart_ex.c \
	$(ROOT)/Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_ll_usb.c

OBJECT_NAMES := $(notdir $(SOURCES))
OBJECTS := $(addprefix $(BUILD_DIR)/,$(OBJECT_NAMES:.c=.o))
OBJECTS := $(OBJECTS:.s=.o)
VPATH := $(sort $(dir $(SOURCES)))

all: $(BUILD_DIR)/$(TARGET).elf $(BUILD_DIR)/$(TARGET).bin $(BUILD_DIR)/$(TARGET).hex

$(BUILD_DIR)/$(TARGET).elf: $(OBJECTS) $(LINKER)
	$(CC) $(OBJECTS) $(LDFLAGS) -o $@
	$(SIZE) $@

$(BUILD_DIR)/%.o: %.c
	-@if not exist "$(BUILD_DIR)" mkdir "$(BUILD_DIR)"
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD_DIR)/%.o: %.s
	-@if not exist "$(BUILD_DIR)" mkdir "$(BUILD_DIR)"
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD_DIR)/$(TARGET).bin: $(BUILD_DIR)/$(TARGET).elf
	$(OBJCOPY) -O binary $< $@

$(BUILD_DIR)/$(TARGET).hex: $(BUILD_DIR)/$(TARGET).elf
	$(OBJCOPY) -O ihex $< $@

clean:
	@if exist "$(BUILD_DIR)" rmdir /s /q "$(BUILD_DIR)"

.PHONY: all clean
