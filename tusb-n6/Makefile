# tusb-n6: TinyUSB CDC device + FreeRTOS demo for QEMU -M stm32n6570-dk.
# Adapted from ~/freertos-m55/demo/Makefile.

KERNEL   := ../FreeRTOS-Kernel
PORT     := $(KERNEL)/portable/GCC/ARM_CM55_NTZ/non_secure
TINYUSB  ?= $(HOME)/tinyusb
CUBEN6   ?= $(HOME)/CubeN6/Drivers
HALDRV   := $(CUBEN6)/STM32N6xx_HAL_Driver
CMSISDEV := $(CUBEN6)/CMSIS/Device/ST/STM32N6xx/Include
CMSISCORE:= $(CUBEN6)/CMSIS/Include

CC      := arm-none-eabi-gcc
LD      := arm-none-eabi-gcc
OBJCOPY := arm-none-eabi-objcopy
SIZE    := arm-none-eabi-size

CPUFLAGS := -mcpu=cortex-m55 -mthumb -mfloat-abi=hard -mfpu=auto
TUSB_DEBUG ?= 0

DEFINES  := -DSTM32N657xx \
            -DCFG_TUSB_MCU=OPT_MCU_STM32N6 \
            -DBOARD_TUD_RHPORT=0 \
            -DBOARD_TUD_MAX_SPEED=OPT_MODE_FULL_SPEED \
            -DCFG_TUSB_DEBUG=$(TUSB_DEBUG) \
            -DNDEBUG

TARGET   := tusb-n6.elf
ifeq ($(DEVICE_ONLY),1)
DEFINES  += -DAPP_NO_HOST
TARGET   := tusb-cdc.elf
endif

INCLUDES := -I. -I$(KERNEL)/include -I$(PORT) -I$(TINYUSB)/src \
            -I$(HALDRV)/Inc -I$(CMSISDEV) -I$(CMSISCORE)

# -Og + full debug info: the ELF is meant to be stepped through with objdump
# / gdb when the QEMU gadget misbehaves.
CFLAGS   := $(CPUFLAGS) -Og -g3 -Wall -Wextra -ffunction-sections -fdata-sections \
            -std=gnu11 $(DEFINES) $(INCLUDES) -MMD -MP
ASFLAGS  := $(CPUFLAGS) -g

LDSCRIPT := tusb-n6.ld
LDFLAGS  := $(CPUFLAGS) -T $(LDSCRIPT) -nostartfiles -Wl,--gc-sections \
            -Wl,-Map=$(TARGET:.elf=.map) --specs=nosys.specs

OBJDIR := build/$(TARGET:.elf=)

# Vendor code warns loudly about its own style; keep our files strict.
VENDORWARN := -Wno-cast-align -Wno-unused-parameter

CSRCS := main.c board_n6.c startup.c usb_descriptors.c stm32n6xx_hal_msp.c usb_host.c

CSRCS += $(KERNEL)/tasks.c $(KERNEL)/list.c $(KERNEL)/queue.c \
         $(KERNEL)/timers.c $(KERNEL)/event_groups.c \
         $(KERNEL)/stream_buffer.c \
         $(KERNEL)/portable/MemMang/heap_4.c \
         $(PORT)/port.c $(PORT)/portasm.c

CSRCS += $(TINYUSB)/src/tusb.c \
         $(TINYUSB)/src/common/tusb_fifo.c \
         $(TINYUSB)/src/device/usbd.c \
         $(TINYUSB)/src/class/cdc/cdc_device.c \
         $(TINYUSB)/src/portable/synopsys/dwc2/dcd_dwc2.c \
         $(TINYUSB)/src/portable/synopsys/dwc2/dwc2_common.c

# Cube HAL subset actually reachable from board_n6.c (iterate on link errors):
#  hal        - HAL_Init / HAL_MspInit / weak time base
#  hal_cortex - HAL_NVIC_* used by HAL_Init
#  rcc/_ex    - HAL_RCC_OscConfig (HSE), HAL_RCCEx_PeriphCLKConfig (USB muxes)
#  pwr/_ex    - HAL_PWREx_* supply/VddUSB bits
HAL_SRCS := stm32n6xx_hal.c stm32n6xx_hal_cortex.c \
            stm32n6xx_hal_rcc.c stm32n6xx_hal_rcc_ex.c \
            stm32n6xx_hal_pwr.c stm32n6xx_hal_pwr_ex.c
CSRCS += $(addprefix $(HALDRV)/Src/,$(HAL_SRCS))

TUSB_OBJS  := tusb.o tusb_fifo.o usbd.o cdc_device.o dcd_dwc2.o dwc2_common.o
HAL_OBJS   := $(HAL_SRCS:.c=.o)
$(addprefix $(OBJDIR)/,$(TUSB_OBJS) $(HAL_OBJS)): CFLAGS += $(VENDORWARN)

VPATH := . $(KERNEL) $(KERNEL)/portable/MemMang $(PORT) \
         $(TINYUSB)/src $(TINYUSB)/src/common $(TINYUSB)/src/device \
         $(TINYUSB)/src/class/cdc $(TINYUSB)/src/portable/synopsys/dwc2 \
         $(HALDRV)/Src

OBJS := $(addprefix $(OBJDIR)/,$(addsuffix .o,$(basename $(notdir $(CSRCS)))))

all: $(TARGET) $(TARGET:.elf=.bin)

$(TARGET): $(OBJS) $(LDSCRIPT)
	$(LD) $(OBJS) $(LDFLAGS) -o $@
	$(SIZE) $@

$(TARGET:.elf=.bin): $(TARGET)
	$(OBJCOPY) -O binary $< $@

$(OBJDIR)/%.o: %.c | $(OBJDIR)
	$(CC) $(CFLAGS) -c $< -o $@

$(OBJDIR):
	mkdir -p $(OBJDIR)

clean:
	rm -rf $(OBJDIR) tusb-n6.elf tusb-n6.bin tusb-n6.map

.PHONY: all clean
-include $(OBJS:.o=.d)
