KERNEL  := ../FreeRTOS-Kernel
PORT    := $(KERNEL)/portable/GCC/ARM_CM55_NTZ/non_secure
CC      := arm-none-eabi-gcc
LD      := arm-none-eabi-gcc
OBJCOPY := arm-none-eabi-objcopy

CPUFLAGS := -mcpu=cortex-m55 -mthumb -mfloat-abi=hard -mfpu=auto
CFLAGS   := $(CPUFLAGS) -O2 -g -Wall -Wextra -ffunction-sections -fdata-sections \
            -std=c11 -MMD -MP -I. -I$(KERNEL)/include -I$(PORT)
ASFLAGS  := $(CPUFLAGS) -g

LDSCRIPT := freertos.ld
EXTRA    :=
N6_SRCS  :=
TARGET   := demo.elf
ifeq ($(N6),1)
LDSCRIPT   := freertos.ld.n6
TARGET     := demo-n6.elf
EXTRA      := -DN6_TARGET
N6_SRCS    := test_n6.c test_n6_periph.c
endif
CFLAGS   += $(EXTRA)

LDFLAGS  := $(CPUFLAGS) -T $(LDSCRIPT) -nostartfiles -Wl,--gc-sections \
            -Wl,-Map=$(TARGET:.elf=.map) --specs=nosys.specs

CSRCS := main.c startup.c $(N6_SRCS) \
         $(KERNEL)/tasks.c $(KERNEL)/list.c $(KERNEL)/queue.c \
         $(KERNEL)/timers.c $(KERNEL)/event_groups.c \
         $(KERNEL)/portable/MemMang/heap_4.c \
         $(KERNEL)/stream_buffer.c \
         $(PORT)/port.c $(PORT)/portasm.c \

OBJS := $(CSRCS:.c=.o)

all: $(TARGET) $(TARGET:.elf=.bin)

$(TARGET): $(OBJS) $(LDSCRIPT)
	$(LD) $(OBJS) $(LDFLAGS) -o $@

%.o: %.c
	$(CC) $(CFLAGS) -c $< -o $@

$(TARGET:.elf=.bin): $(TARGET)
	$(OBJCOPY) -O binary $< $@

clean:
	rm -f $(OBJS) $(OBJS:.o=.d) demo.elf demo.bin demo.map \
	      demo-n6.elf demo-n6.bin demo-n6.map

-include $(OBJS:.o=.d)
.PHONY: all clean
