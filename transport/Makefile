KERNEL  := ../FreeRTOS-Kernel
PORT    := $(KERNEL)/portable/GCC/ARM_CM55_NTZ/non_secure
CC      := arm-none-eabi-gcc
LD      := arm-none-eabi-gcc
OBJCOPY := arm-none-eabi-objcopy

CPUFLAGS := -mcpu=cortex-m55 -mthumb -mfloat-abi=hard -mfpu=auto
CFLAGS   := $(CPUFLAGS) -O2 -g -Wall -Wextra -ffunction-sections -fdata-sections \
            -std=c11 -MMD -MP -I../demo -I$(KERNEL)/include -I$(PORT)
ASFLAGS  := $(CPUFLAGS) -g

LDSCRIPT := ../demo/freertos.ld.n6
TARGET   := transport-n6.elf
EXTRA    := -DN6_TARGET
CFLAGS   += $(EXTRA)
LDFLAGS  := $(CPUFLAGS) -T $(LDSCRIPT) -nostartfiles -Wl,--gc-sections \
            -Wl,-Map=$(TARGET:.elf=.map) --specs=nosys.specs

CSRCS := main.c ../demo/startup.c \
         $(KERNEL)/tasks.c $(KERNEL)/list.c $(KERNEL)/queue.c \
         $(KERNEL)/timers.c $(KERNEL)/event_groups.c \
         $(KERNEL)/portable/MemMang/heap_4.c \
         $(KERNEL)/stream_buffer.c \
         $(PORT)/port.c $(PORT)/portasm.c

OBJS := $(CSRCS:.c=.o)

all: $(TARGET) $(TARGET:.elf=.bin)

$(TARGET): $(OBJS) $(LDSCRIPT)
	$(LD) $(OBJS) $(LDFLAGS) -o $@

%.o: %.c
	$(CC) $(CFLAGS) -c $< -o $@

$(TARGET:.elf=.bin): $(TARGET)
	$(OBJCOPY) -O binary $< $@

clean:
	rm -f $(OBJS) $(OBJS:.o=.d) $(TARGET) $(TARGET:.elf=.bin) \
	      $(TARGET:.elf=.map)

-include $(OBJS:.o=.d)
.PHONY: all clean
