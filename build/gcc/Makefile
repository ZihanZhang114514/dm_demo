# STM32H723VGTx —— arm-none-eabi-gcc 构建（替代 MDK/AC5，本机无 AC5 且 MDK 是 Lite 版）
# 用法:  make -C build/gcc -j8      产物: MDK-ARM/R1/R1.hex（Keil Assistant 的 Flash 按钮直接用它）
GNU       ?= $(HOME)/.local/opt/arm-gnu/usr
TOOLCHAIN ?= $(GNU)/bin
MULTIDIR  := thumb/v7e-m+dp/hard
CC      := $(TOOLCHAIN)/arm-none-eabi-gcc
OBJCOPY := $(TOOLCHAIN)/arm-none-eabi-objcopy
SIZE    := $(TOOLCHAIN)/arm-none-eabi-size

ROOT    := $(abspath $(CURDIR)/../..)
OUT     := $(ROOT)/MDK-ARM/R1
OBJDIR  := $(CURDIR)/obj
LDSCRIPT:= $(CURDIR)/link.ld

CPU     := -mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard
CFLAGS  := $(CPU) -O2 -g3 -Wall -Wno-unused-parameter -Wno-unused-variable \
           -fdata-sections -ffunction-sections -std=gnu11 -MMD -MP \
           -isystem $(GNU)/include/newlib
DEFS    := -DUSE_PWR_LDO_SUPPLY -DUSE_HAL_DRIVER -DSTM32H723xx
LDFLAGS := $(CPU) -T$(LDSCRIPT) -Wl,--gc-sections -Wl,-Map=$(OBJDIR)/R1.map \
           -Wl,--print-memory-usage \
           -L$(GNU)/lib/arm-none-eabi/newlib/$(MULTIDIR) \
           -L$(GNU)/lib/gcc/arm-none-eabi/10.3.1/$(MULTIDIR) \
           --specs=$(GNU)/lib/arm-none-eabi/newlib/$(MULTIDIR)/nano.specs \
           --specs=$(GNU)/lib/arm-none-eabi/newlib/$(MULTIDIR)/nosys.specs
LIBS    := -lc -lm -lnosys

include $(CURDIR)/sources.mk

C_OBJS := $(addprefix $(OBJDIR)/,$(notdir $(SRCS_C:.c=.o)))
S_OBJS := $(addprefix $(OBJDIR)/,$(notdir $(SRCS_S:.s=.o)))
OBJS   := $(C_OBJS) $(S_OBJS)

.PHONY: all clean size
all: $(OUT)/R1.hex size

define compile_c
$(OBJDIR)/$(notdir $(1:.c=.o)): $(1) | $(OBJDIR)
	@echo "  CC  $$(notdir $$<)"
	@$(CC) $(CFLAGS) $(DEFS) $(INCS) -c $$< -o $$@
endef
$(foreach f,$(SRCS_C),$(eval $(call compile_c,$(f))))

$(OBJDIR)/$(notdir $(SRCS_S:.s=.o)): $(SRCS_S) | $(OBJDIR)
	@echo "  AS  $(notdir $<)"
	@$(CC) $(CPU) -g3 -x assembler-with-cpp -c $< -o $@

$(OBJDIR):
	@mkdir -p $@

$(OUT)/R1.elf: $(OBJS) $(LDSCRIPT)
	@echo "  LD  R1.elf"
	@$(CC) $(LDFLAGS) $(OBJS) $(LIBS) -o $@

$(OUT)/R1.hex: $(OUT)/R1.elf
	@$(OBJCOPY) -O ihex $< $@
	@echo "  HEX $(OUT)/R1.hex"

size: $(OUT)/R1.elf
	@$(SIZE) $<

clean:
	@rm -rf $(OBJDIR) $(OUT)/R1.elf $(OUT)/R1.hex

-include $(wildcard $(OBJDIR)/*.d)
