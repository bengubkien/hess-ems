# Command-line ARM Cortex-M4F build for hess-ems on NUCLEO-G474RE.
#
#   make [VARIANT=1|2] [ARM_BIN=<dir of arm-none-eabi-gcc>]
#
# Variants:
#   1: NN weights in Flash (baseline comparison)
#   2: NN weights placed in zero-wait-state RAM via .data.nn (default production build)

VARIANT ?= 2
ARM_BIN ?=

ifeq ($(VARIANT),1)
VFLAGS :=
else ifeq ($(VARIANT),2)
VFLAGS := -DNN_SECTION='__attribute__((section(".data.nn")))'
else
$(error VARIANT must be 1 (Flash NN) or 2 (RAM NN))
endif

TC      := $(if $(ARM_BIN),"$(ARM_BIN)"/,)
CC      := $(TC)arm-none-eabi-gcc
OBJCOPY := $(TC)arm-none-eabi-objcopy
SIZE    := $(TC)arm-none-eabi-size
NM      := $(TC)arm-none-eabi-nm

BUILD := build/v$(VARIANT)
ELF   := $(BUILD)/hess_ems.elf
BIN   := $(BUILD)/hess_ems.bin
MAP   := $(BUILD)/hess_ems.map
HDR   := $(BUILD)/build_info.h
LD    := STM32G474RETX_FLASH.ld

MCU          := -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
COMMON_FLAGS := $(MCU) -std=gnu11 -O3 -fno-math-errno -ffunction-sections -fdata-sections -Wall \
                -DUSE_HAL_DRIVER -DSTM32G474xx
FLAGS_STR    := $(strip $(COMMON_FLAGS) $(if $(filter 2,$(VARIANT)),-DNN_SECTION=.data.nn,))
APP_WARN     := -Wextra -Werror -Wshadow -Wdouble-promotion -Wfloat-conversion

INC := -ICore/Inc -IDrivers/STM32G4xx_HAL_Driver/Inc -IDrivers/STM32G4xx_HAL_Driver/Inc/Legacy \
       -IDrivers/CMSIS/Device/ST/STM32G4xx/Include -IDrivers/CMSIS/Include \
       -IApp/common -IApp/model -IApp/costate -IApp/ems -IApp/pil -IApp/bench -IApp/generated \
       -I$(BUILD)

CORE_SRC := $(wildcard Core/Src/*.c)
HAL_SRC  := $(wildcard Drivers/STM32G4xx_HAL_Driver/Src/*.c)
APP_SRC  := $(wildcard App/*/*.c)
ASM_SRC  := Core/Startup/startup_stm32g474retx.s

APP_OBJ := $(addprefix $(BUILD)/obj/,$(APP_SRC:.c=.o))
OBJ     := $(APP_OBJ) $(addprefix $(BUILD)/obj/,$(CORE_SRC:.c=.o) $(HAL_SRC:.c=.o) $(ASM_SRC:.s=.o))

GIT_REV := $(or $(strip $(shell git rev-parse --short HEAD 2>/dev/null)),unknown)
GIT_STR := $(GIT_REV)$(if $(strip $(shell git status --porcelain 2>/dev/null)),-dirty)

HASH := \#
define HDR_TEXT
/* Written by firmware/Makefile; do not edit. */
$(HASH)define EMS_CFLAGS "$(FLAGS_STR)"
$(HASH)define EMS_GIT "$(GIT_STR)"
endef

$(shell mkdir -p $(BUILD))
ifneq ($(file <$(HDR)),$(HDR_TEXT))
$(file >$(HDR),$(HDR_TEXT))
endif

# Guard against double-precision helpers AND slow libm transcendentals in App/ objects.
FORBIDDEN := ^(__aeabi_d.*|__aeabi_.*2d|__extend.*df.*|__trunc.*df.*|sqrt|exp|expf|tanh|tanhf|sinh|sinhf|floor|floorf|fabs|fmin|fminf|fmax|fmaxf)$$

.PHONY: all size check clean distclean
all: $(ELF) $(BIN) size check

$(BUILD)/obj/App/%.o: EXTRA := $(APP_WARN)

$(BUILD)/obj/%.o: %.c
	@echo "CC  $<"
	@mkdir -p $(dir $@)
	@$(CC) $(COMMON_FLAGS) $(VFLAGS) -DEMS_VARIANT=$(VARIANT) $(EXTRA) $(INC) -MMD -MP -c $< -o $@

$(BUILD)/obj/%.o: %.s
	@echo "AS  $<"
	@mkdir -p $(dir $@)
	@$(CC) $(MCU) -x assembler-with-cpp -MMD -MP -c $< -o $@

$(ELF): $(OBJ) $(LD)
	@echo "LD  $@"
	@$(CC) $(OBJ) $(MCU) -T$(LD) --specs=nano.specs --specs=nosys.specs -Wl,--gc-sections \
	    -Wl,-Map=$(MAP) -Wl,--cref -static -Wl,--start-group -lc -lm -Wl,--end-group -o $@

$(BIN): $(ELF)
	@$(OBJCOPY) -O binary $< $@

size: $(ELF)
	@$(SIZE) $< | tr -d '\r' > $(BUILD)/size.txt
	@set -- $$(tail -n 1 $(BUILD)/size.txt); \
	    echo "flash_bytes=$$(($$1 + $$2)) ram_bytes=$$(($$2 + $$3))" >> $(BUILD)/size.txt
	@cat $(BUILD)/size.txt

check: $(ELF)
	@bad=0; \
	for o in $(APP_OBJ); do \
	    hit=$$($(NM) -u $$o | tr -d '\r' | sed 's/.* //' | grep -E '$(FORBIDDEN)' || true); \
	    if [ -n "$$hit" ]; then echo "FORBIDDEN in $$o: $$hit"; bad=1; fi; \
	done; \
	if [ $$bad -ne 0 ]; then echo "check: FAIL"; exit 1; fi; \
	echo "check: OK, zero double-precision or slow libm calls in $(words $(APP_OBJ)) App objects"
	@echo "nn_w2 placement (0x080... = Flash, 0x200... = RAM):"
	@$(NM) $(ELF) | tr -d '\r' | grep ' nn_w2$$'

clean:
	rm -rf $(BUILD)

distclean:
	rm -rf build

-include $(OBJ:.o=.d)
