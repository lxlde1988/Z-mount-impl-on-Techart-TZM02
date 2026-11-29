# Open-source firmware Makefile for Techart TZM-02 (SAMD21E17A)

BUILD ?= build

# Auto-detect Windows portable toolchains if not already on PATH
LOCAL_UNIX := $(subst \,/,$(LOCALAPPDATA))
XPACK_BIN  := $(dir $(firstword $(wildcard $(LOCAL_UNIX)/Programs/tzm-toolchain/xpack-arm-none-eabi-gcc-*/bin/arm-none-eabi-gcc.exe)))
MINGW_BIN  := $(dir $(firstword $(wildcard $(LOCAL_UNIX)/Programs/tzm-toolchain/mingw64/bin/gcc.exe)))
PYTHON     ?= python

ARM_PREFIX := $(if $(XPACK_BIN),$(XPACK_BIN)arm-none-eabi-,arm-none-eabi-)
CC         := $(ARM_PREFIX)gcc
OBJCOPY    := $(ARM_PREFIX)objcopy
SIZE       := $(ARM_PREFIX)size
NM         := $(ARM_PREFIX)nm

HOST_CC    := $(if $(MINGW_BIN),$(MINGW_BIN)gcc.exe,gcc)

MCU_FLAGS  := -mcpu=cortex-m0plus -mthumb
WARN_FLAGS := -Wall -Wextra -Werror -Wno-unused-function
INC_FLAGS  := -Isrc -isystem third_party/samd21 -isystem third_party/samd21/include -isystem third_party -isystem third_party/cmsis/Include -D__SAMD21E17A__
OPT_FLAGS  := -Os -ffunction-sections -fdata-sections -std=c11

CFLAGS     := $(MCU_FLAGS) $(WARN_FLAGS) $(INC_FLAGS) $(OPT_FLAGS)
LDFLAGS    := $(MCU_FLAGS) -Tsrc/tzm02.ld -Wl,--gc-sections --specs=nano.specs -nostartfiles

REL_SRCS := \
	src/system_samd21.c \
	src/startup_samd21.c \
	src/clock.c \
	src/board.c \
	src/delay.c \
	src/nvm.c \
	src/cfg.c \
	src/abs_encoder.c \
	src/motor.c \
	src/servo.c \
	src/lens_cfg.c \
	src/z_spi.c \
	src/zmount_packets.c \
	src/zmount.c \
	src/main.c

DBG_SRCS := $(REL_SRCS) src/diag.c src/trail.c

REL_OBJS := $(patsubst src/%.c,$(BUILD)/rel/%.o,$(REL_SRCS))
DBG_OBJS := $(patsubst src/%.c,$(BUILD)/dbg/%.o,$(DBG_SRCS))

HOST_CFLAGS := -std=c11 -O2 -Wall -Wextra -Werror -Itools/hosttest -Isrc -DTZM_NO_LOG

.PHONY: all release debug hosttest verify clean

all: release debug hosttest verify

release: $(BUILD)/tzm02_release.bin
	@$(PYTHON) -c "import subprocess, sys; out = subprocess.check_output([r'$(NM)', r'$(BUILD)/tzm02_release.elf'], text=True); bad = [l for l in out.splitlines() if any(k in l for k in ('nvm_log_', 'diag_', 'trail_'))]; sys.exit('\n'.join(bad)) if bad else print('Symbol check PASS: 0 log/diag/trail symbols in release')"

debug: $(BUILD)/tzm02_debug.bin

$(BUILD)/rel/%.o: src/%.c
	@$(PYTHON) -c "import os; os.makedirs(r'$(dir $@)', exist_ok=True)"
	"$(CC)" $(CFLAGS) -DTZM_NO_LOG -c $< -o $@

$(BUILD)/dbg/%.o: src/%.c
	@$(PYTHON) -c "import os; os.makedirs(r'$(dir $@)', exist_ok=True)"
	"$(CC)" $(CFLAGS) -c $< -o $@

$(BUILD)/tzm02_release.elf: $(REL_OBJS) src/tzm02.ld
	"$(CC)" $(LDFLAGS) -Wl,-Map=$(BUILD)/tzm02_release.map $(REL_OBJS) -o $@
	"$(SIZE)" $@

$(BUILD)/tzm02_debug.elf: $(DBG_OBJS) src/tzm02.ld
	"$(CC)" $(LDFLAGS) -Wl,-Map=$(BUILD)/tzm02_debug.map $(DBG_OBJS) -o $@
	"$(SIZE)" $@

$(BUILD)/tzm02_%.bin: $(BUILD)/tzm02_%.elf
	"$(OBJCOPY)" -O binary $< $@

hosttest: $(BUILD)/test_servo.exe $(BUILD)/test_zmount.exe
	$(BUILD)/test_servo.exe
	$(BUILD)/test_zmount.exe

$(BUILD)/test_servo.exe: tools/hosttest/test_servo.c tools/hosttest/sim_motor.c src/servo.c
	@$(PYTHON) -c "import os; os.makedirs(r'$(BUILD)', exist_ok=True)"
	"$(HOST_CC)" $(HOST_CFLAGS) $^ -o $@

$(BUILD)/test_zmount.exe: tools/hosttest/test_zmount.c tools/hosttest/shim.c src/zmount.c src/zmount_packets.c src/lens_cfg.c
	@$(PYTHON) -c "import os; os.makedirs(r'$(BUILD)', exist_ok=True)"
	"$(HOST_CC)" $(HOST_CFLAGS) $^ -o $@

verify: $(BUILD)/tzm02_release.bin $(BUILD)/tzm02_debug.bin
	@$(PYTHON) -c "import sys, struct; sys.path.insert(0, 'tools'); import tzmflash, tzmcfg; [ (lambda b, p: (lambda e: sys.exit(f'{p}: {e}') if e else None)(tzmflash.validate_app_image(b)) or (sys.exit(f'{p}: size {len(b)} > 0x11000') if len(b) > 0x11000 else None) or print(f'Verify PASS {p}: {len(b)} B, CfgAnchor @ 0x{tzmcfg.find_anchor(b):05X}, SP=0x{struct.unpack_from(\"<I\",b,0)[0]:08X}, Reset=0x{struct.unpack_from(\"<I\",b,4)[0]:08X}'))(open(p, 'rb').read(), p) for p in [r'$(BUILD)/tzm02_release.bin', r'$(BUILD)/tzm02_debug.bin'] ]"

clean:
	@$(PYTHON) -c "import shutil; shutil.rmtree(r'$(BUILD)', ignore_errors=True)"
