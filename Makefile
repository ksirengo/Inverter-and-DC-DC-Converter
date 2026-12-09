# Firmware build with TI's C2000 compiler.
#
#   make                                  F28379D, buck, open loop (defaults)
#   make BOARD=f280049c                   LAUNCHXL-F280049C + BOOSTXL-DRV8323RS
#   make APP=inverter                     inverter instead of buck
#   make MODE=closed                      closed loop (buck or inverter)
#   make APP=inverter UNIT=2              inverter board 2 of 3 (droop settings)
#   make MEM=ram                          RAM build for quick debugging
#   make test                             host-side unit tests + simulation
#
# Point these at your installations (or pass them on the command line):
C2000WARE    ?= $(HOME)/ti/C2000Ware
CG_TOOL_ROOT ?= $(HOME)/ti/ccs/tools/compiler/ti-cgt-c2000

BOARD ?= f28379d
APP   ?= buck
MODE  ?= open
MEM   ?= flash
UNIT  ?= 1

# ---------------------------------------------------------------------------
ifeq ($(APP),buck)
  APP_DEF := APP_BUCK
else ifeq ($(APP),inverter)
  APP_DEF := APP_INVERTER
else
  $(error APP must be buck or inverter)
endif

ifeq ($(MODE),closed)
  MODE_DEF := CTRL_CLOSED_LOOP
else ifeq ($(MODE),open)
  MODE_DEF := CTRL_OPEN_LOOP
else
  $(error MODE must be open or closed)
endif

ifeq ($(BOARD),f28379d)
  BOARD_DEF  := BOARD_F28379D
  DEVICE_DIR := $(C2000WARE)/device_support/f2837xd
  DRIVERLIB  := $(C2000WARE)/driverlib/f2837xd/driverlib
  BOARD_SRCS := src/hal/board_f28379d.c
  CODESTART  := $(DEVICE_DIR)/common/source/F2837xD_CodeStartBranch.asm
  CPUFLAGS   := --cla_support=cla1 --tmu_support=tmu0 --vcu_support=vcu2 \
                --define=CPU1 --define=_LAUNCHXL_F28379D
  LINK_FLASH := $(DEVICE_DIR)/common/cmd/2837xD_FLASH_lnk_cpu1.cmd
  LINK_RAM   := $(DEVICE_DIR)/common/cmd/2837xD_RAM_lnk_cpu1.cmd
else ifeq ($(BOARD),f280049c)
  BOARD_DEF  := BOARD_F280049C_DRV8323RS
  DEVICE_DIR := $(C2000WARE)/device_support/f28004x
  DRIVERLIB  := $(C2000WARE)/driverlib/f28004x/driverlib
  BOARD_SRCS := src/hal/board_f280049c_drv8323rs.c src/hal/drv8323.c
  CODESTART  := $(DEVICE_DIR)/common/source/f28004x_codestartbranch.asm
  CPUFLAGS   := --cla_support=cla2 --tmu_support=tmu0 --vcu_support=vcrc \
                --define=_LAUNCHXL_F280049C
  LINK_FLASH := $(DEVICE_DIR)/common/cmd/28004x_generic_flash_lnk.cmd
  LINK_RAM   := $(DEVICE_DIR)/common/cmd/28004x_generic_ram_lnk.cmd
else
  $(error BOARD must be f28379d or f280049c)
endif

CC  := $(CG_TOOL_ROOT)/bin/cl2000
HEX := $(CG_TOOL_ROOT)/bin/hex2000

ifeq ($(filter $(UNIT),1 2 3),)
  $(error UNIT must be 1, 2 or 3)
endif

ifeq ($(APP),inverter)
  BUILD := build/$(BOARD)_$(APP)_$(MODE)_$(MEM)_unit$(UNIT)
else
  BUILD := build/$(BOARD)_$(APP)_$(MODE)_$(MEM)
endif
TARGET := $(BUILD)/launchpad_power_$(APP).out

SRCS := src/main.c \
        $(BOARD_SRCS) \
        src/app/app_buck.c \
        src/app/app_inverter.c \
        src/control/ctrl.c \
        src/control/droop.c \
        $(DEVICE_DIR)/common/source/device.c
ASMS := $(CODESTART)

CFLAGS := -v28 -ml -mt --float_support=fpu32 $(CPUFLAGS) --abi=eabi \
          -O2 --fp_mode=relaxed -g \
          --gen_func_subsections=on --gen_data_subsections=on \
          --diag_warning=225 --diag_wrap=off --display_error_number \
          --define=BOARD_SELECT=$(BOARD_DEF) \
          --define=APP_SELECT=$(APP_DEF) --define=CONTROL_MODE=$(MODE_DEF) \
          --define=UNIT_ID=$(UNIT) \
          -I$(CG_TOOL_ROOT)/include -I$(DRIVERLIB) \
          -I$(DEVICE_DIR)/common/include -Isrc

ifeq ($(MEM),flash)
  CFLAGS  += --define=_FLASH
  LINKCMD := $(LINK_FLASH)
else ifeq ($(MEM),ram)
  LINKCMD := $(LINK_RAM)
else
  $(error MEM must be flash or ram)
endif

LDFLAGS := -z -m$(BUILD)/app.map --stack_size=0x200 --warn_sections \
           --reread_libs --rom_model --entry_point=code_start \
           -i$(CG_TOOL_ROOT)/lib -i$(CG_TOOL_ROOT)/include
LIBS    := $(DRIVERLIB)/ccs/Release/driverlib_eabi.lib -llibc.a

OBJS := $(addprefix $(BUILD)/,$(notdir $(SRCS:.c=.obj) $(ASMS:.asm=.obj)))
vpath %.c   $(sort $(dir $(SRCS)))
vpath %.asm $(sort $(dir $(ASMS)))

.PHONY: all clean test check-env

all: check-env $(TARGET)

check-env:
	@test -x "$(CC)" || { echo "cl2000 not found: set CG_TOOL_ROOT (now $(CG_TOOL_ROOT))"; exit 1; }
	@test -d "$(DRIVERLIB)" || { echo "C2000Ware not found: set C2000WARE (now $(C2000WARE))"; exit 1; }

$(BUILD):
	mkdir -p $@

$(BUILD)/%.obj: %.c src/config.h | $(BUILD)
	$(CC) $(CFLAGS) --obj_directory=$(BUILD) --preproc_with_compile \
	      --preproc_dependency=$(@:.obj=.d) $<

$(BUILD)/%.obj: %.asm | $(BUILD)
	$(CC) $(CFLAGS) --obj_directory=$(BUILD) $<

$(TARGET): $(OBJS) $(LINKCMD)
	$(CC) $(CFLAGS) $(LDFLAGS) -o $@ $(OBJS) $(LINKCMD) $(LIBS)
	@echo "Built $@"

test:
	$(MAKE) -C test

clean:
	rm -rf build
	$(MAKE) -C test clean

-include $(wildcard $(BUILD)/*.d)
