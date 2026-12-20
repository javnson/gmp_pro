# Build in a dedicated output directory with TI gmake -C <dir> -f <this file>.
PIL_DIR := $(abspath $(dir $(lastword $(MAKEFILE_LIST))))
SUITE := $(abspath $(PIL_DIR)/../..)
GMP := $(abspath $(SUITE)/../../..)
ifneq ($(CCS_CONFIG),)
# The CCS project and the command line use identical TI SDK build rules.
.PHONY: all clean
all clean:
	@python -B "$(GMP)/csp/am243x/ccs_build.py" $(CCS_CONFIG) $@
else
MCU_PLUS_SDK_PATH ?= C:/ti/mcu_plus_sdk_am243x_10_01_00_32
CCS_PATH ?= C:/ti/ccs2002/ccs
PROFILE ?= release
PRECISION ?= double
ifneq ($(filter $(PIL_DIR) $(SUITE) $(GMP),$(CURDIR)),)
$(error Use an external output directory)
endif

ifndef SDPE_DIR
$(error Use build.ps1 or specify SDPE_DIR with generated AM243x headers)
endif
AM243X_USER_APP := pil_main.c
EXTRA_SOURCE_DIRS := $(PIL_DIR)
EXTRA_INCLUDES := $(SDPE_DIR)
OUTNAME := pvess_$(PRECISION).out
ROLE ?= single
ifeq ($(ROLE),single)
EXTRA_OBJECTS := pv.obj ess.obj pil_device.obj
include $(GMP)/csp/am243x/network/makefile
else ifeq ($(ROLE),coordinator)
AM243X_SYSCFG_STAGED := 1
EXTRA_OBJECTS := pil_device.obj multicore.obj
EXTRA_DEFINES := -DPVESS_MULTICORE
ROLE_FLAGS := -DPVESS_MULTICORE -DPVESS_COORDINATOR
include $(GMP)/csp/am243x/network/makefile
else
.DEFAULT_GOAL := all
include $(MCU_PLUS_SDK_PATH)/imports.mak
ifeq ($(ROLE),pv)
CORE := r5fss0-1
ROLE_FLAGS := -DPVESS_MULTICORE -DPVESS_PV_WORKER
else ifeq ($(ROLE),ess)
CORE := r5fss1-0
ROLE_FLAGS := -DPVESS_MULTICORE -DPVESS_ESS_WORKER
else
$(error ROLE must be single, coordinator, pv or ess)
endif
EXTRA_OBJECTS := $(ROLE).obj multicore.obj
PROJECT := $(MCU_PLUS_SDK_PATH)/examples/drivers/ipc/ipc_notify_echo/am243x-lp/$(CORE)_nortos
SOURCES := main.c ti_drivers_config.c ti_drivers_open_close.c ti_board_config.c ti_board_open_close.c \
    ti_dpl_config.c ti_pinmux_config.c ti_power_clock_config.c
.PHONY: all
all: $(EXTRA_OBJECTS)
	$(MAKE) -B -f $(PROJECT)/ti-arm-clang/makefile SYSTEM_FLAG=true SYSCFG_GEN_FILES= \
	    MCU_PLUS_SDK_PATH=$(MCU_PLUS_SDK_PATH) CCS_PATH=$(CCS_PATH) PROFILE=$(PROFILE) \
	    "FILES_common=$(SOURCES)" "FILES_PATH_common=$(PROJECT) generated" \
	    "LNKOPTFLAGS_$(PROFILE)=$(EXTRA_OBJECTS)" OUTNAME=$(OUTNAME) $(OUTNAME)
endif

CTRL_FLAGS := -mcpu=cortex-r5 -mfloat-abi=hard -mfpu=vfpv3-d16 -mthumb -O2 -g \
    -std=c++17 -fno-exceptions -fno-rtti -ffp-contract=off \
    -DSOC_AM243X $(ROLE_FLAGS) -DGMP_CTL_PORTABLE -DPVESS_TARGET=1 \
    -I$(SDPE_DIR) -I$(SUITE)/src -I$(PIL_DIR)/xplt -I$(GMP) -I$(MCU_PLUS_SDK_PATH)/source

# The SDK rebuilds C objects and the linker script for every invocation.
# Rebuild the controller objects too when changing precision or include files.
.PHONY: force
force:
vpath %.cpp $(SUITE)/src $(SUITE)/src/pil $(PIL_DIR)/xplt
%.obj: %.cpp force
	$(CGT_TI_ARM_CLANG_PATH)/bin/tiarmclang -c $(CTRL_FLAGS) $< -o $@


ifeq ($(PRECISION),float32)
CTRL_FLAGS += -DPVESS_CENTERED_F32=1
else ifneq ($(PRECISION),double)
$(error PRECISION must be double or float32)
endif
endif
