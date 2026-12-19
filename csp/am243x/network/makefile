# Run from an empty build directory with gmake -f <network>/makefile.
# The SDK supplies board configuration, startup, linker layout and libraries.
.DEFAULT_GOAL := all
NET_DIR := $(abspath $(dir $(lastword $(MAKEFILE_LIST))))
MCU_PLUS_SDK_PATH ?= C:/ti/mcu_plus_sdk_am243x_10_01_00_32
CCS_PATH ?= C:/ti/ccs2002/ccs
PROFILE ?= release
include $(MCU_PLUS_SDK_PATH)/imports.mak

EXAMPLE := $(MCU_PLUS_SDK_PATH)/source/networking/enet/core/examples/lwip/enet_cpsw_udpclient
PROJECT := $(EXAMPLE)/am243x-lp/r5fss0-0_freertos
AM243X_USER_APP ?= net_main.c
OUTNAME ?= gmp_am243x_net.$(PROFILE).out
SOURCES := main.c am243x_udp.c $(AM243X_USER_APP) $(EXTRA_SOURCES) \
    ti_drivers_config.c ti_drivers_open_close.c ti_board_config.c ti_board_open_close.c \
    ti_dpl_config.c ti_pinmux_config.c ti_power_clock_config.c \
    ti_enet_config.c ti_enet_open_close.c ti_enet_soc.c ti_enet_lwipif.c
ifneq ($(filter $(NET_DIR) $(MCU_PLUS_SDK_PATH)%,$(CURDIR)),)
$(error Select an external build directory with gmake -C)
endif

.PHONY: all
all: $(EXTRA_OBJECTS)
ifneq ($(AM243X_SYSCFG_STAGED),1)
	$(SYSCFG_NODE) $(SYSCFG_CLI_PATH)/dist/cli.js --product $(SYSCFG_SDKPRODUCT) \
	    --context r5fss0-0 --part ALX --package ALX --output generated/ $(PROJECT)/example.syscfg
endif
	$(MAKE) -B -f $(PROJECT)/ti-arm-clang/makefile SYSTEM_FLAG=true SYSCFG_GEN_FILES= \
	    MCU_PLUS_SDK_PATH=$(MCU_PLUS_SDK_PATH) CCS_PATH=$(CCS_PATH) PROFILE=$(PROFILE) \
	    "FILES_common=$(SOURCES)" \
	    "FILES_PATH_common=$(NET_DIR) $(PROJECT) generated $(EXTRA_SOURCE_DIRS)" \
	    "INCLUDE_$(PROFILE)=-I$(NET_DIR) $(addprefix -I,$(EXTRA_INCLUDES))" \
	    "DEFINES_$(PROFILE)=$(EXTRA_DEFINES)" \
	    "LNKOPTFLAGS_$(PROFILE)=$(EXTRA_OBJECTS)" OUTNAME=$(OUTNAME) $(OUTNAME)
