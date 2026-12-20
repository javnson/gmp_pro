# Invoke with gmake -C <separate-build-dir> -f <path>/makefile TEST=uart|udp
LP_DIR := $(abspath $(dir $(lastword $(MAKEFILE_LIST))))
CSP_DIR := $(abspath $(LP_DIR)/..)
GMP_ROOT := $(abspath $(CSP_DIR)/../..)
ifneq ($(CCS_CONFIG),)
# The CCS project and the command line use identical TI SDK build rules.
.PHONY: all clean
all clean:
	@python -B "$(CSP_DIR)/ccs_build.py" $(CCS_CONFIG) $@
else
MCU_PLUS_SDK_PATH ?= C:/ti/mcu_plus_sdk_am243x_10_01_00_32
CCS_PATH ?= C:/ti/ccs2002/ccs
PROFILE ?= release
TEST ?= uart
EXTRA_SOURCES := am243x_runtime.c am243x_gpio.c am243x_uart.c am243x_bus.c gmp_runtime.c error_code.c
ifdef GMP_MIRROR
EXTRA_SOURCE_DIRS := $(GMP_MIRROR)/gmp_src $(LP_DIR)
EXTRA_INCLUDES := $(GMP_MIRROR)/gmp_inc $(GMP_MIRROR)/gmp_inc/csp/am243x $(LP_DIR)
else
EXTRA_SOURCE_DIRS := $(CSP_DIR)/src $(GMP_ROOT)/core/rt/src $(GMP_ROOT)/core/std/ec/src $(LP_DIR)
EXTRA_INCLUDES := $(GMP_ROOT) $(CSP_DIR) $(LP_DIR)
endif
OUTNAME := gmp_am243x_$(TEST).$(PROFILE).out
ifneq ($(filter $(LP_DIR) $(CSP_DIR) $(GMP_ROOT) $(MCU_PLUS_SDK_PATH)%,$(CURDIR)),)
$(error Use a separate output directory via gmake -C)
endif

ifeq ($(TEST),udp)
EXTRA_SOURCES += network_test.c
EXTRA_DEFINES := -DGMP_CONNECTION_TEST
include $(CSP_DIR)/network/makefile
else ifeq ($(TEST),uart)
include $(MCU_PLUS_SDK_PATH)/imports.mak
PROJECT := $(MCU_PLUS_SDK_PATH)/examples/drivers/gpio/gpio_led_blink/am243x-lp/r5fss0-0_nortos
SOURCES := uart_test.c $(EXTRA_SOURCES) ti_drivers_config.c ti_drivers_open_close.c \
    ti_board_config.c ti_board_open_close.c ti_dpl_config.c ti_pinmux_config.c ti_power_clock_config.c

.PHONY: all
all:
	$(SYSCFG_NODE) $(SYSCFG_CLI_PATH)/dist/cli.js --product $(SYSCFG_SDKPRODUCT) \
	    --context r5fss0-0 --part ALX --package ALX --output generated/ $(PROJECT)/example.syscfg
	$(MAKE) -B -f $(PROJECT)/ti-arm-clang/makefile SYSTEM_FLAG=true SYSCFG_GEN_FILES= \
	    MCU_PLUS_SDK_PATH=$(MCU_PLUS_SDK_PATH) CCS_PATH=$(CCS_PATH) PROFILE=$(PROFILE) \
	    "FILES_common=$(SOURCES)" "FILES_PATH_common=generated $(EXTRA_SOURCE_DIRS)" \
	    "INCLUDE_$(PROFILE)=$(addprefix -I,$(EXTRA_INCLUDES))" OUTNAME=$(OUTNAME) $(OUTNAME)
else
$(error TEST must be uart or udp)
endif
endif
