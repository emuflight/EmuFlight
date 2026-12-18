###############################################################################
# "THE BEER-WARE LICENSE" (Revision 42):
# <msmith@FreeBSD.ORG> wrote this file. As long as you retain this notice you
# can do whatever you want with this stuff. If we meet some day, and you think
# this stuff is worth it, you can buy me a beer in return
###############################################################################
#
# Makefile for building the EmuFlight firmware.
#
# Invoke this with 'make help' to see the list of supported targets.
#
###############################################################################


# Things that the user might override on the commandline
#

# The target to build, see VALID_TARGETS below
TARGET    ?= HELIOSPRING

# Compile-time options
OPTIONS   ?=

# compile for OpenPilot BootLoader support
OPBL      ?= no

# Debugger optons:
#   empty           - ordinary build with all optimizations enabled
#   RELWITHDEBINFO  - ordinary build with debug symbols and all optimizations enabled
#   GDB             - debug build with minimum number of optimizations
DEBUG     ?=

# Insert the debugging hardfault debugger
# releases should not be built with this flag as it does not disable pwm output
DEBUG_HARDFAULTS ?=

# Serial port/Device for flashing
SERIAL_DEVICE   ?= $(firstword $(wildcard /dev/ttyUSB*) no-port-found)

# Flash size (KB).  Some low-end chips actually have more flash than advertised, use this to override.
FLASH_SIZE ?=


###############################################################################
# Things that need to be maintained as the source changes
#

FORKNAME      = EmuFlight

# Working directories
ROOT            := $(patsubst %/,%,$(dir $(lastword $(MAKEFILE_LIST))))
SRC_DIR         := $(ROOT)/src/main
OBJECT_DIR      := $(ROOT)/obj/main
BIN_DIR         := $(ROOT)/obj
CMSIS_DIR       := $(ROOT)/lib/main/CMSIS
INCLUDE_DIRS    := $(SRC_DIR) \
                   $(ROOT)/src/main/target
LINKER_DIR      := $(ROOT)/src/main/target/link

## V                 : Set verbosity level based on the V= parameter
##                     V=0 Low
##                     V=1 High
include $(ROOT)/make/build_verbosity.mk

# Build tools, so we all share the same versions
# import macros common to all supported build systems
include $(ROOT)/make/system-id.mk

# developer preferences, edit these at will, they'll be gitignored
-include $(ROOT)/make/local.mk

# configure some directories that are relative to wherever ROOT_DIR is located
ifndef TOOLS_DIR
TOOLS_DIR := $(ROOT)/tools
endif
DL_DIR    := $(ROOT)/downloads

export RM := rm

# import macros that are OS specific
include $(ROOT)/make/$(OSFAMILY).mk

# include the tools makefile
include $(ROOT)/make/tools.mk

# default xtal value for F4 targets
HSE_VALUE       ?= 8000000

include $(ROOT)/make/targets.mk

# A target with the SPI ExpressLRS receiver is built once per receiver version, with the version
# in the file name. ELRS=3 or ELRS=4 selects one version.
TARGET_ID       := $(TARGET)
ELRS_BUILD_ALL  :=
ifneq ($(call pp_defined,USE_RX_EXPRESSLRS),)
ifneq ($(or $(findstring -DUSE_ELRSV4,$(EXTRA_FLAGS)),$(filter USE_ELRSV4,$(OPTIONS))),)
ifeq ($(ELRS),3)
$(error ELRS=3 conflicts with USE_ELRSV4 in EXTRA_FLAGS or OPTIONS)
endif
ELRS            := 4
endif
ifeq ($(ELRS),)
ELRS_BUILD_ALL  := yes
endif
ELRS_VERSION    := $(or $(ELRS),3)
ifneq ($(filter-out 3 4,$(ELRS_VERSION)),)
$(error ELRS must be 3 or 4, not "$(ELRS)")
endif
TARGET_ID       := $(TARGET)_ELRSv$(ELRS_VERSION)
ifeq ($(ELRS_VERSION),4)
TARGET_FLAGS    += -DUSE_ELRSV4
endif
include $(ROOT)/make/elrs_uid.mk
ifneq ($(ELRS_UID_BYTES),)
TARGET_FLAGS    += -DELRS_UID_BYTES=$(ELRS_UID_BYTES)
endif

# Rebuild the object holding the default UID when the phrase changes or is removed (same scheme as REVISION_STAMP).
ELRS_UID_STAMP  := $(OBJECT_DIR)/$(TARGET_ID)/pg/.elrs_uid_stamp
$(OBJECT_DIR)/$(TARGET_ID)/pg/rx_spi_expresslrs.o : $(ELRS_UID_STAMP)

$(ELRS_UID_STAMP): check_elrs_uid_stamp ; $(V1) mkdir -p $(dir $@) && { { [ -f $@ ] && [ "$$(cat $@)" = "$(ELRS_UID_BYTES)" ]; } || echo "$(ELRS_UID_BYTES)" > $@; }

.PHONY: check_elrs_uid_stamp
check_elrs_uid_stamp:
endif

# build number - default for local builds
BUILDNO := local

# github actions build
ifneq ($(GITHUBBUILDNUMBER),)
BUILDNO := $(GITHUBBUILDNUMBER)
endif

BUILDDATETIME := $(shell date +'%Y%m%d%Z')
REVISION := uncommitted_$(BUILDDATETIME)
ifeq ($(shell git diff --shortstat),)
REVISION := $(shell git rev-parse HEAD | cut -c1-7)
endif

FC_VER_MAJOR := $(shell grep " FC_VERSION_MAJOR" src/main/build/version.h | awk '{print $$3}' )
FC_VER_MINOR := $(shell grep " FC_VERSION_MINOR" src/main/build/version.h | awk '{print $$3}' )
FC_VER_PATCH := $(shell grep " FC_VERSION_PATCH" src/main/build/version.h | awk '{print $$3}' )

FC_VER := $(FC_VER_MAJOR).$(FC_VER_MINOR).$(FC_VER_PATCH)

# Search path for sources
VPATH           := $(SRC_DIR):$(SRC_DIR)/startup
USBFS_DIR       = $(ROOT)/lib/main/STM32_USB-FS-Device_Driver
USBPERIPH_SRC   = $(notdir $(wildcard $(USBFS_DIR)/src/*.c))
FATFS_DIR       = $(ROOT)/lib/main/FatFS
FATFS_SRC       = $(notdir $(wildcard $(FATFS_DIR)/*.c))

CSOURCES        := $(shell find $(SRC_DIR) -name '*.c')

LD_FLAGS        :=

#
# Default Tool options - can be overridden in {mcu}.mk files.
#
ifeq ($(DEBUG),GDB)
OPTIMISE_DEFAULT      := -Og

LTO_FLAGS             := $(OPTIMISE_DEFAULT)
DEBUG_FLAGS           = -ggdb3 -DDEBUG
else
ifeq ($(DEBUG),INFO)
DEBUG_FLAGS           = -ggdb3
endif
OPTIMISATION_BASE     := -flto -fuse-linker-plugin -ffast-math -fmerge-all-constants
OPTIMISE_DEFAULT      := -O2
OPTIMISE_SPEED        := -Ofast
OPTIMISE_SIZE         := -Os

LTO_FLAGS             := $(OPTIMISATION_BASE) $(OPTIMISE_SPEED)
endif

VPATH 			:= $(VPATH):$(ROOT)/make/mcu
VPATH 			:= $(VPATH):$(ROOT)/make

# start specific includes
include $(ROOT)/make/mcu/$(TARGET_MCU).mk

# openocd specific includes
include $(ROOT)/make/openocd.mk

# Configure default flash sizes for the targets (largest size specified gets hit first) if flash not specified already.
ifeq ($(FLASH_SIZE),)
ifneq ($(TARGET_FLASH),)
FLASH_SIZE := $(TARGET_FLASH)
else
$(error FLASH_SIZE not configured for target $(TARGET))
endif
endif

DEVICE_FLAGS  := $(DEVICE_FLAGS) -DFLASH_SIZE=$(FLASH_SIZE)

ifneq ($(HSE_VALUE),)
DEVICE_FLAGS  := $(DEVICE_FLAGS) -DHSE_VALUE=$(HSE_VALUE)
endif

TARGET_DIR     = $(ROOT)/src/main/target/$(BASE_TARGET)
TARGET_DIR_SRC = $(notdir $(wildcard $(TARGET_DIR)/*.c))

ifeq ($(OPBL),yes)
TARGET_FLAGS := -DOPBL $(TARGET_FLAGS)
.DEFAULT_GOAL := binary
else
.DEFAULT_GOAL := hex
endif

INCLUDE_DIRS    := $(INCLUDE_DIRS) \
                   $(ROOT)/lib/main/MAVLink

INCLUDE_DIRS    := $(INCLUDE_DIRS) \
                   $(TARGET_DIR)

VPATH           := $(VPATH):$(TARGET_DIR)

include $(ROOT)/make/source.mk

###############################################################################
# Things that might need changing to use different tools
#

# Find out if ccache is installed on the system
CCACHE :=
CCACHE_CHECK = $(shell (command -v ccache) > /dev/null 2>&1; echo $$?)
ifeq ($(CCACHE_CHECK),0)
	CCACHE := ccache
endif

# suit ccache
CROSS_COMPILE := $(ARM_SDK_PREFIX)

# Tool names
CROSS_CC    := $(CCACHE) $(ARM_SDK_PREFIX)gcc
CROSS_CXX   := $(CCACHE) $(ARM_SDK_PREFIX)g++
CROSS_GDB   := $(ARM_SDK_PREFIX)gdb
OBJCOPY     := $(ARM_SDK_PREFIX)objcopy
OBJDUMP     := $(ARM_SDK_PREFIX)objdump
SIZE        := $(ARM_SDK_PREFIX)size
READELF     := $(ARM_SDK_PREFIX)readelf

#
# Tool options.
#
CC_DEBUG_OPTIMISATION   := $(OPTIMISE_DEFAULT)
CC_DEFAULT_OPTIMISATION := $(OPTIMISATION_BASE) $(OPTIMISE_DEFAULT)
CC_SPEED_OPTIMISATION   := $(OPTIMISATION_BASE) $(OPTIMISE_SPEED)
CC_SIZE_OPTIMISATION    := $(OPTIMISATION_BASE) $(OPTIMISE_SIZE)

CFLAGS     += $(ARCH_FLAGS) \
              $(addprefix -D,$(OPTIONS)) \
              $(addprefix -I,$(INCLUDE_DIRS)) \
              $(DEBUG_FLAGS) \
              -pedantic \
              -save-temps=obj \
              -std=gnu11 \
              -Wall \
              -Wdouble-promotion \
              -Wduplicated-branches \
              -Wduplicated-cond \
              -Wextra \
              -Wformat-truncation \
              -Wformat=2 \
              -Wlogical-op \
              -Wnull-dereference \
              -Wrestrict \
              -Wunknown-pragmas \
              -Wunsafe-loop-optimizations \
              $(DEVICE_FLAGS) \
              -D_GNU_SOURCE \
              -DUSE_STDPERIPH_DRIVER \
              $(TARGET_FLAGS) \
              -D'__FORKNAME__="$(FORKNAME)"' \
              -D'__BUILDNO__="$(BUILDNO)"' \
              -D'__TARGET__="$(TARGET)"' \
              -D'__REVISION__="$(REVISION)"' \
              -save-temps=obj \
              -MMD \
              -MP \
              $(EXTRA_FLAGS)

ASFLAGS     = $(ARCH_FLAGS) \
			  $(DEBUG_FLAGS) \
              -x assembler-with-cpp \
              $(addprefix -I,$(INCLUDE_DIRS)) \
              -MMD -MP

ifeq ($(LD_FLAGS),)
LD_FLAGS     = -lm \
              -nostartfiles \
              --specs=nano.specs \
              -lc \
              -lnosys \
              $(ARCH_FLAGS) \
              $(LTO_FLAGS) \
              $(DEBUG_FLAGS) \
              -static \
              -Wl,--cref \
              -Wl,--no-wchar-size-warning \
              -Wl,--print-memory-usage \
              -Wl,-gc-sections,-Map,$(TARGET_MAP) \
              -Wl,-L$(LINKER_DIR) \
              -T$(LD_SCRIPT)
endif

###############################################################################
# No user-serviceable parts below
###############################################################################

CPPCHECK        = cppcheck $(CSOURCES) --enable=all --platform=unix64 \
                  --std=c99 --inline-suppr --quiet --force \
                  $(addprefix -I,$(INCLUDE_DIRS)) \
                  -I/usr/include -I/usr/include/linux

ifneq ($(BUILDNO),local)
TARGET_BASENAME = $(BIN_DIR)/$(FORKNAME)_$(FC_VER)_$(TARGET_ID)_Build_$(BUILDNO)_$(REVISION)
else
TARGET_BASENAME = $(BIN_DIR)/$(FORKNAME)_$(FC_VER)_$(TARGET_ID)_Build_$(REVISION)
endif

#
# Things we will build
#
TARGET_BIN      = $(TARGET_BASENAME).bin
TARGET_HEX      = $(TARGET_BASENAME).hex
TARGET_ELF      = $(OBJECT_DIR)/$(FORKNAME)_$(TARGET_ID).elf
TARGET_EXST_ELF = $(OBJECT_DIR)/$(FORKNAME)_$(TARGET_ID)_EXST.elf
TARGET_UNPATCHED_BIN = $(OBJECT_DIR)/$(FORKNAME)_$(TARGET_ID)_UNPATCHED.bin
TARGET_LST      = $(OBJECT_DIR)/$(FORKNAME)_$(TARGET_ID).lst
TARGET_OBJS     = $(addsuffix .o,$(addprefix $(OBJECT_DIR)/$(TARGET_ID)/,$(basename $(SRC))))
TARGET_DEPS     = $(addsuffix .d,$(addprefix $(OBJECT_DIR)/$(TARGET_ID)/,$(basename $(SRC))))
TARGET_MAP      = $(OBJECT_DIR)/$(FORKNAME)_$(TARGET_ID).map
TARGET_DIRS     := $(sort $(dir $(TARGET_OBJS)))
TARGET_EXST_HASH_SECTION_FILE = $(OBJECT_DIR)/$(TARGET_ID)/exst_hash_section.bin

CLEAN_ARTIFACTS := $(TARGET_BIN)
CLEAN_ARTIFACTS += $(TARGET_HEX)
CLEAN_ARTIFACTS += $(TARGET_ELF) $(TARGET_OBJS) $(TARGET_MAP)
CLEAN_ARTIFACTS += $(TARGET_LST)

# Rebuild version.o whenever any source changes, or REVISION itself changes (e.g. a dirty-tree
# build followed by a clean-tree build with no source diff) so REVISION never goes stale in the
# embedded firmware string. REVISION_STAMP's mtime only advances when its content actually
# changes, so a same-REVISION incremental build still skips the recompile. check_revision_stamp
# is phony so the recipe always runs when REVISION_STAMP is pulled in as a prerequisite, but only
# then -- non-build goals like 'make help' never touch it.
REVISION_STAMP  := $(OBJECT_DIR)/$(TARGET_ID)/build/.revision_stamp
$(OBJECT_DIR)/$(TARGET_ID)/build/version.o : $(SRC) $(REVISION_STAMP)

$(REVISION_STAMP): check_revision_stamp
	$(V1) mkdir -p $(dir $@)
	$(V1) [ "$$(cat $@ 2>/dev/null)" = "$(REVISION)" ] || echo "$(REVISION)" > $@

.PHONY: check_revision_stamp
check_revision_stamp:

# All known non-board phony targets.  Used as the single source of truth
# for both .PHONY and _SUMMARY_SKIP_GOALS — add new phony targets here only.
SUMMARY_PHONY_GOALS := \
    clean clean_test clean_all all_clean binary_hex \
    all supported all_with_unsupported unsupported \
    targets-group-1 targets-group-2 targets-group-3 targets-group-4 \
    targets-group-5 targets-group-6 targets-group-7 targets-group-8 \
    targets-group-9 targets-group-10 targets-group-11 targets-group-12 \
    targets-group-13 targets-group-14 targets-group-15 targets-group-16 \
    flash st-flash binary hex unbrick openocd-gdb \
    version help targets target-mcu targets-by-mcu \
    targets-f4 targets-f7 targets-h7 \
    cppcheck test junittest \
    check-target-independence check-fastram-usage-correctness

.PHONY: $(SUMMARY_PHONY_GOALS)

BUILD_SUMMARY_PASSED        := $(BIN_DIR)/.build_passed
BUILD_SUMMARY_FAILED        := $(BIN_DIR)/.build_failed

# Detect direct multi-target invocations: `make T1 T2 T3`.
# When 2+ goals are on the command line, at least 1 is a valid target,
# AND no goal is a known non-build target (clean, test, etc.),
# set IN_SUMMARY_OUTER to restructure the build graph: all goals become
# no-ops, the first goal's recipe runs summary_build (which does the real
# work via a sub-make).  Unknown goals (e.g. typos) are passed through to
# the sub-make where "no rule to make target" is reported; they are also
# pre-populated into the failed marker so they appear in the summary count.
# IN_SUMMARY_BUILD=1 is the recursion guard passed to sub-makes.
ifndef IN_SUMMARY_BUILD
_DIRECT_VALID       := $(filter $(VALID_TARGETS), $(MAKECMDGOALS))
_SUMMARY_SKIP_GOALS := $(SUMMARY_PHONY_GOALS) $(NOBUILD_TARGETS)
# clean_% and %_clean are per-target clean aliases (not in SUMMARY_PHONY_GOALS).
# $(filter) supports % wildcards, so these patterns match clean_HELIOSPRING etc.
_DIRECT_NON_BUILD   := $(filter $(_SUMMARY_SKIP_GOALS) clean_% %_clean, $(MAKECMDGOALS))
ifneq ($(words $(MAKECMDGOALS)), 0)
ifneq ($(words $(MAKECMDGOALS)), 1)
ifneq ($(words $(_DIRECT_VALID)), 0)
ifeq ($(_DIRECT_NON_BUILD),)
IN_SUMMARY_OUTER := 1
endif
endif
endif
endif
endif

# $(call summary_build, TARGET_LIST[, INVALID_GOALS])
# $(1) TARGET_LIST    — targets forwarded to the sub-make.
# $(2) INVALID_GOALS  — goals with no rule; pre-populated into the failed
#         marker so they appear in the summary count.
# Marker files live in a per-invocation mktemp directory — avoids collisions
# when concurrent `make` invocations run in parallel (e.g. in CI).
# _exit captures the inner make exit code — non-zero for recipe failures
# (tracked via markers) and "no rule to make target" errors (not in markers).
define summary_build
@mkdir -p $(BIN_DIR); \
_sumdir=$$(mktemp -d "$(BIN_DIR)/.build_summary.XXXXXX"); \
trap 'rm -rf "$$_sumdir"' EXIT; \
_passed="$$_sumdir/passed"; \
_failed="$$_sumdir/failed"; \
$(foreach t,$(2),echo "$(t)" >> "$$_failed"; )_exit=0; \
$(MAKE) IN_SUMMARY_BUILD=1 BUILD_SUMMARY_PASSED="$$_passed" BUILD_SUMMARY_FAILED="$$_failed" $(1) || _exit=$$?; \
passed=$$(cat "$$_passed" 2>/dev/null | wc -l); \
failed=$$(cat "$$_failed" 2>/dev/null | wc -l); \
echo ""; \
echo "=== Build summary: $$passed succeeded, $$failed failed ==="; \
if [ "$$failed" -gt 0 ]; then \
	echo "Failed targets:"; \
	cat "$$_failed"; \
fi; \
[ "$$_exit" -eq 0 ] && [ "$$failed" -eq 0 ]
endef

# Build each output directory once, not once-per-file, for parallel-safe compilation
$(TARGET_DIRS):
	@mkdir -p $@

# List of buildable ELF files and their object dependencies.
# It would be nice to compute these lists, but that seems to be just beyond make.

$(TARGET_LST): $(TARGET_ELF)
	$(V0) $(OBJDUMP) -S --disassemble $< > $@

ifneq ($(EXST),yes)
$(TARGET_HEX): $(TARGET_ELF)
	@echo "Creating HEX $(TARGET_HEX)" "$(STDOUT)"
	$(V1) $(OBJCOPY) -O ihex --set-start 0x8000000 $< $@

$(TARGET_BIN): $(TARGET_ELF)
	@echo "Creating BIN $(TARGET_BIN)" "$(STDOUT)"
	$(V1) $(OBJCOPY) -O binary $< $@

else
CLEAN_ARTIFACTS += $(TARGET_UNPATCHED_BIN) $(TARGET_EXST_HASH_SECTION_FILE) $(TARGET_EXST_ELF)

$(TARGET_UNPATCHED_BIN): $(TARGET_ELF)
	@echo "Creating BIN (without checksum) $(TARGET_UNPATCHED_BIN)" "$(STDOUT)"
	$(V1) $(OBJCOPY) -O binary $< $@

$(TARGET_BIN): $(TARGET_UNPATCHED_BIN)
	$(if $(FIRMWARE_SIZE),,$(error "FIRMWARE_SIZE not specified"))
	@echo "Creating EXST $(TARGET_BIN)" "$(STDOUT)"
# The linker script must produce an ELF whose binary is no longer than FIRMWARE_SIZE.
# These 'dd' commands pad a short binary to length FIRMWARE_SIZE.
	$(V1) dd if=/dev/zero ibs=1k count=$(FIRMWARE_SIZE) of=$(TARGET_BIN)
	$(V1) dd if=$(TARGET_UNPATCHED_BIN) of=$(TARGET_BIN) conv=notrunc

	@echo "Generating MD5 hash of binary" "$(STDOUT)"
	$(V1) openssl dgst -md5 $(TARGET_BIN) > $(TARGET_UNPATCHED_BIN).md5

	@echo "Patching MD5 hash into binary" "$(STDOUT)"
	$(V1) cat $(TARGET_UNPATCHED_BIN).md5 | awk '{printf("%08x: %s",(1024*$(FIRMWARE_SIZE))-16,$$2);}' | xxd -r - $(TARGET_BIN)
	$(V1) echo $(FIRMWARE_SIZE) | awk '{printf("-s 0x%08x -l 16 -c 16 %s",(1024*$$1)-16,"$(TARGET_BIN)");}' | xargs xxd

# objcopy without an output file rewrites its input, so extract the hash section via a temporary file.
	@echo "Extracting HASH section from unpatched EXST elf $(TARGET_ELF)" "$(STDOUT)"
	$(OBJCOPY) $(TARGET_ELF) $(TARGET_EXST_ELF).tmp --dump-section .exst_hash=$(TARGET_EXST_HASH_SECTION_FILE) -j .exst_hash
	rm $(TARGET_EXST_ELF).tmp

	@echo "Patching MD5 hash into HASH section" "$(STDOUT)"
	$(V1) cat $(TARGET_UNPATCHED_BIN).md5 | awk '{printf("%08x: %s",64-16,$$2);}' | xxd -r - $(TARGET_EXST_HASH_SECTION_FILE)

	$(V1) @echo "Patching updated HASH section into $(TARGET_EXST_ELF)" "$(STDOUT)"
	$(OBJCOPY) $(TARGET_ELF) $(TARGET_EXST_ELF) --update-section .exst_hash=$(TARGET_EXST_HASH_SECTION_FILE)

	$(V1) $(READELF) -S $(TARGET_EXST_ELF)
	$(V1) $(READELF) -l $(TARGET_EXST_ELF)

$(TARGET_HEX): $(TARGET_BIN)
	$(if $(EXST_ADJUST_VMA),,$(error "EXST_ADJUST_VMA not specified"))

	@echo "Creating EXST HEX from patched EXST BIN $(TARGET_BIN), VMA Adjust $(EXST_ADJUST_VMA)" "$(STDOUT)"
	$(V1) $(OBJCOPY) -I binary -O ihex --adjust-vma=$(EXST_ADJUST_VMA) $(TARGET_BIN) $@

endif

$(TARGET_ELF):  $(TARGET_OBJS) $(LD_SCRIPT) $(LD_SCRIPTS)
	@echo "Linking $(TARGET)" "$(STDOUT)"
	$(V1) $(CROSS_CC) -o $@ $(filter %.o,$^) $(LD_FLAGS)
	$(V1) $(SIZE) $(TARGET_ELF)

# .SECONDEXPANSION allows $$(dir $$@) in prerequisites — expands to the target's
# directory at rule instantiation time, wiring each .o to its pre-created dir.
.SECONDEXPANSION:

# Compile
ifeq ($(DEBUG),GDB)
$(OBJECT_DIR)/$(TARGET_ID)/%.o: %.c | $$(dir $$@)
	$(V1) echo "%% (debug) $(notdir $<)" "$(STDOUT)" && \
	$(CROSS_CC) -c -o $@ $(CFLAGS) $(CC_DEBUG_OPTIMISATION) $<
else
$(OBJECT_DIR)/$(TARGET_ID)/%.o: %.c | $$(dir $$@)
	$(V1) $(if $(findstring $(subst ./src/main/,,$<),$(SPEED_OPTIMISED_SRC)), \
	echo "%% (speed optimised) $(notdir $<)" "$(STDOUT)" && \
	$(CROSS_CC) -c -o $@ $(CFLAGS) $(CC_SPEED_OPTIMISATION) $<, \
	$(if $(findstring $(subst ./src/main/,,$<),$(SIZE_OPTIMISED_SRC)), \
	echo "%% (size optimised) $(notdir $<)" "$(STDOUT)" && \
	$(CROSS_CC) -c -o $@ $(CFLAGS) $(CC_SIZE_OPTIMISATION) $<, \
	echo "%% $(notdir $<)" "$(STDOUT)" && \
	$(CROSS_CC) -c -o $@ $(CFLAGS) $(CC_DEFAULT_OPTIMISATION) $<))
endif

# Assemble
$(OBJECT_DIR)/$(TARGET_ID)/%.o: %.s | $$(dir $$@)
	@echo "%% $(notdir $<)" "$(STDOUT)"
	$(V1) $(CROSS_CC) -c -o $@ $(ASFLAGS) $<

$(OBJECT_DIR)/$(TARGET_ID)/%.o: %.S | $$(dir $$@)
	@echo "%% $(notdir $<)" "$(STDOUT)"
	$(V1) $(CROSS_CC) -c -o $@ $(ASFLAGS) $<


# Note: invoking multiple group targets in one command (e.g. make all targets-group-1)
# is not detected and may result in overlapping parallel builds and failures.

## all               : Build all targets (excluding unsupported); prints pass/fail summary
##                     pass -k to continue on failure; summary always printed
all supported:
	$(call summary_build,$(SUPPORTED_TARGETS))

## all_with_unsupported : Build all targets (including unsupported)
all_with_unsupported:
	$(call summary_build,$(VALID_TARGETS))

## unsupported : Build unsupported targets
unsupported:
	$(call summary_build,$(UNSUPPORTED_TARGETS))

## targets-group-1   : build some targets
targets-group-1:
	$(call summary_build,$(GROUP_1_TARGETS))

## targets-group-2   : build some targets
targets-group-2:
	$(call summary_build,$(GROUP_2_TARGETS))

## targets-group-3   : build some targets
targets-group-3:
	$(call summary_build,$(GROUP_3_TARGETS))

## targets-group-4   : build some targets
targets-group-4:
	$(call summary_build,$(GROUP_4_TARGETS))

## targets-group-5   : build some targets
targets-group-5:
	$(call summary_build,$(GROUP_5_TARGETS))

## targets-group-6   : build some targets
targets-group-6:
	$(call summary_build,$(GROUP_6_TARGETS))

## targets-group-7   : build some targets
targets-group-7:
	$(call summary_build,$(GROUP_7_TARGETS))

## targets-group-8   : build some targets
targets-group-8:
	$(call summary_build,$(GROUP_8_TARGETS))

## targets-group-9   : build some targets
targets-group-9:
	$(call summary_build,$(GROUP_9_TARGETS))

## targets-group-10  : build some targets
targets-group-10:
	$(call summary_build,$(GROUP_10_TARGETS))

## targets-group-11  : build some targets
targets-group-11:
	$(call summary_build,$(GROUP_11_TARGETS))

## targets-group-12  : build some targets
targets-group-12:
	$(call summary_build,$(GROUP_12_TARGETS))

## targets-group-13  : build some targets
targets-group-13:
	$(call summary_build,$(GROUP_13_TARGETS))

## targets-group-14  : build some targets
targets-group-14:
	$(call summary_build,$(GROUP_14_TARGETS))

## targets-group-15  : build some targets
targets-group-15:
	$(call summary_build,$(GROUP_15_TARGETS))

## targets-group-16  : build some targets
targets-group-16:
	$(call summary_build,$(GROUP_16_TARGETS))

ifdef IN_SUMMARY_OUTER
# Outer intercepted invocation: real work happens in the first goal's recipe.
# Remaining goals are @: no-ops so make doesn't error on unknown targets.
# summary_build exits non-zero on any failure, which causes the first goal's
# recipe to fail — make reliably propagates a goal's own recipe failure to
# the outer exit code (unlike prerequisite failure propagation in Make 4.4+).
# _INVALID_GOALS are pre-populated into the failed marker so they appear in
# the summary count even though they produce no marker entry themselves.
# Only valid goals are forwarded to the inner make — invalid goals are
# pre-counted in the failed marker and do not need to reach the sub-make.
# Forwarding them caused the inner make to stop on the first bad goal
# (without -k) before building the valid targets that followed it.
_VALID_GOALS   := $(filter $(VALID_TARGETS), $(MAKECMDGOALS))
_INVALID_GOALS := $(filter-out $(VALID_TARGETS), $(MAKECMDGOALS))
.PHONY: $(MAKECMDGOALS)

$(wordlist 2,$(words $(MAKECMDGOALS)),$(MAKECMDGOALS)):
	@:

$(firstword $(MAKECMDGOALS)):
	$(call summary_build,$(_VALID_GOALS),$(_INVALID_GOALS))

else
# Normal invocation: named group, inner sub-make, or direct single target.
ifdef IN_SUMMARY_BUILD
# Inner sub-make (called from summary_build): run the actual build and
# record pass/fail in the per-invocation marker files.
$(VALID_TARGETS):
	@echo "Building $@"; \
	if $(MAKE) binary_hex TARGET=$@; then \
		echo "Building $@ succeeded."; \
		echo "$@" >> $(BUILD_SUMMARY_PASSED); \
	else \
		echo "Building $@ FAILED."; \
		echo "$@" >> $(BUILD_SUMMARY_FAILED); \
		exit 1; \
	fi
else
# Direct single-target invocation: route through summary_build so output
# format (=== Build summary: N succeeded, M failed ===) is consistent
# with multi-target and named-group invocations.
$(VALID_TARGETS):
	$(call summary_build,$@)
endif
endif


$(NOBUILD_TARGETS):
	$(MAKE) TARGET=$@

CLEAN_TARGETS = $(addprefix clean_,$(VALID_TARGETS) )
TARGETS_CLEAN = $(addsuffix _clean,$(VALID_TARGETS) )

## clean             : clean one target (TARGET=<name>), or all targets if TARGET is unspecified
clean:
# $(origin TARGET) returns "file" when TARGET comes from the ?= default on line 19 (no command-line override)
# → delegate to clean_all. Returns "command line" or "environment" when the user sets TARGET explicitly
# → perform the standard per-target clean of $(CLEAN_ARTIFACTS) and $(OBJECT_DIR)/$(TARGET_ID).
ifeq ($(origin TARGET), file)
	$(MAKE) clean_all
else ifneq ($(ELRS_BUILD_ALL),)
	$(V0) $(MAKE) clean ELRS=3
	$(V0) $(MAKE) clean ELRS=4
else
	@echo "Cleaning $(TARGET)"
	$(V0) rm -f $(CLEAN_ARTIFACTS)
	$(V0) rm -rf $(OBJECT_DIR)/$(TARGET_ID)
	@echo "Cleaning $(TARGET) succeeded."
endif

## clean_test        : clean up temporary / machine-generated files (tests)
clean_test:
	$(V0) cd src/test && $(MAKE) clean || true

## clean_<TARGET>    : clean up one specific target
$(CLEAN_TARGETS):
	$(V0) $(MAKE) TARGET=$(subst clean_,,$@) clean

## <TARGET>_clean    : clean up one specific target (alias for above)
$(TARGETS_CLEAN):
	$(V0) $(MAKE) TARGET=$(subst _clean,,$@) clean

## clean_all         : clean all targets (compiled objects only; obj/*.hex and obj/*.bin preserved)
clean_all:
	@echo "Cleaning all targets"
	$(V0) rm -rf $(OBJECT_DIR)
	$(V0) rm -f $(BUILD_SUMMARY_PASSED) $(BUILD_SUMMARY_FAILED)
	$(V0) cd src/test && $(MAKE) clean || true
	@echo "All targets cleaned."

## all_clean         : clean all targets (alias for clean_all)
all_clean: clean_all


flash_$(TARGET): $(TARGET_HEX)
	$(V0) stty -F $(SERIAL_DEVICE) raw speed 115200 -crtscts cs8 -parenb -cstopb -ixon
	$(V0) echo -n 'R' >$(SERIAL_DEVICE)
	$(V0) stm32flash -w $(TARGET_HEX) -v -g 0x0 -b 115200 $(SERIAL_DEVICE)

## flash             : flash firmware (.hex) onto flight controller
flash: flash_$(TARGET)

st-flash_$(TARGET): $(TARGET_BIN)
	$(V0) st-flash --reset write $< 0x08000000

## st-flash          : flash firmware (.bin) onto flight controller
st-flash: st-flash_$(TARGET)

ifneq ($(OPENOCD_COMMAND),)
openocd-gdb: $(TARGET_ELF)
	$(V0) $(OPENOCD_COMMAND) & $(CROSS_GDB) $(TARGET_ELF) -ex "target remote localhost:3333" -ex "load"
endif

## binary_hex         : build both binary and hex in one sub-make (ELF linked once; BIN+HEX via parallel objcopy)
##                     ExpressLRS SPI targets build version 3, then version 4; ELRS=3 or ELRS=4 builds one
ifneq ($(ELRS_BUILD_ALL),)
binary hex binary_hex:
	$(V0) $(MAKE) $@ ELRS=3
	$(V0) $(MAKE) $@ ELRS=4
else
binary:
	$(V0) $(MAKE) $(TARGET_BIN)

hex:
	$(V0) $(MAKE) $(TARGET_HEX)

binary_hex: $(TARGET_BIN) $(TARGET_HEX)
endif

unbrick_$(TARGET): $(TARGET_HEX)
	$(V0) stty -F $(SERIAL_DEVICE) raw speed 115200 -crtscts cs8 -parenb -cstopb -ixon
	$(V0) stm32flash -w $(TARGET_HEX) -v -g 0x0 -b 115200 $(SERIAL_DEVICE)

## unbrick           : unbrick flight controller
unbrick: unbrick_$(TARGET)

## cppcheck          : run static analysis on C source code
cppcheck: $(CSOURCES)
	$(V0) $(CPPCHECK)

cppcheck-result.xml: $(CSOURCES)
	$(V0) $(CPPCHECK) --xml-version=2 2> cppcheck-result.xml

# mkdirs
$(DL_DIR):
	$(V1) mkdir -p $@

$(TOOLS_DIR):
	$(V1) mkdir -p $@

## version           : print firmware version
version:
	@echo $(FC_VER)

## help              : print this help message and exit
help: Makefile make/tools.mk
	@echo ""
	@echo "Makefile for the $(FORKNAME) firmware"
	@echo ""
	@echo "Usage:"
	@echo "        make [V=<verbosity>] [TARGET=<target>] [OPTIONS=\"<options>\"]"
	@echo "Or:"
	@echo "        make <target> [V=<verbosity>] [OPTIONS=\"<options>\"]"
	@echo ""
	@echo "Valid TARGET values are: $(VALID_TARGETS)"
	@echo ""
	@sed -n 's/^## //p' $?

## targets           : print a list of all valid target platforms (for consumption by scripts)
targets:
	@echo "Valid targets:       $(VALID_TARGETS)"
	@echo "Supported targets:   $(SUPPORTED_TARGETS)"
	@echo "Unsupported targets: $(UNSUPPORTED_TARGETS)"
	@echo "Target:              $(TARGET)"
	@echo "Base target:         $(BASE_TARGET)"
	@echo "targets-group-1:     $(GROUP_1_TARGETS)"
	@echo "targets-group-2:     $(GROUP_2_TARGETS)"
	@echo "targets-group-16:    $(GROUP_16_TARGETS)"

	@echo "targets-group-1:     $(words $(GROUP_1_TARGETS)) targets"
	@echo "targets-group-2:     $(words $(GROUP_2_TARGETS)) targets"
	@echo "targets-group-16:    $(words $(GROUP_16_TARGETS)) targets"
	@echo "total in all groups  $(words $(SUPPORTED_TARGETS)) targets"

## target-mcu        : print the MCU type of the target
target-mcu:
	@echo $(TARGET_MCU)

## targets-by-mcu    : make all targets that have a MCU_TYPE mcu
targets-by-mcu:
	@echo "Building all $(MCU_TYPE) targets..."
	$(V1) _targets=""; \
	for target in $(VALID_TARGETS); do \
		TARGET_MCU_TYPE=$$($(MAKE) -s TARGET=$${target} target-mcu); \
		if [ "$${TARGET_MCU_TYPE}" = "$${MCU_TYPE}" ]; then \
			_targets="$$_targets $$target"; \
		fi; \
	done; \
	[ -n "$$_targets" ] && $(MAKE) $$_targets

## targets-f4        : make all F4 targets
targets-f4:
	$(V1) $(MAKE) -s targets-by-mcu MCU_TYPE=STM32F4

## targets-f7        : make all F7 targets
targets-f7:
	$(V1) $(MAKE) -s targets-by-mcu MCU_TYPE=STM32F7

## targets-h7        : make all H7 targets
targets-h7:
	$(V1) $(MAKE) -s targets-by-mcu MCU_TYPE=STM32H7

## test              : run the cleanflight test suite
## junittest         : run the cleanflight test suite, producing Junit XML result files.
test junittest:
	$(V0) cd src/test && $(MAKE) $@


check-target-independence:
	$(V1) for test_target in $(VALID_TARGETS); do \
		FOUND=$$(grep -rE "\W$${test_target}\W?" src/main | grep -vE "(//)|(/\*).*\W$${test_target}\W?" | grep -vE "^src/main/target"); \
		if [ "$${FOUND}" != "" ]; then \
			echo "Target dependencies found:"; \
			echo "$${FOUND}"; \
			exit 1; \
		fi; \
	done

check-fastram-usage-correctness:
	$(V1) NON_TRIVIALLY_INITIALIZED=$$(grep -Ern "\W?FAST_RAM_ZERO_INIT\W.*=.*" src/main/ | grep -Ev "=\s*(false|NULL|0(\.0*f?)?)\s*[,;]"); \
	if [ "$${NON_TRIVIALLY_INITIALIZED}" != "" ]; then \
		echo "Non-trivially initialized FAST_RAM_ZERO_INIT variables found, use FAST_RAM instead:"; \
		echo "$${NON_TRIVIALLY_INITIALIZED}"; \
		exit 1; \
	fi; \
	TRIVIALLY_INITIALIZED=$$(grep -Ern "\W?FAST_RAM\W.*;" src/main/ | grep -v "="); \
	EXPLICITLY_TRIVIALLY_INITIALIZED=$$(grep -Ern "\W?FAST_RAM\W.*;" src/main/ | grep -E "=\s*(false|NULL|0(\.0*f?)?)\s*[,;]"); \
	if [ "$${TRIVIALLY_INITIALIZED}$${EXPLICITLY_TRIVIALLY_INITIALIZED}" != "" ]; then \
		echo "Trivially initialized FAST_RAM variables found, use FAST_RAM_ZERO_INIT instead to save FLASH:"; \
		echo "$${TRIVIALLY_INITIALIZED}\n$${EXPLICITLY_TRIVIALLY_INITIALIZED}"; \
		exit 1; \
	fi;

# rebuild everything when makefile changes
$(TARGET_OBJS) : Makefile

# include auto-generated dependencies
-include $(TARGET_DEPS)
