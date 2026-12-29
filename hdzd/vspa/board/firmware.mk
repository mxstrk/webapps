# SPDX-License-Identifier: BSD-3-Clause
#
# Build rules for a VSPA image on top of NXP's la931x_iqplayer project.
#
# The iqplayer project is never edited in place. An image is an overlay: $(EXT)/overlay/ mirrors iqplayer_cwproj/ and
# replaces whole files; $(EXT)/src/* and include/*.h are copied into Sources/ and include/. The build stages the
# project into build/<name>/, lays the overlay on top and runs NXP's own Makefiles. Called from the Makefile here.
#
# fsvspacc reports some failures on stdout and still exits 0, so the log is grepped.

IQPLAYER  ?=
VSPA_TOOL ?= /opt/VSPA_Tools_vbeta_14_00_781

# fsvspacc needs its own libs on the loader path.
export LD_LIBRARY_PATH := $(VSPA_TOOL)/lib:$(VSPA_TOOL)/library$(if $(LD_LIBRARY_PATH),:$(LD_LIBRARY_PATH))

CONFIGS ?= 0T1R
ifneq ($(filter-out 0T1R,$(CONFIGS)),)
$(error CONFIGS must be 0T1R (got "$(CONFIGS)"))
endif

EXT   ?=
NAME  ?= $(if $(EXT),$(EXT),pristine)
BUILD_ROOT := $(abspath build)
STAGE  = $(BUILD_ROOT)/$(NAME)
EXTRA_DEFS ?=

ELD      = $(STAGE)/Debug_IQPLAYER_0T1R/apm-iqplayer-0T1R.eld

.PHONY: all build stage

all: build

stage:
	@test -d $(IQPLAYER) || { echo "la931x_iqplayer not found at $(IQPLAYER): set IQPLAYER_DIR"; exit 1; }
	@test -n "$(NAME)" || { echo "NAME is empty"; exit 1; }
	@mkdir -p $(BUILD_ROOT)
	@if [ -d "$(BUILD_ROOT)/$(NAME)" ]; then mv "$(BUILD_ROOT)/$(NAME)" "$(BUILD_ROOT)/.old.$(NAME).$$$$"; fi
	@mkdir -p $(STAGE)
	@cp -r $(IQPLAYER)/. $(STAGE)/
ifneq ($(EXT),)
	@test -d $(EXT) || { echo "no such extension: $(EXT)"; exit 1; }
	@cp -r $(EXT)/overlay/. $(STAGE)/
	@if [ -d $(EXT)/src ];     then cp $(EXT)/src/*     $(STAGE)/Sources/; fi
	@if [ -d $(EXT)/include ]; then cp $(EXT)/include/*.h $(STAGE)/include/; fi
	@echo "staged $(IQPLAYER) + $(EXT) -> build/$(NAME)"
else
	@echo "staged $(IQPLAYER) (pristine) -> build/$(NAME)"
endif

build: stage
	@$(MAKE) --no-print-directory -C $(STAGE)/vspa-sdk VSPA_TOOL="$(VSPA_TOOL)" PROJ_DIR="$(STAGE)" all \
	    >$(STAGE)/build.log 2>&1 \
	  && $(MAKE) --no-print-directory -C $(STAGE)/vspa-lib VSPA_TOOL="$(VSPA_TOOL)" PROJ_DIR="$(STAGE)" all \
	    >>$(STAGE)/build.log 2>&1 \
	  && $(MAKE) --no-print-directory -C $(STAGE)/Sources VSPA_TOOL="$(VSPA_TOOL)" PROJ_DIR="$(STAGE)" \
	    CONFIGS="$(CONFIGS)" EXTRA_DEFS="$(EXTRA_DEFS)" all \
	    >>$(STAGE)/build.log 2>&1 \
	  || { echo "LINK FAILED ($(NAME)) - see build/$(NAME)/build.log"; \
	       grep -iE 'error|overflow|undefined|does not fit' $(STAGE)/build.log | head -20; exit 1; }
	@if grep -qiE 'error:|does not fit|overflow' $(STAGE)/build.log; then \
	    echo "LINK FAILED ($(NAME)):"; \
	    grep -iE 'error:|does not fit|overflow' $(STAGE)/build.log | head -20; exit 1; \
	fi
	@test -f $(ELD) || { echo "LINK FAILED ($(NAME)): no ELD"; exit 1; }
	@cp $(ELD) $(STAGE)/$(NAME).eld
	@echo "link OK ($(NAME)): build/$(NAME)/$(NAME).eld  md5 $$(md5sum $(ELD) | cut -c1-8)"

