# SPDX-License-Identifier: MPL-2.0
#
# hdz-img: the HDZ-B VSPA image for the board. It runs under the stock M4 and is swapped in through the RFNM
# VSPA registry (helper vspa/helper/hdz_vspa.ko, caps 0x20).
#
# The build takes these by reference. They are copied into build/ext-<name> at build time and never duplicated in git.
#   vspa/probe/fw/overlay/Sources/_main.c + fw/include/fpv_probe.h   handshake and park (mailbox word or host
#                                                                           park_req), built with -DFPV_PROBE_HOOKS
#   vspa/image/src/hdz_img.c + include/*.h          the image: RX pump 54 MSps, TRACK per symbol, records, TX
#   vspa/kernels/chain/hdz_srcs.py                  the TRACK chain sources and include dirs (one list, as the ISS)
#   vspa/board/fw/src/hdz_board.c                   the three hooks (only HOOKS=c; default HOOKS=alias)
#   vspa/board/fw/overlay/Sources/Makefile, LCF/    flags + .sx rule; stack 1 KB, 8 KB overlay window resident
# The build runs on NXP's la931x_iqplayer project (firmware.mk). It needs the NXP VSPA toolchain and clones of
# github.com/nxp-qoriq/la931x_iqplayer and github.com/nxp-qoriq/la931x_vspa_common: set IQPLAYER_DIR and VSPA_COMMON.
# The result is then stamped
# (.rfnm_ident abi 1, caps 0x20).
#
#   make                  build/hdz-img.eld       HDZ_IMG_TX=1: the 2-card test (RX on card 1 + TX playback on card 0),
#                                                 TX plan B (host loop cs16 at 54 MS/s, VSPA fetch -> DAC); ACQ stub:
#                                                 TRACK from the host's inj_* (hdz_img.py prep --inject, run --inject-on)
#   make TX=0             build/hdz-img-rx.eld    the product (RX only)
#   make X2=1             build/hdz-img-x2.eld    TX plan C (HDZ_IMG_TX_X2=1: 27 MS/s loop, vendor x2 on the VSPA)
#   make ACQ=1            build/hdz-img-acq.eld   with acquisition (kernels/acq): too big for the PRAM next to TX
#   YIELD=1 (default)     -DHDZ_YIELD: hdz_track calls the image's hdz_yield (pump inside TRACK), RX 384-sample
#                         commands in a 3 072-word ring, TX 256-sample DAC commands (hdz_img.h); YIELD=0 -> -noyield
#                         (RX 512 x 8, TX 1 024: does not fit IPPU with TX)
#   make mem              PRAM / VCPU DMEM / IPPU table from the link map
#   IMG_DEFS="A=1 B=2"    extra -D for the image
#   DBGMEM=1              NOT FOR SILICON: links with 32 KB VCPU DMEM (IPPU moved to 0x8000) and 64 KB PRAM, caps 0x0,
#                         name suffix -dbgmem, for the ISS glue test while the real image does not fit (the ISS model
#                         has far more memory); `mem` still reports against the silicon limits
IQPLAYER_DIR ?= $(abspath ../../../../la931x_iqplayer)
VSPA_COMMON  ?= $(abspath ../../../../la931x_vspa_common)
VSPA_TOOL ?= /opt/VSPA_Tools_vbeta_14_00_781
FWMK      = $(CURDIR)/firmware.mk
LIB       = $(VSPA_COMMON)/vspa-lib
H         = $(abspath ../..)
HV        = $(H)/vspa
PROBE     = $(abspath ../probe)
TX       ?= 1
X2       ?= 0
ACQ      ?= 0
YIELD    ?= 1
CAPS     ?= $(if $(filter 1,$(DBGMEM)),0x0,0x20)
RANK     ?= 90
IMG_DEFS ?=
DBGMEM   ?= 0
NAME     ?= $(if $(filter 1,$(TX)),hdz-img,hdz-img-rx)$(if $(filter 1,$(TX)),$(if $(filter 1,$(X2)),-x2))$(if $(filter 1,$(ACQ)),-acq)$(if $(filter 1,$(YIELD)),,-noyield)$(if $(filter 1,$(DBGMEM)),-dbgmem)
GITHASH  ?= $(shell git rev-parse --short HEAD 2>/dev/null)$(shell test -z "$$(git status --porcelain -- .. 2>/dev/null)" || echo +)
B = $(CURDIR)/build
EXT = $(B)/ext-$(NAME)

# the chain's own list (kernels/chain/hdz_srcs.py)
PYSRCS = import sys; sys.path.insert(0, "$(HV)/kernels/chain"); import hdz_srcs as s
CHAIN_SRCS := $(shell python3 -c '$(PYSRCS); print(" ".join(s.chain_srcs("$(LIB)")))')
CHAIN_INCS := $(shell python3 -c '$(PYSRCS); print(" ".join(s.chain_includes("$(LIB)")))')
# TX plan C only: the vendor x2 (plan B fetches the host's 54 MS/s loop straight into the DAC slots)
TX_SRCS   = $(if $(filter 1,$(TX)),$(if $(filter 1,$(X2)),$(LIB)/resample_ddc_interp/src/X2_interp_tap32_filter.sx))
# acquisition (kernels/acq)
ACQ_SRCS  = $(if $(filter 1,$(ACQ)),$(HV)/kernels/acq/src/hdz_acq.c $(LIB)/vector/source/dot_prod_asm.sx)
ACQ_INCS  = $(if $(filter 1,$(ACQ)),$(HV)/kernels/acq/src)

# HOOKS=alias (default): the probe main calls hdz_img_init/poll/stop directly (-Dfpv_hook_*=hdz_img_* on _main.c only;
# hdz_img_poll's int result is ignored, as hdz_board.c's (void) cast did), saving the 144 B of fw/src/hdz_board.c
# wrappers in PRAM. HOOKS=c links hdz_board.c as before.
HOOKS ?= alias
HOOK_DEFS = -Dfpv_hook_init=hdz_img_init -Dfpv_hook_poll=hdz_img_poll -Dfpv_hook_stop=hdz_img_stop
SRCS = $(PROBE)/fw/overlay/Sources/_main.c $(if $(filter c,$(HOOKS)),$(CURDIR)/fw/src/hdz_board.c) $(HV)/image/src/hdz_img.c \
       $(CHAIN_SRCS) $(TX_SRCS) $(ACQ_SRCS) $(LIB)/atan/src/atan_coeff.txt
HDRS = $(PROBE)/fw/include/fpv_probe.h $(wildcard $(HV)/image/include/*.h) \
       $(foreach d,$(CHAIN_INCS) $(ACQ_INCS),$(wildcard $(d)/*.h))
OBJS = $(foreach f,$(filter %.c %.sx,$(notdir $(SRCS))),$(if $(filter %.c,$(f)),$(f:.c=.o),$(f:.sx=.obj)))
DEFS = -DHDZ_IMG_TX=$(TX) -DHDZ_IMG_TX_X2=$(X2) $(if $(filter 1,$(ACQ)),-DHDZ_HAVE_ACQ) $(if $(filter 1,$(YIELD)),-DHDZ_YIELD) $(foreach d,$(IMG_DEFS),-D$(d))

.PHONY: all mem
all: $(B)/$(NAME).eld

mem: $(B)/$(NAME).eld
	python3 tools/hdz_img.py mem $<

$(B)/$(NAME)/$(NAME).eld: $(SRCS) $(HDRS) fw/overlay/Sources/Makefile fw/overlay/LCF/la9310_iqplayer.lcf Makefile
	@test -z "$$(echo $(notdir $(SRCS) $(HDRS)) | tr ' ' '\n' | sort | uniq -d)" || \
	    { echo "duplicate basenames in the source list"; exit 1; }
	rm -rf $(EXT); mkdir -p $(EXT)/overlay $(EXT)/src $(EXT)/include
	cp -r fw/overlay/. $(EXT)/overlay/
	$(if $(filter 1,$(DBGMEM)),sed -i -e 's/^VCPU_DRAMSize = (16\*1024);/VCPU_DRAMSize = (32*1024); \/\/ DBGMEM: NOT FOR SILICON/' \
	    -e 's/^VCPU_TopMemAddress[[:space:]]*= 0x4000;/VCPU_TopMemAddress = 0x8000;/' -e 's/^IPPU_DRAM_start = 0x4000;/IPPU_DRAM_start = 0x8000;/' \
	    -e 's/^IPPU_TopMemAddress[[:space:]]*= 0x8000;/IPPU_TopMemAddress = 0xC000;/' \
	    -e 's/^VCPU_PRAMSize = (32\*1024);/VCPU_PRAMSize = (64*1024); \/\/ DBGMEM/' $(EXT)/overlay/LCF/la9310_iqplayer.lcf && \
	    grep -c "0x8000;\|DBGMEM" $(EXT)/overlay/LCF/la9310_iqplayer.lcf | grep -qx 4)
	echo "HDZ_OBJS = $(OBJS)" > $(EXT)/overlay/Sources/hdz_objs.mk
	$(if $(filter alias,$(HOOKS)),echo "HDZ_CFLAGS__main = $(HOOK_DEFS)" >> $(EXT)/overlay/Sources/hdz_objs.mk)
	cp $(SRCS) $(EXT)/src/
	cp $(HDRS) $(EXT)/include/
	$(MAKE) --no-print-directory -f $(FWMK) IQPLAYER=$(IQPLAYER_DIR)/iqplayer_cwproj VSPA_TOOL=$(VSPA_TOOL) \
	    EXT=$(EXT) NAME=$(NAME) EXTRA_DEFS="$(DEFS)" build

$(B)/$(NAME).eld: $(B)/$(NAME)/$(NAME).eld $(PROBE)/tools/stamp_ident.py tools/hdz_img.py
	python3 $(PROBE)/tools/stamp_ident.py $< $@ --abi 1 --caps $(CAPS) --rank $(RANK) --name $(NAME) --githash "$(GITHASH)"
	python3 tools/hdz_img.py addr $@
	python3 tools/hdz_img.py mem $@ || $(if $(filter 1,$(DBGMEM)),echo "(DBGMEM: over the silicon limits, ISS only)",{ rm -f $@; echo "$@ removed: over the silicon memory limits"; exit 1; })
