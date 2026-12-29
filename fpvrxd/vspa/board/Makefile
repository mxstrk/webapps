# SPDX-License-Identifier: MPL-2.0
#
# fpv-img: the fpvrxd VSPA image for the board. It runs under the stock M4 and is swapped in through the
# RFNM VSPA registry (helper fpv_vspa.ko, caps 0x10).
#
# The build takes these by reference. They are copied into build/ext-<name> at build time and never duplicated in git.
#   vspa/probe/fw/overlay/Sources/_main.c + fw/include/fpv_probe.h   handshake and park (mailbox word or host
#                                                                    park_req), built with -DFPV_PROBE_HOOKS
#   vspa/image/src/fpv_img.c + include/fpv_img.h                     the image: RX pump, chain, records, TX playback
#   vspa/kernels/{dc,disc,vid,slice}/src, common/fpv_sync.c ...      the chain kernels
#   vspa/board/fw/src/fpv_board.c                                    the three hooks
#   vspa/board/fw/overlay/Sources/Makefile, LCF/                     object list; stack 1 KB
# The build runs on NXP's la931x_iqplayer project with firmware.mk. It needs the NXP VSPA toolchain
# and clones of github.com/nxp-qoriq/la931x_iqplayer and github.com/nxp-qoriq/la931x_vspa_common: set IQPLAYER_DIR
# and VSPA_COMMON. The result is then stamped
# (.rfnm_ident abi 1, caps 0x10).
#
#   make                  build/fpv-img.eld       FPV_IMG_TX=1: the 2-card test (RX on card 1 + TX playback on card 0)
#   make TX=0             build/fpv-img-rx.eld    the product (RX only), record format 2 (stage 6: the chroma kernel in
#                         the image, 2752-B slots, ring version 2)
#   make FMT=1|2          record format override (default: 2 with TX=0, 1 with TX=1; the TX build has no DMEM for 2).
#                         A non-default format gets -fmt<N> in the name
#   make FETCHN=1         TX fetch with one read in flight (the default of fpv_img.h; it plays only 64 MSps
#                         on a board), build/fpv-img-f1.eld. Default here: 2 reads in flight (channels 0x8/0x9)
#   make AHEAD=2          RX read-ahead 2 (posted - done <= 2: one read queued) instead of fpv_img.h's 3 (build/fpv-img-a2.eld)
#   make MSPS=184         AXIQ input at 184.32 MSps (÷8 decimation). Only if the host applies RX at 23.04 MS/s (rx_dcs 0).
IQPLAYER_DIR ?= $(abspath ../../../../la931x_iqplayer)
VSPA_COMMON  ?= $(abspath ../../../../la931x_vspa_common)
VSPA_TOOL ?= /opt/VSPA_Tools_vbeta_14_00_781
FWMK      = $(CURDIR)/firmware.mk
V         = $(abspath ..)
TX       ?= 1
MSPS     ?= 92
FETCHN   ?= 2
AHEAD    ?=
FMT      ?= $(if $(filter 1,$(TX)),1,2)
FMTDEF    = $(if $(filter 1,$(TX)),1,2)
CAPS     ?= 0x10
RANK     ?= 90
NAME     ?= $(if $(filter 1,$(TX)),fpv-img,fpv-img-rx)$(if $(filter 184,$(MSPS)),-184)$(if $(filter 1,$(TX)),$(if $(filter 1,$(FETCHN)),-f1))$(if $(AHEAD),-a$(AHEAD))$(if $(filter $(FMTDEF),$(FMT)),,-fmt$(FMT))
GITHASH  ?= $(shell git rev-parse --short HEAD 2>/dev/null)$(shell test -z "$$(git status --porcelain -- .. 2>/dev/null)" || echo +)
B = $(CURDIR)/build
EXT = $(B)/ext-$(NAME)

SRCS = $(V)/probe/fw/overlay/Sources/_main.c $(V)/board/fw/src/fpv_board.c $(V)/image/src/fpv_img.c \
       $(V)/kernels/dc/src/fpv_dc.c $(V)/kernels/disc/src/fpv_disc.c $(V)/kernels/vid/src/fpv_vid.c \
       $(V)/common/fpv_sync.c $(V)/kernels/slice/src/fpv_slice.c $(V)/kernels/slice/src/fpv_slice_au.sx \
       $(VSPA_COMMON)/vspa-lib/atan/src/atan_alloc.c $(VSPA_COMMON)/vspa-lib/atan/src/atan_coeff.txt \
       $(V)/kernels/chroma/src/fpv_chroma.c
HDRS = $(V)/probe/fw/include/fpv_probe.h $(V)/image/include/fpv_img.h $(V)/common/fpv_rec.h $(V)/common/fpv_sync.h \
       $(V)/common/fpv_slice_io.h $(V)/common/fpv_taps.h $(V)/kernels/dc/src/fpv_dc.h $(V)/kernels/disc/src/fpv_disc.h \
       $(V)/kernels/vid/src/fpv_vid.h $(V)/kernels/slice/src/fpv_slice.h $(V)/kernels/txplay/src/fpv_interp_taps.h \
       $(V)/kernels/common/decimator.h $(VSPA_COMMON)/vspa-lib/atan/include/atan.h \
       $(V)/kernels/chroma/src/fpv_chroma.h $(V)/kernels/chroma/src/fpv_chroma_tab.h

.PHONY: all
all: $(B)/$(NAME).eld

$(B)/$(NAME)/$(NAME).eld: $(SRCS) $(HDRS) fw/overlay/Sources/Makefile fw/overlay/LCF/la9310_iqplayer.lcf
	mkdir -p $(EXT)/overlay $(EXT)/src $(EXT)/include
	cp -r fw/overlay/. $(EXT)/overlay/
	cp $(SRCS) $(EXT)/src/
	cp $(HDRS) $(EXT)/include/
	$(MAKE) --no-print-directory -f $(FWMK) IQPLAYER=$(IQPLAYER_DIR)/iqplayer_cwproj VSPA_COMMON=$(abspath $(VSPA_COMMON)) VSPA_TOOL=$(VSPA_TOOL) \
	    EXT=$(EXT) NAME=$(NAME) EXTRA_DEFS="-DFPV_IMG_TX=$(TX) -DFPV_IN_MSPS=$(MSPS) -DFPV_TX_FETCHN=$(FETCHN)u$(if $(AHEAD), -DFPV_RX_AHEAD=$(AHEAD)u) -DFPV_REC_FMT=$(FMT)" \
	    FPV_REC_FMT=$(FMT) build

$(B)/$(NAME).eld: $(B)/$(NAME)/$(NAME).eld $(V)/probe/tools/stamp_ident.py
	python3 $(V)/probe/tools/stamp_ident.py $< $@ --abi 1 --caps $(CAPS) --rank $(RANK) --name $(NAME) --githash "$(GITHASH)"
	python3 tools/fpv_img.py addr $@
