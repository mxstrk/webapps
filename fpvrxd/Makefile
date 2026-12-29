# SPDX-License-Identifier: MPL-2.0
# fpvrxd build. Host selftest/loopback/replay build: `make` (no librfnm needed).
# Board build is driven by the bundle's top Makefile `cross` target, which passes
#   WITH_RFNM=1 CXX="aarch64-linux-gnu-g++ --sysroot=$S" ARCHFLAGS=-mcpu=cortex-a53
#   ASIO_INC="-I$S/usr/local/include" LDFLAGS="-L$S/usr/local/lib -Wl,-rpath-link,..."
# so every variable below is only ever set with ?= or +=.
#
# ARCHFLAGS is empty on the x86 host. -fcx-limited-range is load-bearing: without it GCC
# emits __mulsc3 for every std::complex<float> multiply (discriminator, NCO, chroma demod).
# Full -ffast-math is deliberately NOT used.
# -ldl: libturbojpeg.so.0 is dlopen()ed at run time when present (the board has the library
# but no headers; nothing links against it).
CXX ?= g++
ARCHFLAGS ?=
CXXFLAGS ?= -O3 -g
CXXFLAGS += -I$(COMMON)
CXXFLAGS += -std=c++17 -Wall -Wextra -pthread -fcx-limited-range -ftree-vectorize $(ARCHFLAGS)
LDFLAGS ?=
LDLIBS = -pthread -ldl

COMMON ?= ../common
SRCS = src/main.cpp src/daemon.cpp src/selftest.cpp src/selfloop.cpp src/sources.cpp src/jpeg.cpp src/mjpeg.cpp src/pal.cpp src/rx.cpp src/line_source.cpp src/ring_source.cpp src/vspa_ctl.cpp \
       src/chroma_ref.cpp
ifeq ($(WITH_RFNM),1)
# the librfnm adapters: live RX source + continuous TX
CXXFLAGS += -DWITH_RFNM=1 $(ASIO_INC)
SRCS += src/capture_rfnm.cpp src/tx_rfnm.cpp
LDLIBS += -lrfnm
else
SRCS += src/rfnm_stubs.cpp
endif

OBJS = $(SRCS:.cpp=.o) src/rfnm_httpd.o
CHROMA = vspa/kernels/chroma/src
HDRS = $(wildcard src/*.h) vspa/common/fpv_rec.h $(CHROMA)/fpv_chroma.h $(CHROMA)/fpv_chroma_tab.h $(COMMON)/rfnm_httpd.h $(COMMON)/rfnm_json.h $(COMMON)/rfnm_boardconf.h

# relink when the object list changes (host <-> WITH_RFNM in the same tree)
$(shell echo "$(OBJS)" | cmp -s - .objlist 2>/dev/null || echo "$(OBJS)" > .objlist)

fpvrxd: $(OBJS) .objlist
	$(CXX) $(CXXFLAGS) $(LDFLAGS) -o $@ $(OBJS) $(LDLIBS)

%.o: %.cpp $(HDRS)
	$(CXX) $(CXXFLAGS) -c -o $@ $<

# the chroma kernel's bit-exact model (selftest format-2 records): no FMA contraction (aarch64 GCC fuses by default)
src/chroma_ref.o: src/chroma_ref.cpp $(CHROMA)/fpv_chroma_ref.c $(HDRS)
	$(CXX) $(CXXFLAGS) -ffp-contract=off -Wno-unused-parameter -c -o $@ $<

selftest: fpvrxd
	./fpvrxd --selftest

# DSP harness (host only)
tools/loop_test: tools/loop_test.cpp src/pal.o src/rx.o
	$(CXX) $(CXXFLAGS) -o $@ $^ $(LDLIBS)

# a record file played into a ring in a file, in real time: the desk test of --ring
tools/ring_sim: tools/ring_sim.cpp vspa/common/fpv_rec.h
	$(CXX) $(CXXFLAGS) -o $@ $< $(LDLIBS)

clean:
	rm -f fpvrxd tools/loop_test tools/ring_sim src/*.o .objlist

.PHONY: selftest clean

# the shared fleet httpd (apps/common) builds into this tree so `make clean` sweeps it
src/rfnm_httpd.o: $(COMMON)/rfnm_httpd.cpp $(COMMON)/rfnm_httpd.h $(COMMON)/rfnm_json.h
	$(CXX) $(CXXFLAGS) -c -o $@ $<
