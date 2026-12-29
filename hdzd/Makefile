# SPDX-License-Identifier: MPL-2.0
# hdzd: HDZ-B digital FPV receiver. Host build:
#   make            self test, record test, benches and the board programs, natively (no librfnm needed)
#   make selftest   hdz_selftest + hdz_rec_test (each prints RESULT: PASS/FAIL)
# Board build (A53), after `make clean`; the bundle's `make cross APPS=hdzd` does this:
#   make WITH_RFNM=1 CXX="aarch64-linux-gnu-g++ --sysroot=$S" ARCHFLAGS=-mcpu=cortex-a53 RFNM_SYSROOT=$S \
#     ASIO_INC="-I$S/usr/local/include" LDFLAGS="-L$S/usr/local/lib -Wl,-rpath-link,..."
# The VSPA image and the kernel helper have their own Makefiles: vspa/board, vspa/helper (see README.md).
#
# -fcx-limited-range is load-bearing (no __mulsc3 per complex multiply). Full -ffast-math is deliberately NOT used.
CXX ?= g++
ARCHFLAGS ?=
CXXFLAGS ?= -O3 -g
CXXFLAGS += -std=c++17 -Wall -Wextra -pthread -fcx-limited-range -ftree-vectorize $(ARCHFLAGS) -Isrc -Imodel
LDFLAGS ?=
# The sysroot's own library folders first: Debian's cross g++ otherwise links the host's cross libm, which can be newer
# than the board's glibc.
ifneq ($(RFNM_SYSROOT),)
ifeq ($(WITH_RFNM),1)
override LDFLAGS += -L$(RFNM_SYSROOT)/lib/aarch64-linux-gnu -L$(RFNM_SYSROOT)/usr/lib/aarch64-linux-gnu
endif
endif

LIB_SRCS = src/hdz_phy.cpp src/hdz_tx.cpp src/hdz_rx.cpp src/hdz_resample.cpp src/hdz_pic.cpp src/hdz_testcard.cpp \
           model/hdz_vspa.cpp model/hdz_rx_fx.cpp model/hdz_acq_fx.cpp
LIB_OBJS  = $(LIB_SRCS:.cpp=.o)
HOST_OBJS = src/hdz_records.o src/hdz_frame_rx.o
HDRS = $(wildcard src/*.h) $(wildcard model/*.h)

TESTS = hdz_selftest tools/hdz_rec_test tools/hdz_loop tools/pic_test
BOARD = tools/hdz_rxrec tools/hdz_acqdump tools/hdz_txloop tools/hdz_rxfile
ifeq ($(WITH_RFNM),1)
BOARD += hdz_clock
endif

all: $(TESTS) $(BOARD)

%.o: %.cpp $(HDRS)
	$(CXX) $(CXXFLAGS) -c -o $@ $<

# the bit-exact VSPA model: no FMA contraction, ever
model/%.o: model/%.cpp $(HDRS)
	$(CXX) $(CXXFLAGS) -ffp-contract=off -c -o $@ $<

hdz_selftest: src/hdz_selftest.o $(LIB_OBJS)
tools/hdz_loop: tools/hdz_loop.o $(LIB_OBJS)
tools/pic_test: tools/pic_test.o src/hdz_pic.o src/hdz_testcard.o
tools/hdz_rec_test: tools/hdz_rec_test.o $(HOST_OBJS) $(LIB_OBJS)
tools/hdz_txloop: tools/hdz_txloop.o $(LIB_OBJS)
tools/hdz_rxfile: tools/hdz_rxfile.o $(LIB_OBJS)
hdz_selftest tools/hdz_loop tools/pic_test tools/hdz_rec_test tools/hdz_txloop tools/hdz_rxfile:
	$(CXX) $(CXXFLAGS) $(LDFLAGS) -o $@ $^

# dlopen()s libturbojpeg when present
tools/hdz_rxrec: tools/hdz_rxrec.o $(HOST_OBJS) src/hdz_phy.o src/hdz_pic.o src/hdz_testcard.o src/jpeg.o
	$(CXX) $(CXXFLAGS) $(LDFLAGS) -o $@ $^ -ldl

# fixed-point acquisition: every source without FMA contraction, so in one command of its own
tools/hdz_acqdump: tools/hdz_acqdump.cpp $(LIB_SRCS) $(HDRS)
	$(CXX) $(CXXFLAGS) -ffp-contract=off $(LDFLAGS) -o $@ $< $(LIB_SRCS)

hdz_clock: src/clock_session.cpp
	$(CXX) $(CXXFLAGS) $(ASIO_INC) $(LDFLAGS) -o $@ $< -lrfnm

selftest: hdz_selftest tools/hdz_rec_test
	./hdz_selftest
	./tools/hdz_rec_test --tmp $${TMPDIR:-/tmp}

clean:
	rm -f $(TESTS) $(BOARD) hdz_clock src/*.o model/*.o tools/*.o

.PHONY: all selftest clean
