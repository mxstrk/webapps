# SPDX-License-Identifier: MPL-2.0
# Host model of the fpvrxd VSPA chain.
#   make            -> build/g0
#   make run        -> g0 8 frames at 30 dB CNR and at 16 dB CNR
#   make vectors    -> build/vec/{input_sm16.bin,records.bin} (3 frames, 30 dB)
SRC = ../../src
CC = gcc
CXX = g++
CFLAGS = -O2 -std=c99 -Wall -Wextra -ffp-contract=off
CXXFLAGS = -O2 -std=c++17 -Wall -ffp-contract=off -fcx-limited-range
OBJ = build/fpv_dsp.o build/fpv_sync.o build/consumer.o build/g0.o build/rx.o build/pal.o

all: build/g0
build/%.o: %.c fpv_dsp.h ../common/*.h
	@mkdir -p build; $(CC) $(CFLAGS) -c $< -o $@
build/fpv_sync.o: ../common/fpv_sync.c ../common/*.h
	@mkdir -p build; $(CC) $(CFLAGS) -c $< -o $@
build/%.o: %.cpp consumer.h ../common/*.h fpv_dsp.h
	@mkdir -p build; $(CXX) $(CXXFLAGS) -c $< -o $@
build/rx.o: $(SRC)/rx.cpp $(SRC)/rx.h
	@mkdir -p build; $(CXX) $(CXXFLAGS) -c $< -o $@
build/pal.o: $(SRC)/pal.cpp $(SRC)/pal.h
	@mkdir -p build; $(CXX) $(CXXFLAGS) -c $< -o $@
build/g0: $(OBJ)
	$(CXX) $(OBJ) -o $@ -lpthread -lm
run: build/g0
	./build/g0 8 30
	./build/g0 8 16
vectors: build/g0
	mkdir -p build/vec; ./build/g0 3 30 300 -200 0 build/vec
clean:
	rm -rf build
.PHONY: all run vectors clean
