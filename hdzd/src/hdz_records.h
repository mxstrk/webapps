// SPDX-License-Identifier: MPL-2.0
// hdzd: host side of the VSPA -> host record (SPEC.md §9, record v1), cell extraction.
//
// Record v1 = 528 bytes = 132 little-endian 32-bit words, two header variants (payload identical):
//   IMAGE (vspa/image/include/hdz_rec.h, written by hdz_track in kernels/chain, what the VSPA DMAs):
//     w0  0x485A0000 | p << 8 | decided << 1 | 1     (decided = 0: loops settling, payload NOT valid -> erasure)
//     w1  symbol seq (= ring index)
//     w2  CPE phi (int16, Q15 of pi, low half) | timing error (low 16 bits of samples Q16, high half)
//     w3  f: carrier frequency, Q32 turns per 27 MS/s sample
//   MODEL (model/hdz_rx_fx.cpp rec.bin, pre-image draft):
//     w0  magic "HDZ1" (0x315A4448); w1 seq; w2 p | flags << 8 | CPE << 16; w3 timing error Q8 samples
//   words 4..131  16QAM hard decisions of all 1024 FFT bins in bit-reversed order, H-capture layout
//               (model/hdz_vspa.cpp pack_record): per 64 bins (two DMEM lines) 8 words
//                 [op1 L0 | op1 L1 | op2 L0 | op2 L1], 2 words each, lane n -> bit n % 32 of word n / 32,
//                 lane 2c = I of cell c, lane 2c+1 = Q; op1 lanes = sign bits (b0 I, b1 Q), op2 = outer flags
//                 (b2 I, b3 Q).
// The host decides only on seq, phase and decided; the rest is reported.
//
// Host ring (IMAGE, hdz_rec.h): head (64 B) at +0 with prod written after each slot write; slot k at
// +4096 + k * 576; record q in slot q & (slots - 1). HdzRingReader below implements the reader side.
//
// Extraction: byte LUTs turn one op1 byte + one op2 byte (4 bins) into 4 nibbles (a 32-bit store), 256 lookups per
// record give all 1024 nibbles in bit-reversed order; a per-phase uint16 table then gathers the 822/823 data cells
// in SPEC cell order (K descending). Nibble convention as hdz_phy.h: bit 3 = b0 (I sign) ... bit 0 = b3 (Q outer).
//
// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
#pragma once

#include "hdz_phy.h"

#include <array>
#include <cstdint>
#include <vector>

namespace hdz {

constexpr uint32_t HDZ_REC_MAGIC = 0x315A4448u;   // MODEL header: LE bytes "HDZ1"
constexpr uint32_t HDZ_REC_MAGIC_HI = 0x485Au;     // IMAGE header: w0 >> 16
constexpr int HDZ_REC_WORDS = 132;
constexpr int HDZ_REC_BYTES = 4 * HDZ_REC_WORDS;   // 528
constexpr int HDZ_REC_HDR_WORDS = 4;
constexpr uint8_t HDZ_RF_TRACK = 0x01;            // MODEL flags (word 2 bits 8..15)

struct RecHeader {
	enum Format { BAD = 0, MODEL, IMAGE } format = BAD;
	uint32_t seq = 0;          // receiver symbol count
	int phase = 0;             // pilot phase 0..3
	bool decided = true;       // payload valid (IMAGE: w0 bit 1; MODEL: always)
	uint8_t flags = 0;         // MODEL flags
	int16_t cpe_q15 = 0;       // common phase error, Q15 of pi
	int16_t timing = 0;        // timing error: IMAGE low 16 bits of samples Q16, MODEL samples Q8
	uint32_t f_q32 = 0;        // IMAGE: carrier frequency, Q32 turns per 27 MS/s sample
};
// false if neither header variant matches
bool rec_header(const uint32_t *rec, RecHeader &h);

// Reader side of the IMAGE ring (vspa/image/include/hdz_rec.h): head at +0, slots at +4096, stride 576.
// poll() hands every complete record since the last call to cb (pointer into the ring, valid during cb) and
// returns how many. Lapping (the image overwrote slots before they were read) skips forward to the oldest slot
// that cannot be in rewrite (prod - slots + 1) and counts the skipped records in lapped; the record seqs then show the gap to HdzFrameRx.
struct HdzRingHead {           // = hdz_ring_head
	uint32_t magic, version, slot_bytes, slot_stride, slots, prod, lost, rx_ovr, sym_lost, state, cyc_sym_max, spare[5];
};
static_assert(sizeof(HdzRingHead) == 64, "hdz_ring_head is 64 B");
constexpr uint32_t HDZ_RING_MAGIC = 0x525A4448u;  // "HDZR"
constexpr uint32_t HDZ_RING_SLOT_OFF = 4096, HDZ_REC_STRIDE = 576;
class HdzRingReader {
public:
	template <class CB> size_t poll(const volatile uint8_t *base, CB &&cb);
	uint32_t next() const { return r_; }
	uint64_t lapped = 0, torn = 0, restarts = 0;   // skipped by lapping / seq mismatch or overwrite race / prod went back
	void reset(uint32_t r = 0) { r_ = r; }
private:
	uint32_t r_ = 0;
	alignas(64) uint32_t buf_[HDZ_REC_WORDS];
};

template <class CB> size_t HdzRingReader::poll(const volatile uint8_t *base, CB &&cb) {
	const volatile HdzRingHead *h = reinterpret_cast<const volatile HdzRingHead *>(base);
	if (h->magic != HDZ_RING_MAGIC || h->slots == 0 || (h->slots & (h->slots - 1))) return 0;
	const uint32_t slots = h->slots, stride = h->slot_stride ? h->slot_stride : HDZ_REC_STRIDE;
	const uint32_t prod = h->prod;
	size_t n = 0;
	if (int32_t(prod - r_) < 0) {                        // image restarted (prod went back): start over
		restarts++;
		r_ = 0;
	}
	if (int32_t(prod - r_) >= int32_t(slots)) {         // lapped: slot of prod - slots is the one being rewritten,
		lapped += prod - slots + 1 - r_;                  // the oldest safe record is prod - slots + 1
		r_ = prod - slots + 1;
	}
	while (int32_t(prod - r_) > 0) {
		const volatile uint8_t *slot = base + HDZ_RING_SLOT_OFF + size_t(r_ & (slots - 1)) * stride;
		// copy out first, then check the seq: a slot overwritten while copying shows a newer seq
		// 64-bit loads: the ring is /dev/mem device memory on the board (one bus read per load); slots are 64-B aligned
		static_assert(HDZ_REC_WORDS % 2 == 0, "record is a whole number of 64-bit words");
		uint64_t *b64 = reinterpret_cast<uint64_t *>(buf_);
		for (int i = 0; i < HDZ_REC_WORDS / 2; i++) b64[i] = reinterpret_cast<const volatile uint64_t *>(slot)[i];
		const uint32_t again = h->prod;
		if (int32_t(again - r_) >= int32_t(slots)) { torn++; lapped++; r_++; continue; }  // may be overwritten meanwhile
		if (buf_[1] != r_) torn++;   // seq mismatch: hand it on anyway, HdzFrameRx sees the seq step
		cb(static_cast<const uint32_t *>(buf_));
		r_++;
		n++;
	}
	return n;
}

class RecordUnpacker {
public:
	RecordUnpacker();
	// all 1024 nibbles in bit-reversed bin order (out[pos] = nibble of FFT bin bitrev10(pos)); payload = rec + 4
	void unpack_all(const uint32_t *payload, uint8_t *nib_br) const;
	// the data cells of pilot phase p, K descending (SPEC §2 cell order); returns their count (822/823).
	// scratch: 1024 bytes (the bit-reversed nibbles, left there for the caller)
	int data_cells(const uint32_t *payload, int p, uint8_t *nib, uint8_t *scratch) const;
	int ndata(int p) const { return int(dpos_[p & 3].size()); }
	const std::vector<uint16_t> &data_pos(int p) const { return dpos_[p & 3]; }   // cell -> bitrev position
	static int bitrev10(int i);
	static int binpos(int K) { return bitrev10(K & 1023); }   // carrier K -> bitrev position
private:
	std::array<uint32_t, 256> lut_hi_{}, lut_lo_{};   // op1 byte -> 4 x (b0 b1 0 0), op2 byte -> 4 x (0 0 b2 b3)
	std::array<std::vector<uint16_t>, 4> dpos_;
};

// 16QAM nibbles -> axis-QPSK m (SPEC §4 note), 255 = ambiguous; for the sync and info symbols
inline void nib_to_axis(const uint8_t *nib, int n, uint8_t *m) {
	for (int i = 0; i < n; i++) m[i] = axis_m_from_nibble(nib[i]);
}

}  // namespace hdz
