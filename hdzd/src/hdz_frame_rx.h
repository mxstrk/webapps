// SPDX-License-Identifier: MPL-2.0
// hdzd: record-driven HDZ-B frame receiver, the A53 half of SPEC §9 (no IQ).
//
//   528-B record (hdz_records.h) -> header check, seq-gap handling -> cell extraction (822/823 nibbles, K desc.)
//   -> H1 frame sync on the last 13 symbols -> H2 info (repetition vote, Viterbi, CRC, L) -> H3 descramble
//   -> 334 800 picture nibbles -> hdz_pic_decode (concealment from the previous frame) -> on_frame.
//
// H1-H3 follow FrameLayer (src/hdz_rx.cpp) decision for decision, so on a gap-free record stream the frames
// (count, sync score, info, nibbles) equal the ones the fx model's own FrameLayer emits (tools/hdz_rec_test checks
// that). Additions for a real ring:
//   - record seq gaps up to max_gap: every missing symbol is an ERASURE (phase continued from the last record):
//     it counts as no match for frame sync, gives no info votes, and its picture cells mark their units bad
//     (concealed from the previous frame); the frame is reported damaged (erased_syms > 0, good() == false);
//   - larger gaps, seq going backwards or a pilot phase that does not follow the seq: resync (framing forgotten);
//   - records with a bad magic are dropped and counted.
// The VSPA's hard decisions carry no soft information, so the quality figure is info_cell_err: the axis-QPSK cells
// of info symbols 13/14 that differ from the re-encoded info block (when its CRC passed), a cell error rate on
// ~1645 known cells per frame.
//
// Not thread-safe: one thread pushes; on_frame runs inside push().
// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
#pragma once

#include "hdz_phy.h"
#include "hdz_pic.h"
#include "hdz_records.h"

#include <array>
#include <cstdint>
#include <functional>
#include <vector>

namespace hdz {

struct HdzFrameRxConfig {
	float sync_thr_search = 0.6f;   // as RxConfig (SPEC §8.6)
	float sync_thr_track = 0.35f;
	uint32_t max_gap = 427;         // seq step up to this: erase the missing symbols; larger: resync
	bool decode = true;             // decode the picture of every emitted frame
	bool fast_decode = true;        // hdz_pic_decode_fast (bit-exact, NEON-shaped) instead of hdz_pic_decode
	bool timing = true;             // accumulate per-stage wall time (stats)
};

struct HdzFrameResult {
	uint64_t index = 0;             // emitted frames so far (0-based)
	uint32_t seq0 = 0;              // record seq of frame symbol 0
	float sync_score = 0;
	bool info_ok = false;
	InfoBlock info;
	int erased_syms = 0;            // missing records inside this frame (sync, info or picture)
	int bad_units = 0;              // units flagged bad (concealed)
	int info_cells = 0, info_cell_err = 0;   // info_ok only: known cells checked / wrong
	bool good() const { return info_ok && erased_syms == 0; }
};

struct HdzFrameRxStats {
	uint64_t records = 0;           // accepted records (magic ok)
	uint64_t bad_magic = 0;
	uint64_t undecided = 0;         // IMAGE records with decided = 0 (taken as erasures, not counted as lost)
	uint64_t seq_gaps = 0, records_lost = 0;   // gap events / records missing in them (erased)
	uint64_t resyncs = 0, phase_errors = 0;
	uint64_t frames = 0, frames_ok = 0, frames_bad = 0;   // emitted; ok = good(); bad = info fail or erasures
	uint64_t frames_damaged = 0;    // emitted with erasures
	uint64_t frames_incomplete = 0; // a new sync arrived before the picture was complete (as FrameLayer: not emitted)
	uint64_t sync_miss = 0;
	bool frame_lock = false;
	double t_extract = 0, t_frame = 0, t_decode = 0;   // seconds (cfg.timing)
};

// hdz_pic_decode (src/hdz_pic.cpp) with the same contract and bit-exact output, shaped for 4 x int32 SIMD (NEON on
// the A53) and skipping all-zero coefficient rows. Checked against hdz_pic_decode by tools/hdz_rec_test.
void hdz_pic_decode_fast(const uint8_t *nibbles, const uint8_t *unit_bad, hdz_frame &out);

class HdzFrameRx {
public:
	explicit HdzFrameRx(const HdzFrameRxConfig &cfg = HdzFrameRxConfig());
	// one 528-byte record (132 LE words). false: rejected (bad magic)
	bool push(const uint32_t *rec);
	void reset();                                        // forget framing and the seq history
	void set_decode(bool on) { cfg_.decode = on; }      // picture decode of the NEXT emitted frame(s) on/off
	const HdzFrameRxStats &stats() const { return st_; }
	// valid inside on_frame (and until the next frame): descrambled picture nibbles, decoded picture, unit flags
	const std::vector<uint8_t> &nibbles() const { return pic_nib_; }
	const hdz_frame &picture() const { return pic_; }
	const std::vector<uint8_t> &unit_bad() const { return unit_bad_; }
	const RecordUnpacker &unpacker() const { return up_; }
	const RecHeader &last_header() const { return last_hdr_; }   // CPE, timing, f of the last record
	std::function<void(const HdzFrameResult &)> on_frame;

private:
	HdzFrameRxConfig cfg_;
	HdzFrameRxStats st_;
	RecHeader last_hdr_;
	RecordUnpacker up_;
	alignas(64) uint8_t scratch_[N];

	bool have_last_ = false;
	uint32_t last_seq_ = 0;
	int last_p_ = 0;
	uint64_t r_ = 0;                          // internal symbol count of the next symbol

	// the last 13 symbols' data-cell nibbles (axis-QPSK m derived on use; erasure = all 0 = m 255)
	struct RingSym { std::vector<uint8_t> nib; int p = 0; int nd = 0; uint32_t seq = 0; bool ok = false, erased = false; };
	std::array<RingSym, SYNC_SYMS> ring_;
	bool fr_active_ = false, framed_ = false;
	uint64_t fr_start_ = 0;
	int fr_L_ = 0, fr_miss_ = 0;
	std::vector<float> votes_;
	int info_ctr_ = 0;
	size_t pcell_ = 0;
	HdzFrameResult fr_;
	std::vector<uint8_t> pic_nib_, unit_bad_;
	hdz_frame pic_;
	double excl_ = 0;                         // decode + callback time inside the current symbol()

	void resync();
	void symbol(uint64_t r, int p, uint32_t seq, const uint8_t *nib);   // nib == nullptr: erasure
	float sync_score(uint64_t s) const;
	void frame_start(uint64_t s, float score);
	void info_check();
	void frame_emit();
};

}  // namespace hdz
