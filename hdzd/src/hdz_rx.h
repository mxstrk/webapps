// SPDX-License-Identifier: MPL-2.0
// hdzd: HDZ-B float reference receiver (SPEC.md §8).
//
// Everything is driven by the absolute sample index of the stream; push() may be called with
// any block size. Not thread-safe: one thread pushes, on_frame runs inside push().
//
//   ACQ     CP correlation r[n] r*[n+1024] accumulated per (n mod 1056) over acq_syms symbols
//           -> symbol start (peak of the 32-sample CP sum) + fractional CFO (its phase)
//   SEARCH  search_syms FFTs: boosted-pilot energy for integer CFO d = -8..8 x pilot phase h
//   TRACK   per symbol, stages mirrored 1:1 by the later fixed-point / VSPA code
//           (stage boundaries):
//     S1 fetch_nco      1024 samples at round(t)+24, NCO derotation
//     S2 fft            1024-point FFT
//     S3 cpil_measure   continual pilots vs their own IIR reference -> CPE phi, timing slope s
//     S4 derotate       877 active cells * exp(-j(phi + K(s + 2 pi delta/1024)))
//     S5 loops          PI loops: NCO phase/frequency, symbol time / sample clock
//     S6 chest_update   IIR per comb carrier on this phase's scattered pilots (111 states),
//                       IIR of the 24 continual-pilot references
//     S7 eq_decide      linear interpolation of H over frequency, equalise, 16QAM nibbles
//   then, on the host (A53) side of SPEC §9:
//     H1 frame_sync     correlation of the last 13 symbols' decisions with the sync cells
//     H2 info_decode    majority over the repetitions, Viterbi, CRC
//     H3 picture        descramble the nibbles of symbols 15.., emit 334 800 per frame
//
// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
#pragma once

#include "hdz_phy.h"

#include <array>
#include <functional>
#include <vector>

namespace hdz {

struct RxConfig {
	int acq_syms = 32;              // CP-correlation averaging length
	int search_syms = 8;            // integer CFO / pilot phase search length
	float chest_alpha = 0.25f;      // comb-carrier IIR, per pilot observation (every 4th symbol)
	float cref_alpha = 1.f / 16;    // continual-pilot reference IIR, per symbol
	float pll_kp = 0.5f, pll_ki = 0.05f;   // carrier loop (phase step / frequency, per symbol)
	float dll_kp = 0.5f, dll_ki = 0.05f;   // timing loop (time step / sample clock, per symbol)
	float sync_thr_search = 0.6f;   // fraction of matching sync cells, free search
	float sync_thr_track = 0.35f;   // ... at the predicted frame start
	int lost_syms = 3 * 427;        // no frame sync for this long -> re-acquire
};

struct RxFrame {
	uint64_t rx_symbol = 0;         // receiver's symbol index of frame symbol 0
	uint64_t sample_index = 0;      // absolute sample index of its CP start
	bool info_ok = false;
	InfoBlock info;
	float sync_score = 0;           // fraction of matching sync cells
	float mer_db = 0;               // decision-directed, picture cells
	std::vector<uint8_t> nibbles;   // PIC_NIBBLES, descrambled
};

struct RxStats {
	bool sym_lock = false;          // TRACK state
	bool frame_lock = false;        // last expected frame sync found
	int pilot_phase = -1;           // phase of the last symbol
	float mer_db = 0;               // of the last frame
	float cpe_rad = 0;              // last measured common phase error (before correction)
	float timing_err = 0;           // last measured timing error (samples)
	double cfo_hz = 0;              // NCO frequency
	double sfo_ppm = 0;             // sample clock estimate
	int int_cfo = 0;                // carriers, found by SEARCH
	uint64_t frames_ok = 0, frames_bad = 0, sync_miss = 0, acquisitions = 0, symbols = 0;
};

// Host side (A53) of SPEC §9, shared by the float reference (Rx) and the VSPA-numerics model
// (model/hdz_rx_fx): H1 frame sync, H2 info decode, H3 descramble + emit.
class FrameLayer {
public:
	explicit FrameLayer(const RxConfig &cfg, RxStats &st);
	void reset();                                       // forget framing (new TRACK start)
	// one decided symbol: rsym = receiver symbol count, p = pilot phase, nib = 16QAM nibbles of the
	// nd data cells (K-descending), tsym = absolute index of its CP start, esig/eerr = MER sums
	void push(uint64_t rsym, int p, const uint8_t *nib, int nd, uint64_t tsym, double esig, double eerr);
	uint64_t last_sync_sym = 0;                         // rx symbol of the last frame sync (lock watchdog)
	std::function<void(const RxFrame &)> on_frame;
private:
	const RxConfig &cfg_;
	RxStats &st_;
	struct RingSym { std::vector<uint8_t> m; int p = 0; uint64_t t = 0; bool ok = false; };
	std::array<RingSym, SYNC_SYMS> ring_;
	bool fr_active_ = false;                  // a frame is being filled
	bool framed_ = false;                     // we know where the next frame should start
	uint64_t fr_start_ = 0;                   // rx symbol of frame symbol 0 (current / last)
	int fr_L_ = 0;                            // L of the current frame (0 = unknown)
	int fr_miss_ = 0;
	std::vector<float> votes_;
	int info_ctr_ = 0;
	size_t pcell_ = 0;
	double mer_sig_ = 0, mer_err_ = 0;
	RxFrame fr_;
	float sync_score(uint64_t s) const;
	void frame_start(uint64_t s, float score, uint64_t rsym);
	void frame_emit();
};

// Common interface of the receivers (float reference Rx, fixed-point model RxFx)
class RxBase {
public:
	virtual ~RxBase() = default;
	virtual void push(const int16_t *iq, size_t n) = 0;   // n complex samples, I,Q interleaved
	virtual void push(const cf *x, size_t n) = 0;
	virtual const RxStats &stats() const = 0;
	virtual double input_fs() const { return FS; }      // sample rate push() expects
	std::function<void(const RxFrame &)> on_frame;
};

class Rx : public RxBase {
public:
	explicit Rx(const RxConfig &cfg = RxConfig());
	void push(const int16_t *iq, size_t n) override;
	void push(const cf *x, size_t n) override;
	void reset();
	const RxStats &stats() const override { return st_; }

protected:                                    // model/hdz_rx_fx (VSPA-numerics TRACK) derives from Rx
	enum State { ACQ, SEARCH, TRACK };
	RxConfig cfg_;
	RxStats st_;
	Fft fft_;
	State state_ = ACQ;

	// input buffer: buf_[i] is the sample at absolute index base_ + i
	std::vector<cf> buf_;
	uint64_t base_ = 0;

	// ACQ: 1056 complex accumulators (8.4 KB)
	std::vector<std::complex<double>> acc_;
	uint64_t acq_start_ = 0, acq_pos_ = 0;

	// NCO: phase(n) = nco_ph_ + w_ * (n - nco_n_)
	double w_ = 0, nco_ph_ = 0;
	uint64_t nco_n_ = 0;
	// symbol timing: t_ = estimated absolute CP start of the next symbol, eps_ = sample clock
	double t_ = 0, eps_ = 0;
	uint64_t rsym_ = 0;                       // receiver symbol count since acquisition
	int ph0_ = 0;                             // pilot phase of rsym_ = 0

	// SEARCH: 17 x 4 energies
	std::array<std::array<double, 4>, 17> srch_{};

	// TRACK state (VSPA-sized): 111 + 24 complex, 112 flags
	std::vector<cf> H_;                       // per comb carrier (index into layout().comb)
	std::vector<uint8_t> Hok_;
	int Hn_ok_ = 0;
	std::array<cf, NCPIL> R_{};               // continual-pilot references
	bool R_ok_ = false;

	// per-phase precomputed tables
	struct PhaseTab {
		std::vector<int> spil_comb;           // comb index of each scattered pilot
		std::vector<int> d_K;                 // data cell carriers, K-descending
		std::vector<int> d_a;                 // left comb index
		std::vector<float> d_f;               // weight of the right one
	};
	std::array<PhaseTab, 4> pt_;

	// working buffers
	std::vector<cf> win_, Y_, Yd_;            // Yd_[K + 444]: derotated active cells
	uint8_t nib_[MAX_DATA];

	FrameLayer fl_;

	void run();
	bool acq_step();
	void enter_acq();
	virtual bool have_window() const;
	void fetch_nco(uint64_t w);               // S1
	void nco_retune(double w_new, uint64_t at);
	void search_symbol();
	virtual void track_symbol();
	void compact();
};

}  // namespace hdz
