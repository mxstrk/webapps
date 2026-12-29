// SPDX-License-Identifier: MPL-2.0
// hdzd/model: RxFx, the receiver with the VSPA numerics of the TRACK state.
//
// ACQ and SEARCH are the float reference (Rx), run on the same Q15 sample stream. TRACK is replaced by the VSPA
// chain as implemented on the VSPA (vspa/kernels/chain):
//   [54 MS/s cs16 -> decimator_2x_x32hf, AGC gain folded into the hb54 taps] -> mixerc (PhaseIn = w, FreqIn = f)
//   -> FFT 1024 sc128, bit-reversed -> pilot gather, CPE (atan2 Q15 of pi), integer slope (VCPU)
//   -> integer PI loops (t Q32.32, f and common phase D in Q32) -> ramp e^{-j(D + phi + bK)} = Q[m'] c_r
//   -> H/R IIR float32 (r_smad) -> comb H half_fixed x Q[m'] (cmad) -> interpolation, complex weights w c_r
//   -> rcpv (1/h, single) -> z = 0.5 y g (half_fixed) -> 16QAM sign capture, T = 10362 -> 528-byte record
//   -> host cell extraction -> FrameLayer.
//
// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
#pragma once

#include "hdz_rx.h"
#include "hdz_vspa.h"

#include <cstdio>
#include <memory>
#include <string>

namespace hdz {

struct RxFxConfig {
	double in_fs = FS;             // 27e6 (Q15 = cs16 / 32768 straight) or 54e6 (vendor decimator + AGC)
	float agc_target = 8192.f;     // decimator output RMS, LSB (54 MS/s path only): -12 dBFS
	std::string dump_dir;          // --dump-vectors: per-symbol vectors of the first dump_syms full symbols
	int dump_syms = 16;
	// Absolute timing anchor (as hdz_chain.c with HDZ_ANCHOR; off by default, the chain gate dumps with --anchor).
	// The loop measures timing against R only; a step of t moves R and H along and stays. The phase slope of the comb
	// H is that offset (channel delay - t): a small part of it is added to the measured slope, which walks t back.
	bool anchor = false;
	int anchor_shift = 4;          // bias = slope(H) >> shift; t follows with ~2^shift / cref_alpha symbols
	int anchor_max = 1 << 18;      // bias limit, Q32 turns per carrier (2^22 = 1 sample): 1/16 sample
};

class RxFx : public Rx {
public:
	RxFx(const RxConfig &cfg, const RxFxConfig &fx);
	~RxFx() override;
	void push(const int16_t *iq, size_t n) override;    // at fx.in_fs
	void push(const cf *x, size_t n) override;          // LSB scale, at fx.in_fs
	double input_fs() const override { return fx_.in_fs; }
	float agc_gain() const { return G_; }

	static constexpr int T_Q15 = 20724;                 // round(2/sqrt(10) * 32768), z = y/h (no 0.5)
	static constexpr int64_t KIN = 203360;              // round(ki 2^32 / NSYM), ki = 0.05, both loops

private:
	RxFxConfig fx_;
	// 54 MS/s front end
	std::unique_ptr<vspa::Decim2> dec_;
	float G_ = 1.f;                // AGC gain in the taps
	std::vector<vspa::cq> in54_;   // raw Q15 54 MS/s input for the dump, in54_[i] = sample in54_base_ + i
	uint64_t in54_base_ = 0;
	std::vector<vspa::cq> o27_;
	void feed(const vspa::cq *x, size_t n);              // Q15 at in_fs -> buf_ (27 MS/s)
	void set_taps();

	// TRACK loop state, integer (VCPU)
	int64_t tq_ = 0;               // CP start of the next symbol, samples Q32.32
	int64_t fq_ = 0;               // NCO frequency, cycles/sample Q32 (= mixer FreqIn)
	uint32_t dq_ = 0;              // common phase D, turns Q32: NCO phase at sample n = D + f n
	int64_t epsq_ = 0;             // sample clock offset, Q32
	int32_t anch_ = 0;             // anchor bias on the slope, Q32 turns per carrier
	int64_t rk_ = 0;               // round(2^40 / sum K_i^2), slope reciprocal
	// tables
	std::array<int, 128> pos_m_{};         // bitrev7 position -> signed m' (K = 8m' + r)
	std::array<int, 112> comb_pos_{};      // layout().comb index -> bitrev7 position
	std::array<std::vector<int>, 4> dpos_; // data cells (K-descending) -> bitrev10 position
	std::array<float, 16> wts_{};          // per natural r: wa, wb (real)
	std::vector<vspa::cq> b_, Yb_, hi_, ginv_, z_;
	std::vector<uint8_t> nibbr_;
	uint32_t rec_[132];                    // 16 B header + 128 words
	int dumped_ = 0;
	FILE *df_[18] = {};
	void track_symbol() override;
	bool have_window() const override;
};

}  // namespace hdz
