// SPDX-License-Identifier: MPL-2.0
// hdzd/model: AcqFx, fixed-point acquisition (see hdz_acq_fx.h).
// Stage tags: [AU] vector kernel on the VSPA, [VCPU] scalar per-step work.
// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
#include "hdz_acq_fx.h"
#include "hdz_resample.h"
#include "hdz_rx_fx.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <cstdio>
#include <cstdlib>

namespace hdz {

using namespace vspa;
namespace {
const int LT5[32] = {1, 2, 3, 5, 6, 7, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18,
                     19, 20, 21, 22, 23, 24, 25, 25, 26, 27, 28, 29, 29, 30, 31, 32};   // round(32 log2(1 + (i+.5)/32))
const uint32_t MT[16] = {0x3f800000u, 0x3f85aac3u, 0x3f8b95c2u, 0x3f91c3d3u, 0x3f9837f0u, 0x3f9ef532u,
                         0x3fa5fed7u, 0x3fad583fu, 0x3fb504f3u, 0x3fbd08a4u, 0x3fc5672au, 0x3fce248cu,
                         0x3fd744fdu, 0x3fe0ccdfu, 0x3feac0c7u, 0x3ff5257du};               // float32(2^(i/16))
inline uint32_t fbits(float f) { uint32_t u; std::memcpy(&u, &f, 4); return u; }
inline float bitsf(uint32_t u) { float f; std::memcpy(&f, &u, 4); return f; }
inline int bitrev3(int r) { return (r & 1) << 2 | (r & 2) | (r >> 2 & 1); }
inline int bitrev2(int r) { return (r & 1) << 1 | (r >> 1 & 1); }
inline int32_t asr2(int32_t v) { return v >= 0 ? v >> 2 : -((-v + 3) >> 2); }   // floor(v / 4)
}  // namespace

AcqFx::AcqFx(int search_syms, bool agc, int cpacc_syms) : S_(search_syms), NA_(cpacc_syms), agc_(agc) {
	ring_.assign(RING_LINES * 32, cq(0.f, 0.f));
	A_.assign(A_LINES * 32, cq(0.f, 0.f));
	B1_.assign(1056, cq(0.f, 0.f));
	B2_.assign(1024, cq(0.f, 0.f));
	E_.assign(512, cq(0.f, 0.f));
	init(0, 0);
}

float AcqFx::gain(int32_t k) {
	// [VCPU] mantissa from the 16-entry table, exponent by integer add (exact)
	const int32_t e = k >= 0 ? k >> 4 : -((-k + 15) >> 4);
	return bitsf(MT[k & 15] + uint32_t(e << 23));
}

std::vector<float> AcqFx::taps(int32_t k) {
	// [VCPU] 32 soft-float multiplies (IEEE round to nearest), only when k changes
	const float g = gain(k);
	std::vector<float> t(32);
	const std::vector<float> &h = hb54_taps();
	for (int i = 0; i < 32; i++) {
		volatile float v = g * h[size_t(i)];
		t[size_t(i)] = v;
	}
	return t;
}

void AcqFx::set_gain(int32_t k) {
	k_ = k;
	taps_ = taps(k);
}

void AcqFx::init(uint64_t n27, int32_t k) {
	a_ = n27 & ~uint64_t(15);
	ph_ = AGC;
	sub_ = 0;
	nstep_ = 0;
	nagc_ = nacc_ = ns_ = 0;
	blk_ = 0;
	set_gain(k);
	std::fill(A_.begin(), A_.end(), cq(0.f, 0.f));
	std::fill(E_.begin(), E_.end(), cq(0.f, 0.f));
	for (auto &r : Tacc_) r.fill(0);
}

uint64_t AcqFx::need() const {
	// last 27 MS/s output the step reads. EVAL and DECIDE read nothing: EVAL keeps the last CPACC step's need (it runs
	// in the next call), DECIDE waits for one more symbol period (ns_ = S_)
	const uint64_t last = ph_ >= SEARCH ? w0_ + uint64_t(NSYM) * uint64_t(ns_) + 1023 : ph_ == EVAL ? a_ - 1 : a_ + 1055;
	return agc_ ? 2 * last + 1 : last + 1;
}

void AcqFx::decim(const std::vector<float> &t, const std::function<cq(uint64_t)> &x54, uint64_t a, int nl, cq *out) {
	// [AU] vendor decimator_2x_x32hf, bit-exact model Decim2: output m uses x54[2m-31 .. 2m]. A fresh Decim2 fed from
	// 2a - 32 (its zero history only reaches the 16 dropped outputs).
	Decim2 d(hb54_taps());
	d.set_taps(t);
	const size_t n = size_t(nl) * 64 + 32;
	std::vector<cq> in(n), o;
	for (size_t i = 0; i < n; i++) {
		const int64_t ix = int64_t(2 * a) - 32 + int64_t(i);
		in[i] = ix < 0 ? cq(0.f, 0.f) : x54(uint64_t(ix));
	}
	d.process(in.data(), n, o);
	std::copy(o.begin() + 16, o.begin() + 16 + nl * 32, out);
}

cq AcqFx::dot_line(const cq *x, const cq *y, int nlines) {
	// [AU] dot_prod_line_x32chf_csp_asm: 16 single accumulators (lane l: samples l, 16+l of every line, cmac
	// S0conj), then the 16 lanes summed in order (S0word x S1cplx1, cmac)
	cq acc[16];
	for (int l = 0; l < 16; l++) acc[l] = cq(0.f, 0.f);
	for (int L = 0; L < nlines; L++)
		for (int h = 0; h < 2; h++)
			for (int l = 0; l < 16; l++) {
				const int i = 32 * L + 16 * h + l;
				acc[l] = smad(std::conj(x[i]), y[i], acc[l]);
			}
	cq s(0.f, 0.f);
	for (int l = 0; l < 16; l++) s = smad(acc[l], cq(1.f, 0.f), s);
	return s;
}

int32_t AcqFx::agc_dk(uint32_t u) {
	// [VCPU] 32 log2(p) from the float bits (exponent + 5-bit mantissa table), amplitude step = half the power step
	const int32_t e = int32_t((u >> 23) & 0xFFu);
	if ((u >> 31) || e == 0) return 32;
	const int32_t L5 = 32 * (e - 127) + LT5[(u >> 18) & 31];
	return asr2(TGT5 - L5 + 2);                       // round(8 log2(p_tgt / p)): 1/16 octaves of amplitude
}

int32_t AcqFx::f2i15(uint32_t u) {
	const int32_t e = int32_t((u >> 23) & 0xFFu);
	if ((u >> 31) || e == 0) return 0;
	const uint32_t m = (u & 0x7FFFFFu) | 0x800000u;
	const int32_t sh = e - 135;
	if (sh > 6) return 1 << 30;
	if (sh >= 0) return int32_t(m << sh);
	if (sh <= -24) return 0;
	return int32_t(m >> -sh);
}

void AcqFx::cp_update(const cq *prev, const cq *cur, cq *A, int nlines) {
	// [AU] P = conj(x[n]) x[n+1024] (cmad, half_fixed), A = A + P/4 (rmad 1.0 x A, rmac 1/4 x P, half_fixed)
	for (int i = 0; i < 32 * nlines; i++) {
		const cq P = q15(smad(std::conj(prev[i]), cur[i], cq(0.f, 0.f)));
		A[i] = q15(rmad(1.f / 4, P, rmad(1.f, A[i], cq(0.f, 0.f))));
	}
}

void AcqFx::cp_eval(cq *A, cq *metric) {
	// [AU] sliding sum over 32 by 5 in-place doubling passes (line l reads l and l+1, line 33 = copy of line 0),
	// weights 1/2: M = mean_32(A); metric = Re q15(smad(conj M, M, 0))
	const float wt[5] = {0.5f, 0.5f, 0.5f, 0.5f, 0.5f};
	std::copy(A, A + 32, A + 1056);
	for (int ps = 0; ps < 5; ps++) {
		const int k = 1 << ps;
		for (int t = 0; t < 1056; t++) A[t] = q15(rmad(wt[ps], A[t + k], rmad(wt[ps], A[t], cq(0.f, 0.f))));
		std::copy(A, A + 32, A + 1056);
	}
	for (int t = 0; t < 1056; t++) metric[t] = q15(smad(std::conj(A[t]), A[t], cq(0.f, 0.f)));
}

int AcqFx::argmax_xtrm(const cq *metric, int nlines) {
	// [AU] extrema engine (unsigned max over the real halfwords, SM16 magnitude: -0 = 0) on one half line (16
	// candidates) at a time; inside a half line a tie goes to the smallest index, across half lines a later one wins
	// only on a strictly larger value (VCPU) -> the first maximum. ISS probe kernels/acq/probe/hdz_xtrm_probe3.c: only
	// n = 32 is exact (n = 64 skips the first half line, n = 512 skips the last half line and reports t + 16).
	int best = 0;
	float bv = -1.f;
	for (int t = 0; t < 32 * nlines; t++) {
		const float v = std::fabs(metric[t].real());
		if (v > bv) { bv = v; best = t; }
	}
	return best;
}

void AcqFx::energy(const cq *Y, cq *E) {
	// [AU] hdz_acq_energy, per packed line j (16 lines; the image has no room for 32 energy lines):
	//   V = q15(conj(Y_hi) Y_hi)                        Y_hi = Y line j + 16 (cmad, hfx)
	//   E = q15(conj(Y_lo) Y_lo + conj(J) V + E)          Y_lo = Y line j, J = (0, -32767/32768), conj(J) V = j 0.99997 V
	// -> E.re += |Y_lo|^2, E.im += 0.99997 |Y_hi|^2 (exact as long as |Y_hi|^2 < 0.5, i.e. always for the FFT/128 output)
	const cq J(0.f, -32767.f / 32768.f);
	for (int j = 0; j < 16; j++)
		for (int c = 0; c < 32; c++) {
			const cq lo = Y[32 * j + c], hi = Y[32 * (j + 16) + c];
			const cq V = q15(smad(std::conj(hi), hi, cq(0.f, 0.f)));
			cq &e = E[32 * j + c];
			e = q15(smad(std::conj(J), V, smad(std::conj(lo), lo, e)));
		}
}

int32_t AcqFx::e_bin(const cq *E, uint32_t p) {
	const uint32_t w = word(E[32 * ((p >> 5) & 15) + (p & 31)]);
	return int32_t((p >> 9) ? (w >> 16) & 0x7FFF : w & 0x7FFF);
}

bool AcqFx::step(const std::function<cq(uint64_t)> &x54, AcqOut &out, AcqTrace *tr) {
	nstep_++;
	auto get27 = [&](uint64_t a, int nl, cq *o) {
		if (agc_) decim(taps_, x54, a, nl, o);
		else
			for (int i = 0; i < 32 * nl; i++) o[i] = x54(a + uint64_t(i));
	};
	auto words = [](const cq *v, int n) {
		std::vector<uint32_t> w(static_cast<size_t>(n));
		for (int i = 0; i < n; i++) w[size_t(i)] = word(v[i]);
		return w;
	};
	if (tr) {
		*tr = AcqTrace();
		tr->phase = ph_;
	}
	auto slot = [&](uint32_t b, int L) { return ring_.data() + 32 * ((33u * b + uint32_t(L)) % RING_LINES); };
	if (ph_ == AGC) {
		// [AU] decimate the block (33 lines, one call), power; [VCPU] gain step
		cq blk[1056];
		get27(a_, 33, blk);
		if (tr) tr->dec = words(blk, 1056);
		a_ += NSYM;
		bool settled = true;
		if (agc_) {
			const cq p = dot_line(blk, blk, 33);                    // [AU] sum |x|^2
			const int32_t dk = agc_dk(fbits(p.real()));             // [VCPU]
			if (tr) tr->p_bits = fbits(p.real());
			if (dk >= 2 || dk <= -2) {
				const int32_t nk = std::clamp(k_ + std::clamp(dk, -32, 32), int32_t(KMIN), int32_t(KMAX));
				if (nk != k_) {
					set_gain(nk);                                    // [VCPU] taps
					settled = false;
				}
			}
			if (++nagc_ >= AGC_MAX) settled = true;
		}
		if (tr) tr->k = k_;
		if (settled) {
			// this block is the first "prev": lines 1..32 into ring slots 1..32 (block 0); A = 0
			for (int L = 1; L < 33; L++) std::copy(blk + 32 * L, blk + 32 * L + 32, slot(0, L));
			std::fill(A_.begin(), A_.end(), cq(0.f, 0.f));
			ph_ = CPACC;
			blk_ = 1;
		}
		return false;
	}
	if (ph_ == CPACC) {
		// 11 chunks of 3 lines into the 36-line ring; after each chunk the CP products of its lines with the previous
		// block's lines l + 1 (alive: chunk c overwrites the previous block's lines 3c - 3 .. 3c - 1)
		cq blk[1056];
		get27(a_, 33, blk);
		if (tr) tr->dec = words(blk, 1056);
		for (int c = 0; c < 11; c++) {
			std::copy(blk + 96 * c, blk + 96 * (c + 1), slot(blk_, 3 * c));
			for (int l = 3 * c; l < std::min(32, 3 * c + 3); l++) cp_update(slot(blk_ - 1, l + 1), slot(blk_, l), A_.data() + 32 * (l + 1), 1);
		}
		cp_update(slot(blk_, 0), slot(blk_, 32), A_.data(), 1);
		if (tr) tr->A = words(A_.data(), 1056);
		a_ += NSYM;
		blk_++;
		if (tr) tr->k = k_;
		if (++nacc_ >= NA_) ph_ = EVAL;
		return false;
	}
	if (ph_ == EVAL) {
		// its own call (no ring access): passes, metric, argmax, angle
		if (tr) tr->A = words(A_.data(), 1056);
		cq metric[1056];
		cp_eval(A_.data(), metric);
		tpk_ = argmax_xtrm(metric, 33);                                   // [AU] xtrm
		phq_ = atan2_q15(A_[size_t(tpk_)]);                               // [AU] vendor atan2
		ffrac_ = uint32_t(phq_) << 6;                                     // phi/(2 pi 1024) cycles/sample, Q32
		if (tr) {
			tr->M = words(A_.data(), 1056);
			tr->metric = words(metric, 1056);
			tr->k = k_;
		}
		T0_ = a_ + uint64_t(tpk_);
		w0_ = (T0_ + FFT_OFFSET) & ~uint64_t(15);
		ph_ = SEARCH;
		ns_ = 0;
		std::fill(E_.begin(), E_.end(), cq(0.f, 0.f));
		for (auto &r : Tacc_) r.fill(0);
		return false;
	}
	if (ph_ == SEARCH) {
		const uint64_t w = w0_ + uint64_t(NSYM) * uint64_t(ns_);
		get27(w, 32, B1_.data());
		if (tr) tr->dec = words(B1_.data(), 1024);
		mixer(B1_.data(), B2_.data(), 1024, uint32_t(w), int32_t(ffrac_));          // [AU] mixerc_asm
		fft_sc128_br(B2_.data(), B1_.data());                                        // [AU] FFT sc128, bitrev
		energy(B1_.data(), E_.data());                                               // [AU] packed
		uint32_t lsum[32];
		for (int L = 0; L < 32; L++) {
			const cq s = dot_line(B1_.data() + 32 * L, B1_.data() + 32 * L, 1);   // [AU] dot_prod_line
			lsum[L] = fbits(s.real());
			const int a = L >> 2, j = (bitrev2(L & 3) - ns_) & 3;                    // [VCPU]
			Tacc_[size_t(a)][size_t(j)] += f2i15(lsum[L]);
		}
		if (tr) {
			tr->mix = words(B2_.data(), 1024);
			tr->Y = words(B1_.data(), 1024);
			tr->E = words(E_.data(), 512);
			tr->lsum.assign(lsum, lsum + 32);
			tr->T = Tacc_;
		}
		if (++ns_ >= S_) {
			ph_ = DECIDE;
			sub_ = 0;
			C_.fill(0);
		}
		return false;
	}
	if (ph_ != DECIDE) return false;
	// DECIDE in two calls (12 continual pilots each, 17 x 12 VCPU loads), then 68 scores, first maximum
	const Layout &Ly = layout();
	for (int i = 12 * sub_; i < 12 * sub_ + 12; i++)
		for (int d = -8; d <= 8; d++) C_[size_t(d + 8)] += e_bin(E_.data(), uint32_t(bitrev10((Ly.cpil[size_t(i)] + d) & 1023)));
	if (tr) tr->C = C_;
	if (sub_++ == 0) return false;
	int bd = 0, bh = 0;
	int64_t be = -1;
	for (int d = -8; d <= 8; d++) {
		const int r = (4 + d) & 7, q = (4 + d) >= 0 ? (4 + d) >> 3 : -1;
		for (int h = 0; h < 4; h++) {
			const int64_t s = int64_t(C_[size_t(d + 8)]) + Tacc_[size_t(bitrev3(r))][size_t((h + q) & 3)];
			if (s > be) { be = s; bd = d; bh = h; }
		}
	}
	const uint64_t Th = T0_ + uint64_t(NSYM) * uint64_t(S_ + 1);         // the symbol after the DECIDE period
	out.t_int = uint32_t(Th);
	out.t_frac = 0;
	out.f = ffrac_ + (uint32_t(bd) << 22);
	out.p0 = uint32_t(bh + S_ + 1) & 3u;
	out.gain_k = k_;
	out.d = bd;
	out.h = bh;
	out.tpk = tpk_;
	out.phi_q15 = phq_;
	ph_ = DONE;                                                                  // done (init() to restart)
	return true;
}

// =============================================================================================================
// RxAcqFx: AcqFx in front of a TRACK receiver

namespace {
template <class B>
struct Inner : B {
	using B::B;
	bool in_acq() const { return this->state_ == B::ACQ; }
	uint64_t buf_end() const { return this->base_ + this->buf_.size(); }
	void enter(uint64_t base, const AcqOut &o) {
		this->buf_.clear();
		this->base_ = base;
		this->t_ = double(o.t_int) + double(o.t_frac) / 4294967296.0;
		this->eps_ = 0;
		this->w_ = double(int32_t(o.f)) / 4294967296.0 * 2 * M_PI;
		this->nco_ph_ = 0;                        // NCO phase f n: the VSPA chain's dlt = 0
		this->nco_n_ = 0;
		this->rsym_ = 0;
		this->ph0_ = int(o.p0);
		std::fill(this->Hok_.begin(), this->Hok_.end(), 0);
		this->Hn_ok_ = 0;
		this->R_ok_ = false;
		this->fl_.reset();
		this->fl_.last_sync_sym = 0;
		this->st_.sym_lock = true;
		this->st_.frame_lock = false;
		this->st_.int_cfo = o.d;
		this->state_ = B::TRACK;
	}
};
using InnerRx = Inner<Rx>;
using InnerFx = Inner<RxFx>;
}  // namespace

struct RxAcqFx::Impl {
	bool fx;
	bool d2;                                  // 54 MS/s input
	std::shared_ptr<AcqStats> st;
	std::unique_ptr<InnerRx> rx;
	std::unique_ptr<InnerFx> rf;
	AcqFx acq;
	std::vector<cq> xb;                       // input (Q15) at in_fs, xb[i] = sample xb0 + i
	uint64_t xb0 = 0;
	bool tracking = false;
	std::unique_ptr<Decim2> dec;              // TRACK feed (frozen taps)
	uint64_t feed54 = 0;                      // next 54 (or 27) MS/s input index to feed
	std::vector<cq> o27;
	std::vector<cf> o27f;
	bool lock_seen = false;
	uint64_t host_n54 = 0, host_lat27 = 0;    // host_assist: dump length (54 MS/s), latency (27 MS/s); 0 = off
	uint64_t host_s0 = 0;                     // start of the current dump (54 MS/s index)
	bool host_pending = false;                // a handover waits for its TRACK start
	AcqOut host_out;
	Impl(const RxConfig &cfg, bool fx_, double in_fs, std::shared_ptr<AcqStats> s)
	    : fx(fx_), d2(in_fs > 40e6), st(std::move(s)), acq(cfg.search_syms, in_fs > 40e6) {
		if (fx) {
			RxFxConfig fc;
			fc.in_fs = FS;
			rf.reset(new InnerFx(cfg, fc));
		} else
			rx.reset(new InnerRx(cfg));
	}
	RxBase &inner() { return fx ? static_cast<RxBase &>(*rf) : static_cast<RxBase &>(*rx); }
	bool inner_acq() const { return fx ? rf->in_acq() : rx->in_acq(); }
};

RxAcqFx::RxAcqFx(const RxConfig &cfg, bool fx_track, double in_fs, std::shared_ptr<AcqStats> st)
    : m_(new Impl(cfg, fx_track, in_fs, std::move(st))), in_fs_(in_fs > 40e6 ? 54e6 : FS) {
	m_->inner().on_frame = [this](const RxFrame &f) {
		if (f.info_ok && !m_->lock_seen && m_->st) {
			m_->lock_seen = true;
			m_->st->t_first_lock = double(f.sample_index + uint64_t(426) * NSYM) / FS;
		}
		if (on_frame) on_frame(f);
	};
}
RxAcqFx::~RxAcqFx() = default;

const RxStats &RxAcqFx::stats() const { return m_->fx ? m_->rf->stats() : m_->rx->stats(); }

void RxAcqFx::push(const int16_t *iq, size_t n) {
	std::vector<cq> x(n);
	for (size_t i = 0; i < n; i++) x[i] = cq(float(iq[2 * i]) / 32768.f, float(iq[2 * i + 1]) / 32768.f);
	feed(x.data(), n);
}

void RxAcqFx::push(const cf *xi, size_t n) {
	std::vector<cq> x(n);
	for (size_t i = 0; i < n; i++) x[i] = q15(xi[i] / 32768.f);
	feed(x.data(), n);
}

void RxAcqFx::host_assist(double dump_ms, double latency_ms) {
	m_->host_n54 = uint64_t(dump_ms * 1e-3 * 54e6) & ~uint64_t(31);
	m_->host_lat27 = uint64_t(latency_ms * 1e-3 * FS);
	m_->host_s0 = 0;
	m_->host_pending = false;
}

void RxAcqFx::feed(const cq *x, size_t n) {
	Impl &m = *m_;
	m.xb.insert(m.xb.end(), x, x + n);
	const uint64_t end = m.xb0 + m.xb.size();
	auto x54 = [&m](uint64_t i) { return i < m.xb0 ? cq(0.f, 0.f) : m.xb[size_t(i - m.xb0)]; };
	const bool host = m.host_n54 && m.d2;
	for (;;) {
		if (!m.tracking) {
			AcqOut o;
			if (host) {
				if (!m.host_pending) {
					if (m.host_s0 + m.host_n54 > end) break;
					// the dump as the host would get it: cs16 words of the ADC
					std::vector<int16_t> iq(2 * m.host_n54);
					for (uint64_t i = 0; i < m.host_n54; i++) {
						const cq v = x54(m.host_s0 + i);
						iq[2 * i] = int16_t(std::lrint(v.real() * 32768.f));
						iq[2 * i + 1] = int16_t(std::lrint(v.imag() * 32768.f));
					}
					const HostAcq h = acq_from_dump(iq.data(), m.host_n54, m.host_s0, m.acq.gain_k());
					m.host_s0 += m.host_n54;
					if (!h.ok) continue;
					m.acq.init(0, h.out.gain_k);          // keeps the gain for the next dump
					m.host_out = acq_advance(h, (m.host_s0 >> 1) + m.host_lat27 + 128);
					m.host_pending = true;
				}
				if (2 * uint64_t(m.host_out.t_int) > end) break;   // TRACK start not in the input yet (t < 2^32 here)
				o = m.host_out;
				m.host_pending = false;
			} else {
				if (m.acq.need() > end) break;
				if (!m.acq.step(x54, o)) continue;
			}
			// handover: TRACK from t - 128, fed with the frozen taps
			m.tracking = true;
			if (m.st) {
				if (m.st->handovers == 0) {
					m.st->t_first_handover = double(o.t_int) / FS;
					m.st->first = o;
					m.st->f_hz = double(int32_t(o.f)) / 4294967296.0 * FS;
				}
				m.st->handovers++;
			}
			const uint64_t s27 = uint64_t(o.t_int) - 128;
			if (m.fx) m.rf->enter(s27, o);
			else m.rx->enter(s27, o);
			if (m.d2) {
				m.dec.reset(new Decim2(hb54_taps()));
				m.dec->set_taps(AcqFx::taps(o.gain_k));
				m.feed54 = 2 * s27 - 32;
				m.o27.clear();
				std::vector<cq> z(32, cq(0.f, 0.f)), tmp;
				// prime the history with the 32 inputs before 2 s27 (16 outputs dropped)
				for (int i = 0; i < 32; i++) z[size_t(i)] = x54(m.feed54 + uint64_t(i));
				m.dec->process(z.data(), 32, tmp);
				m.feed54 += 32;
			} else
				m.feed54 = s27;
			continue;
		}
		// TRACK: feed everything available
		if (m.feed54 >= end) break;
		size_t k = size_t(end - m.feed54);
		if (m.d2) k &= ~size_t(1);
		if (k == 0) break;
		std::vector<cq> in(k);
		for (size_t i = 0; i < k; i++) in[i] = x54(m.feed54 + i);
		m.feed54 += k;
		m.o27.clear();
		if (m.d2) m.dec->process(in.data(), k, m.o27);
		else m.o27 = in;
		m.o27f.resize(m.o27.size());
		for (size_t i = 0; i < m.o27.size(); i++) m.o27f[i] = m.o27[i] * 32768.f;
		m.inner().push(m.o27f.data(), m.o27f.size());
		if (m.inner_acq()) {
			// lost lock: re-acquire from here on, gain kept
			m.tracking = false;
			const uint64_t n27 = ((m.d2 ? m.feed54 / 2 : m.feed54) + 15) & ~uint64_t(15);
			m.acq.init(n27, m.acq.gain_k());
			m.host_s0 = (m.feed54 + 31) & ~uint64_t(31);
		}
		break;
	}
	// compact the input buffer
	const uint64_t keep = m.tracking ? m.feed54
	                    : host ? (m.host_pending ? 2 * uint64_t(m.host_out.t_int) - 512 : m.host_s0)
	                           : (m.acq.need() > 16384 ? m.acq.need() - 16384 : 0);
	if (keep > m.xb0 + (1u << 20)) {
		const size_t drop = size_t(std::min<uint64_t>(keep - m.xb0, m.xb.size()));
		m.xb.erase(m.xb.begin(), m.xb.begin() + long(drop));
		m.xb0 += drop;
	}
}

// ---- host-assisted acquisition ----
static constexpr double HOST_MIN_SYMS = 128;   // two handovers >= 128 symbols (5 ms) apart for a drift estimate

HostAcq acq_from_dump(const int16_t *iq, size_t n54, uint64_t s0, int32_t k0, int search_syms, bool dc) {
	HostAcq h;
	float mr = 0, mi = 0;
	if (dc && n54) {
		double sr = 0, si = 0;
		for (size_t i = 0; i < n54; i++) sr += iq[2 * i], si += iq[2 * i + 1];
		mr = float(sr / double(n54)), mi = float(si / double(n54));
	}
	auto x54 = [&](uint64_t i) {
		if (i < s0 || i >= s0 + n54) return cq(0.f, 0.f);
		const size_t j = size_t(i - s0);
		if (!dc) return cq(float(iq[2 * j]) / 32768.f, float(iq[2 * j + 1]) / 32768.f);
		return q15(cq((float(iq[2 * j]) - mr) / 32768.f, (float(iq[2 * j + 1]) - mi) / 32768.f));
	};
	// one acquisition from 27 MS/s index n27 (multiple of 16, decimator history inside the dump)
	auto run = [&](uint64_t n27, int32_t k, AcqOut &o) {
		AcqFx a(search_syms, true);
		a.init(n27, k);
		while (a.need() <= s0 + n54)
			if (a.step(x54, o)) return true;
		return false;
	};
	const uint64_t n27a = ((s0 + 32) / 2 + 15) & ~uint64_t(15);
	AcqOut a;
	if (!run(n27a, k0, a)) return h;
	h.ok = true;
	h.handovers = 1;
	h.out = a;
	h.t27 = h.t27_first = (n27a & ~uint64_t(0xFFFFFFFF)) + a.t_int;   // t_int is mod 2^32
	if (h.t27 < n27a) h.t27 += uint64_t(1) << 32;
	// second acquisition as late as the dump allows (one AGC block + 32 CPACC + 8 SEARCH symbols ~ 1.7 ms: start
	// 2.5 ms before the end), gain kept; the further apart the two, the finer the symbol period (+-1 sample / m)
	const uint64_t late = (s0 + n54) / 2 > 67500 + 16 ? (s0 + n54) / 2 - 67500 : 0;
	const uint64_t n27b = (std::max<uint64_t>(h.t27, late) + 15) & ~uint64_t(15);
	AcqOut b;
	if (!run(n27b, a.gain_k, b)) return h;
	uint64_t tb = (n27b & ~uint64_t(0xFFFFFFFF)) + b.t_int;
	if (tb < n27b) tb += uint64_t(1) << 32;
	h.handovers = 2;
	const double dt = double(tb) - double(h.t27);
	const double msym = std::round(dt / NSYM);
	if (msym >= HOST_MIN_SYMS && (uint32_t(a.p0 + uint32_t(int64_t(msym))) & 3u) == b.p0 && b.d == a.d &&
	    std::fabs(dt / msym - NSYM) < 0.5) {   // same symbol grid, pilot phase and integer CFO; |SFO| < 470 ppm
		h.drift_ok = true;
		h.sym27 = dt / msym;
	}
	if (!h.drift_ok && msym >= HOST_MIN_SYMS) return h;   // inconsistent: keep the first
	h.out = b;
	h.t27 = tb;
	return h;
}

AcqOut acq_advance(const HostAcq &h, uint64_t t_min, uint64_t *t27) {
	AcqOut o = h.out;
	const double m = t_min > h.t27 ? std::ceil((double(t_min) - double(h.t27)) / h.sym27) : 0;
	const double t = double(h.t27) + m * h.sym27;
	const uint64_t ti = uint64_t(std::floor(t));
	o.t_int = uint32_t(ti);
	o.t_frac = uint32_t(std::min(4294967295.0, std::floor((t - std::floor(t)) * 4294967296.0)));
	o.p0 = (h.out.p0 + uint32_t(uint64_t(m))) & 3u;
	if (t27) *t27 = ti;
	return o;
}

// ---- float reference probes ----
namespace {
template <class B>
struct Probe : B {
	std::shared_ptr<AcqStats> st;
	std::function<void(const RxFrame &)> outer;
	bool wrapped = false, seen = false, lock_seen = false;
	template <class... A>
	Probe(std::shared_ptr<AcqStats> s, A &&...a) : B(std::forward<A>(a)...), st(std::move(s)) {}
	void wrap() {
		if (wrapped) return;
		wrapped = true;
		outer = this->on_frame;
		this->on_frame = [this](const RxFrame &f) {
			if (f.info_ok && !lock_seen && st) {
				lock_seen = true;
				st->t_first_lock = double(f.sample_index + uint64_t(426) * NSYM) / FS;
			}
			if (outer) outer(f);
		};
	}
	void probe() {
		if (!seen && this->st_.sym_lock && st) {
			seen = true;
			st->handovers++;
			st->t_first_handover = (this->t_ - double(NSYM) * double(this->rsym_ - uint64_t(this->cfg_.search_syms))) / FS;
			st->first.d = this->st_.int_cfo;
			st->f_hz = this->w_ / (2 * M_PI) * FS;
		}
	}
	void push(const int16_t *iq, size_t n) override { wrap(); B::push(iq, n); probe(); }
	void push(const cf *x, size_t n) override { wrap(); B::push(x, n); probe(); }
};
}  // namespace

std::unique_ptr<RxBase> make_acq_probe(const RxConfig &cfg, bool fx_track, double in_fs, std::shared_ptr<AcqStats> st) {
	if (fx_track) {
		RxFxConfig fc;
		fc.in_fs = in_fs > 40e6 ? 54e6 : FS;
		return std::unique_ptr<RxBase>(new Probe<RxFx>(std::move(st), cfg, fc));
	}
	return std::unique_ptr<RxBase>(new Probe<Rx>(std::move(st), cfg));
}

}  // namespace hdz
