// SPDX-License-Identifier: MPL-2.0
// hdzd: HDZ-B float reference receiver (see hdz_rx.h)
// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
#include "hdz_rx.h"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace hdz {

#ifdef HDZ_PROF
double g_prof[10];
const char *g_prof_name[10] = {"S1 fetch_nco", "S2 fft", "S3 cpil_measure", "S4 derotate", "S5 loops",
                               "S6 chest_update", "S7 eq_decide", "H frame layer", "search", "acq"};
static inline double prof_now() {
	return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
#define PROF_T(v) double v = prof_now()
#define PROF_ADD(i, t) do { double _n = prof_now(); g_prof[i] += _n - t; t = _n; } while (0)
#else
#define PROF_T(v) do {} while (0)
#define PROF_ADD(i, t) do {} while (0)
#endif

namespace {
constexpr double TWO_PI = 2 * M_PI;
inline double wrap_pi(double a) { return a - TWO_PI * std::floor((a + M_PI) / TWO_PI); }

// y[i] = x[i] * exp(j (ph0 + i dph)), i = 0..n-1. Exact anchors every 64 samples, 8 independent
// float rotators in between (no serial multiply chain, vectorises); phase error < 1e-6 rad.
void rotate(const cf *__restrict x, cf *__restrict y, int n, double ph0, double dph) {
	const std::complex<double> s1 = std::polar(1.0, dph), s8 = std::polar(1.0, 8 * dph);
	const cf step8(float(s8.real()), float(s8.imag()));
	for (int b = 0; b < n; b += 64) {
		float rr[8], ri[8];
		std::complex<double> r = std::polar(1.0, ph0 + dph * b);
		for (int l = 0; l < 8; l++) { rr[l] = float(r.real()); ri[l] = float(r.imag()); r *= s1; }
		const int e = std::min(n, b + 64);
		int i = b;
		for (; i + 8 <= e; i += 8) {
			for (int l = 0; l < 8; l++) {
				const float xr = x[i + l].real(), xi = x[i + l].imag();
				y[i + l] = cf(xr * rr[l] - xi * ri[l], xr * ri[l] + xi * rr[l]);
				const float nr = rr[l] * step8.real() - ri[l] * step8.imag();
				ri[l] = rr[l] * step8.imag() + ri[l] * step8.real();
				rr[l] = nr;
			}
		}
		for (int l = 0; i < e; i++, l++) {
			const float xr = x[i].real(), xi = x[i].imag();
			y[i] = cf(xr * rr[l] - xi * ri[l], xr * ri[l] + xi * rr[l]);
		}
	}
}
}  // namespace

Rx::Rx(const RxConfig &cfg) : cfg_(cfg), fl_(cfg_, st_) {
	fl_.on_frame = [this](const RxFrame &f) { if (on_frame) on_frame(f); };
	const Layout &L = layout();
	const int nc = int(L.comb.size());
	for (int p = 0; p < 4; p++) {
		PhaseTab &t = pt_[p];
		for (int i = 0; i < nc; i++)
			if (((L.comb[i] + KMAX) / 8) % 4 == p) t.spil_comb.push_back(i);
		for (int K : L.data[p]) {
			int i = int(std::upper_bound(L.comb.begin(), L.comb.end(), K) - L.comb.begin()) - 1;
			i = std::clamp(i, 0, nc - 1);
			float f = 0;
			if (i < nc - 1) f = float(K - L.comb[i]) / float(L.comb[i + 1] - L.comb[i]);
			if (i == nc - 1) { i = nc - 2; f = 1.f; }      // K = +444 itself
			t.d_K.push_back(K);
			t.d_a.push_back(i);
			t.d_f.push_back(f);
		}
	}
	H_.assign(nc, cf(0, 0));
	Hok_.assign(nc, 0);
	win_.resize(N);
	Y_.resize(N);
	Yd_.resize(2 * KMAX + 1);
	acc_.resize(NSYM);
	reset();
}

void Rx::reset() {
	buf_.clear();
	base_ = 0;
	st_ = RxStats();
	acq_pos_ = 0;
	enter_acq();
	st_.acquisitions = 0;
}

void Rx::enter_acq() {
	state_ = ACQ;
	std::fill(acc_.begin(), acc_.end(), std::complex<double>(0, 0));
	acq_start_ = std::max<uint64_t>(acq_pos_, base_);
	if (st_.sym_lock) acq_start_ = std::max<uint64_t>(acq_start_, uint64_t(std::llround(t_)));
	acq_pos_ = acq_start_;
	st_.sym_lock = false;
	st_.frame_lock = false;
	st_.acquisitions++;
	fl_.reset();
}

void Rx::push(const int16_t *iq, size_t n) {
	const size_t o = buf_.size();
	buf_.resize(o + n);
	for (size_t i = 0; i < n; i++) buf_[o + i] = cf(float(iq[2 * i]), float(iq[2 * i + 1]));
	run();
	compact();
}

void Rx::push(const cf *x, size_t n) {
	buf_.insert(buf_.end(), x, x + n);
	run();
	compact();
}

void Rx::compact() {
	uint64_t need = state_ == ACQ ? acq_pos_ : uint64_t(std::max(0.0, t_ - 64));
	if (need > base_ + (1u << 20)) {
		size_t drop = size_t(std::min<uint64_t>(need - base_, buf_.size()));
		buf_.erase(buf_.begin(), buf_.begin() + drop);
		base_ += drop;
	}
}

void Rx::run() {
	for (;;) {
		if (state_ == ACQ) {
			if (!acq_step()) return;
		} else {
			if (!have_window()) return;
			if (state_ == SEARCH) search_symbol();
			else track_symbol();
		}
	}
}

// ---------------------------------------------------------------------------------------------
// ACQ: CP correlation, averaged per position modulo the symbol length
bool Rx::acq_step() {
	const uint64_t end = base_ + buf_.size();
	const uint64_t stop = acq_start_ + uint64_t(cfg_.acq_syms) * NSYM;
	while (acq_pos_ < stop && acq_pos_ + N < end) {
		const cf a = buf_[acq_pos_ - base_], b = buf_[acq_pos_ + N - base_];
		acc_[acq_pos_ % NSYM] += std::complex<double>(a * std::conj(b));
		acq_pos_++;
	}
	if (acq_pos_ < stop) return false;
	// 32-sample CP sum, circular over the 1056 positions
	std::complex<double> s(0, 0);
	for (int k = 0; k < NCP; k++) s += acc_[k];
	double best = -1;
	int bt = 0;
	std::complex<double> bm;
	for (int t = 0; t < NSYM; t++) {
		if (std::abs(s) > best) { best = std::abs(s); bt = t; bm = s; }
		s += acc_[(t + NCP) % NSYM] - acc_[t];
	}
	const double wfrac = -std::arg(bm) / N;
	uint64_t T = acq_pos_ + uint64_t((bt - int(acq_pos_ % NSYM) + 2 * NSYM) % NSYM);
	t_ = double(T);
	eps_ = 0;
	w_ = wfrac;
	nco_ph_ = 0;
	nco_n_ = T;
	rsym_ = 0;
	for (auto &a : srch_) a.fill(0);
	state_ = SEARCH;
	return true;
}

bool Rx::have_window() const {
	const long long w = std::llround(t_) + FFT_OFFSET;
	return uint64_t(w + N) <= base_ + buf_.size();
}

void Rx::nco_retune(double w_new, uint64_t at) {
	nco_ph_ = wrap_pi(nco_ph_ + w_ * (double(at) - double(nco_n_)));
	nco_n_ = at;
	w_ = w_new;
}

// S1: window + NCO. Re-anchors the NCO at the window start so (n - nco_n_) stays small.
void Rx::fetch_nco(uint64_t w) {
	const double ph0 = wrap_pi(nco_ph_ + w_ * (double(w) - double(nco_n_)));
	nco_ph_ = ph0;
	nco_n_ = w;
	rotate(buf_.data() + (w - base_), win_.data(), N, -ph0, -w_);
}

// ---------------------------------------------------------------------------------------------
void Rx::search_symbol() {
	const Layout &L = layout();
	const uint64_t w = uint64_t(std::llround(t_) + FFT_OFFSET);
	fetch_nco(w);
	fft_.forward(win_.data(), Y_.data());
	for (int d = -8; d <= 8; d++) {
		double ec = 0;
		for (int K : L.cpil) ec += norm2(Y_[kbin(K + d)]);
		for (int h = 0; h < 4; h++) {
			const int p = int((h + rsym_) & 3);
			double e = ec;
			for (int K : L.spil[p]) e += norm2(Y_[kbin(K + d)]);
			srch_[d + 8][h] += e;
		}
	}
	t_ += NSYM;
	rsym_++;
	if (int(rsym_) < cfg_.search_syms) return;
	int bd = 0, bh = 0;
	double be = -1;
	for (int d = 0; d < 17; d++)
		for (int h = 0; h < 4; h++)
			if (srch_[d][h] > be) { be = srch_[d][h]; bd = d - 8; bh = h; }
	st_.int_cfo = bd;
	ph0_ = bh;
	nco_retune(w_ + TWO_PI * bd / N, uint64_t(std::llround(t_) + FFT_OFFSET));
	// TRACK start
	std::fill(Hok_.begin(), Hok_.end(), 0);
	Hn_ok_ = 0;
	R_ok_ = false;
	fl_.reset();
	fl_.last_sync_sym = rsym_;
	st_.sym_lock = true;
	state_ = TRACK;
}

// ---------------------------------------------------------------------------------------------
void Rx::track_symbol() {
	const Layout &L = layout();
	const int p = int((ph0_ + rsym_) & 3);
	const uint64_t w = uint64_t(std::llround(t_) + FFT_OFFSET);

	// S1 + S2
	PROF_T(pt);
	fetch_nco(w);
	PROF_ADD(0, pt);
	fft_.forward(win_.data(), Y_.data());
	PROF_ADD(1, pt);

	// delta: window start relative to the estimated body start (about -8)
	const double delta = double(w) - (t_ + NCP);
	const double b0 = TWO_PI * delta / N;

	// S3: continual pilots vs their references -> CPE and timing slope
	double phi = 0, slope = 0;
	cf yc[NCPIL];
	for (int i = 0; i < NCPIL; i++) {
		const int K = L.cpil[i];
		const double a = -b0 * K;
		yc[i] = Y_[kbin(K)] * cf(float(std::cos(a)), float(std::sin(a))) * L.pilot_sign(K);
	}
	if (R_ok_) {
		std::complex<double> Z(0, 0);
		cf z[NCPIL];
		for (int i = 0; i < NCPIL; i++) {
			z[i] = yc[i] * std::conj(R_[i]);
			Z += std::complex<double>(z[i]);
		}
		phi = std::arg(Z);
		const cf rot(float(std::cos(-phi)), float(std::sin(-phi)));
		double num = 0, den = 0;
		for (int i = 0; i < NCPIL; i++) {
			const double th = std::arg(z[i] * rot);
			num += double(L.cpil[i]) * th;
			den += double(L.cpil[i]) * L.cpil[i];
		}
		slope = num / den;
	}

	PROF_ADD(2, pt);
	// S4: derotate all carriers K = -444..444 by exp(-j(phi + K (slope + b0)))
	{
		const double b = slope + b0;
		rotate(Y_.data() + (N - KMAX), Yd_.data(), KMAX, -(phi - KMAX * b), -b);   // K = -444 .. -1
		rotate(Y_.data(), Yd_.data() + KMAX, KMAX + 1, -phi, -b);                  // K = 0 .. 444
	}
	PROF_ADD(3, pt);
	// S5: loops (the current symbol is already corrected feed-forward)
	const double et = -slope * N / TWO_PI;     // > 0: the symbol starts later than estimated
	nco_ph_ += cfg_.pll_kp * phi;              // anchored at w by fetch_nco
	w_ += cfg_.pll_ki * phi / NSYM;
	t_ += NSYM * (1 + eps_) + cfg_.dll_kp * et;
	eps_ += cfg_.dll_ki * et / NSYM;
	st_.cpe_rad = float(phi);
	st_.timing_err = float(et);
	st_.cfo_hz = w_ * FS / TWO_PI;
	st_.sfo_ppm = eps_ * 1e6;
	st_.pilot_phase = p;

	PROF_ADD(4, pt);
	// S6: references
	for (int i = 0; i < NCPIL; i++) {
		const int K = L.cpil[i];
		const cf v = Yd_[K + KMAX] * L.pilot_sign(K);
		if (!R_ok_) R_[i] = v;
		else R_[i] += cfg_.cref_alpha * (v - R_[i]);
	}
	R_ok_ = true;
	for (int c : pt_[p].spil_comb) {
		const int K = L.comb[c];
		const cf v = Yd_[K + KMAX] * (L.pilot_sign(K) / PILOT_AMP);
		if (!Hok_[c]) { H_[c] = v; Hok_[c] = 1; Hn_ok_++; }
		else H_[c] += cfg_.chest_alpha * (v - H_[c]);
	}

	PROF_ADD(5, pt);
	// S7: equalise + decide
	if (Hn_ok_ == int(H_.size())) {
		const PhaseTab &t = pt_[p];
		const int nd = int(t.d_K.size());
		// locals: the uint8_t stores into nib_ may alias everything, keep the loop free of reloads
		const int *dK = t.d_K.data(), *da = t.d_a.data();
		const float *df = t.d_f.data();
		const cf *Hp = H_.data(), *Yp = Yd_.data() + KMAX;
		uint8_t nb_loc[MAX_DATA];
		float esig = 0, eerr = 0;
		for (int c = 0; c < nd; c++) {
			const int a = da[c];
			const cf h = Hp[a] + df[c] * (Hp[a + 1] - Hp[a]);
			const float g = 1.f / norm2(h);
			const cf x = Yp[dK[c]] * std::conj(h) * g;
			const uint8_t nb = qam16_decide(x);
			nb_loc[c] = nb;
			const cf ref = qam16_map(nb);
			esig += norm2(ref);
			eerr += norm2(x - ref);
		}
		std::copy(nb_loc, nb_loc + nd, nib_);
		PROF_ADD(6, pt);
		fl_.push(rsym_, p, nib_, nd, w - FFT_OFFSET, esig, eerr);
		PROF_ADD(7, pt);
	}
	st_.symbols++;
	rsym_++;
	if (rsym_ - fl_.last_sync_sym > uint64_t(cfg_.lost_syms)) enter_acq();
}

// ---------------------------------------------------------------------------------------------
// host side: frame sync, info, picture
FrameLayer::FrameLayer(const RxConfig &cfg, RxStats &st) : cfg_(cfg), st_(st) {
	for (auto &r : ring_) r.m.resize(MAX_DATA);
	votes_.resize(2 * INFO_CODED_CELLS);
}

void FrameLayer::reset() {
	fr_active_ = framed_ = false;
	for (auto &r : ring_) r.ok = false;
}

float FrameLayer::sync_score(uint64_t s) const {
	const FrameTables &T = frame_tables();
	const int p0 = ring_[s % SYNC_SYMS].p;
	long match = 0, tot = 0;
	for (int j = 0; j < SYNC_SYMS; j++) {
		const RingSym &r = ring_[(s + j) % SYNC_SYMS];
		const auto &ref = T.sync[p0][j];
		for (size_t c = 0; c < ref.size(); c++) match += r.m[c] == ref[c];
		tot += long(ref.size());
	}
	return float(match) / float(tot);
}

void FrameLayer::frame_start(uint64_t s, float score, uint64_t rsym) {
	if (fr_active_) st_.frames_bad++;         // previous frame did not complete
	fr_active_ = framed_ = true;
	fr_start_ = s;
	fr_L_ = 0;
	fr_miss_ = 0;
	last_sync_sym = rsym;
	std::fill(votes_.begin(), votes_.end(), 0.f);
	info_ctr_ = 0;
	pcell_ = 0;
	mer_sig_ = mer_err_ = 0;
	fr_.rx_symbol = s;
	fr_.sample_index = ring_[s % SYNC_SYMS].t;
	fr_.info_ok = false;
	fr_.info = InfoBlock();
	fr_.sync_score = score;
	fr_.nibbles.assign(PIC_NIBBLES, 0);
	st_.frame_lock = true;
}

void FrameLayer::frame_emit() {
	fr_active_ = false;
	fr_.mer_db = mer_err_ > 0 ? float(10 * std::log10(mer_sig_ / mer_err_)) : 99.f;
	st_.mer_db = fr_.mer_db;
	if (fr_.info_ok) st_.frames_ok++;
	else st_.frames_bad++;
	if (on_frame) on_frame(fr_);
}

void FrameLayer::push(uint64_t r, int p, const uint8_t *nib_, int nd, uint64_t tsym, double esig, double eerr) {
	const FrameTables &T = frame_tables();
	RingSym &rs = ring_[r % SYNC_SYMS];
	for (int c = 0; c < nd; c++) rs.m[c] = axis_m_from_nibble(nib_[c]);
	rs.p = p;
	rs.t = tsym;
	rs.ok = true;

	// H2/H3: fill the current frame
	if (fr_active_ && r > fr_start_) {
		const uint64_t j = r - fr_start_;
		if (j == 13 || j == 14) {
			for (int c = 0; c < nd; c++, info_ctr_++) {
				const uint8_t m = rs.m[c];
				if (m == 255) continue;
				int q1, q0;
				axis_bits_from_m(m, q1, q0);
				const int k = info_ctr_ % INFO_CODED_CELLS;
				votes_[2 * k] += q1 ? 1.f : -1.f;
				votes_[2 * k + 1] += q0 ? 1.f : -1.f;
			}
			if (j == 14) {
				auto bits = viterbi_decode(votes_, INFO_CODED_CELLS);
				std::array<uint8_t, 12> by{};
				for (int i = 0; i < INFO_BITS; i++) by[i / 8] |= uint8_t(bits[i] << (7 - i % 8));
				fr_.info_ok = info_unpack(by, fr_.info);
				if (fr_.info_ok) fr_L_ = fr_.info.L;
			}
		} else if (j >= PIC_FIRST) {
			for (int c = 0; c < nd && pcell_ < size_t(PIC_NIBBLES); c++, pcell_++)
				fr_.nibbles[pcell_] = nib_[c] ^ T.scr[pcell_];
			mer_sig_ += esig;
			mer_err_ += eerr;
			if (pcell_ == size_t(PIC_NIBBLES)) frame_emit();
		}
	}

	// H1: frame sync on the candidate s = r - 12
	for (const auto &x : ring_)
		if (!x.ok) return;
	const uint64_t s = r - (SYNC_SYMS - 1);
	if (framed_) {
		const uint64_t lo = fr_start_ + (fr_L_ ? fr_L_ : 426), hi = fr_start_ + (fr_L_ ? fr_L_ : 427);
		if (s < lo || s > hi) return;
		const float sc = sync_score(s);
		if (sc >= cfg_.sync_thr_track) { frame_start(s, sc, r); return; }
		if (s == hi) {                           // missed: flywheel once, then free search
			st_.sync_miss++;
			st_.frame_lock = false;
			if (++fr_miss_ >= 2) framed_ = false;
			else { fr_start_ = lo; fr_L_ = 0; }
		}
		return;
	}
	// free search: cheap pre-check of the last sync symbol (p(s) = p(r) since 12 = 0 mod 4)
	const auto &ref = T.sync[p][SYNC_SYMS - 1];
	long m = 0;
	for (int c = 0; c < nd; c++) m += rs.m[c] == ref[c];
	if (m < nd / 2) return;
	const float sc = sync_score(s);
	if (sc >= cfg_.sync_thr_search) frame_start(s, sc, r);
}

}  // namespace hdz
