// SPDX-License-Identifier: MPL-2.0
// hdzd/model: RxFx, VSPA-numerics TRACK chain (see hdz_rx_fx.h).
//
// Every per-sample / per-carrier step goes through the bit-exact primitives of hdz_vspa (decimator, mixer, FFT,
// cmad/rmad, rcpv). Per-symbol VCPU work: CPE in Q15 of pi, integer slope and loops, IIR float32 (r_smad), the
// 8 phasors c_r in float32. Stage tags: [AU] vector work, [VCPU] scalar per-symbol work, [HOST] A53.
//
// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
#include "hdz_rx_fx.h"
#include "hdz_resample.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace hdz {

using namespace vspa;
namespace {
constexpr double TWO_PI = 2 * M_PI;
inline double wrap_pi(double a) { return a - TWO_PI * std::floor((a + M_PI) / TWO_PI); }
inline int bitrev3(int r) { return (r & 1) << 2 | (r & 2) | (r >> 2 & 1); }
inline int binpos(int K) { return bitrev10(K & 1023); }
inline cf expj(double a) { return cf(float(std::cos(a)), float(std::sin(a))); }
inline int64_t fdiv(int64_t a, int64_t b) { return a / b - ((a % b != 0) && ((a < 0) != (b < 0))); }   // floor
uint32_t inv_odd(uint32_t f) {                 // f^-1 mod 2^32 (Newton, f odd) [VCPU: a few multiplies]
	uint32_t x = f;
	for (int i = 0; i < 5; i++) x *= 2u - f * x;
	return x;
}
}  // namespace

RxFx::RxFx(const RxConfig &cfg, const RxFxConfig &fx) : Rx(cfg), fx_(fx) {
	const Layout &L = layout();
	for (int pos = 0; pos < 128; pos++) {
		const int mm = bitrev7(pos);
		pos_m_[pos] = mm >= 64 ? mm - 128 : mm;
	}
	for (size_t i = 0; i < L.comb.size(); i++) {
		const int m = (L.comb[i] - 4) / 8;
		comb_pos_[i] = bitrev7(m & 127);
	}
	for (int p = 0; p < 4; p++)
		for (int K : L.data[p]) dpos_[p].push_back(binpos(K));
	for (int r = 0; r < 8; r++) {
		wts_[2 * r] = r < 4 ? float(4 - r) / 8 : float(12 - r) / 8;
		wts_[2 * r + 1] = r < 4 ? float(4 + r) / 8 : float(r - 4) / 8;
	}
	double sk2 = 0;
	for (int K : L.cpil) sk2 += double(K) * K;
	rk_ = std::llround(std::ldexp(1.0, 40) / sk2);
	b_.resize(N);
	Yb_.resize(N);
	hi_.resize(N);
	ginv_.resize(N);
	z_.resize(N);
	nibbr_.resize(N);
	if (fx_.in_fs > 40e6) set_taps();
	if (!fx_.dump_dir.empty()) {
		const char *nm[18] = {"meta.txt", "dec_in.bin", "dec_out.bin", "mix_out.bin", "fft_out.bin", "pilots.bin",
		                      "hq.bin", "q.bin", "c.bin", "gpcn.bin", "w.bin", "h.bin", "ginv.bin", "z.bin",
		                      "rec.bin", "R.bin", "H.bin", "s3.bin"};
		for (int i = 0; i < 18; i++) df_[i] = fopen((fx_.dump_dir + "/" + nm[i]).c_str(), i ? "wb" : "w");
		fwrite(wts_.data(), 4, 16, df_[10]);
		if (FILE *f = fopen((fx_.dump_dir + "/cpil.txt").c_str(), "w")) {   // continual pilots: K, sign
			for (int K : L.cpil) fprintf(f, "%d %d\n", K, int(L.pilot_sign(K)));
			fclose(f);
		}
		fprintf(df_[0], "# sym p w27 o0 x54_start G tq32 fq32 D32 epsq32 phi_q15 slope_q31pi b0 b b0q bq F8 theta0   ("
		                "loop values are those used for this symbol, before the update)\n");
	}
}

RxFx::~RxFx() {
	for (FILE *f : df_)
		if (f) fclose(f);
}

void RxFx::set_taps() {
	// [VCPU] AGC: the decimator's float32 taps carry the digital gain (32 writes, only outside TRACK)
	std::vector<float> t;
	for (float v : hb54_taps()) t.push_back(v * G_);
	if (!dec_) dec_.reset(new Decim2(t));
	else dec_->set_taps(t);
}

bool RxFx::have_window() const {
	// 64 samples beyond the window: the dumped decimator span (35 lines) ends up to 64 samples after it
	const bool trk = state_ == TRACK && !(Hn_ok_ == 0 && !R_ok_);
	const long long w = (trk ? (tq_ + (int64_t(1) << 31)) >> 32 : std::llround(t_)) + FFT_OFFSET;
	return uint64_t(w + N + 64) <= base_ + buf_.size();
}

void RxFx::push(const int16_t *iq, size_t n) {
	std::vector<cq> x(n);
	for (size_t i = 0; i < n; i++) x[i] = cq(float(iq[2 * i]) / 32768.f, float(iq[2 * i + 1]) / 32768.f);
	feed(x.data(), n);
}

void RxFx::push(const cf *xi, size_t n) {
	std::vector<cq> x(n);
	for (size_t i = 0; i < n; i++) x[i] = q15(xi[i] / 32768.f);
	feed(x.data(), n);
}

void RxFx::feed(const cq *x, size_t n) {
	if (dec_) {
		if (!fx_.dump_dir.empty() && dumped_ < fx_.dump_syms) {
			in54_.insert(in54_.end(), x, x + n);
			if (in54_.size() > (3u << 20)) {
				const size_t drop = in54_.size() - (2u << 20);
				in54_.erase(in54_.begin(), in54_.begin() + drop);
				in54_base_ += drop;
			}
		}
		o27_.clear();
		dec_->process(x, n, o27_);                   // [AU] vendor decimator_2x_x32hf (bit-exact model)
		double p = 0;
		for (const cq &v : o27_) p += double(std::norm(v));
		p /= std::max<size_t>(1, o27_.size());
		if (state_ == ACQ && p > 0) {
			// [VCPU] AGC outside TRACK: steer the decimator output RMS to agc_target (0.5 dB hysteresis)
			const double tgt = double(fx_.agc_target) / 32768.0;
			double r = std::sqrt(tgt * tgt / p);
			r = std::clamp(r, 0.25, 4.0);
			if (std::fabs(20 * std::log10(r)) > 0.5) {
				G_ = float(std::clamp(double(G_) * r, 1.0 / 16, 64.0));
				set_taps();
			}
		}
		buf_.insert(buf_.end(), o27_.begin(), o27_.end());
	} else
		buf_.insert(buf_.end(), x, x + n);
	run();
	compact();
}

// ---------------------------------------------------------------------------------------------
void RxFx::track_symbol() {
	const Layout &L = layout();
	const int p = int((ph0_ + rsym_) & 3);
	if (Hn_ok_ == 0 && !R_ok_) {
		// TRACK (re)start: float ACQ/SEARCH state -> integer loop state
		tq_ = std::llround(t_ * 4294967296.0);
		fq_ = std::llround(w_ / TWO_PI * 4294967296.0);
		dq_ = uint32_t(int64_t(std::llround(nco_ph_ / TWO_PI * 4294967296.0))) - uint32_t(fq_ * int64_t(nco_n_));
		epsq_ = std::llround(eps_ * 4294967296.0);
	}
	const int64_t tq0 = tq_, fq0 = fq_, eq0 = epsq_;
	const uint32_t dq0 = dq_;
	const uint64_t w = uint64_t(((tq_ + (int64_t(1) << 31)) >> 32) + FFT_OFFSET);

	// S1 [AU] mixerc_asm: phase F * PhaseIn, PhaseIn = w (sample index), FreqIn = f; D stays for the ramp
	mixer(buf_.data() + (w - base_), b_.data(), N, uint32_t(w), int32_t(fq_));
	// S2 [AU] FFT 1024 sc128, output bit-reversed
	fft_sc128_br(b_.data(), Yb_.data());

	// window start relative to the body start (about -8 samples) as a phase slope, Q32 turns per carrier:
	// b0q = ((w - 32) 2^32 - t) / 1024 (floor)
	const int32_t b0q = int32_t(((int64_t(w) - NCP) * (int64_t(1) << 32) - tq0) >> 10);
	cq one[128];
	for (auto &v : one) v = cq(32767.f / 32768.f, 0.f);
	// [AU] all phasors are mixerc values on a constant line: Q-type (PhaseIn -64, step F) and c-type
	// (8 values, start phase th exactly via PhaseIn = th (F|1)^-1, step F|1)
	auto cphase = [&](uint32_t th, int32_t F, cq *out) {
		const uint32_t f1 = uint32_t(F) | 1u;
		mixer(one, out, 8, th * inv_odd(f1), int32_t(f1));
	};

	// S3 [AU + VCPU] CPE and slope: e_K = Q0[m'] c0_r = e^{-j(D + b0 K)}; z_i = s_i (Y e_K) conj(R_i), r_smad
	// order ((Y Q0) c0) conj(R); Z = sum z_i (i ascending, r_smad); angles: vendor atan2_x64_csp_hf (Q15 of pi)
	int16_t phq = 0;
	int64_t slq = 0;                              // slope, Q32 turns (= Q31 of pi) per carrier
	cq s3[2 * NCPIL + 1] = {};                    // dump: R before the update, z_i, Z
	std::copy(R_.begin(), R_.end(), s3);
	if (R_ok_) {
		cq Q0[128], c0[8];
		mixer(one, Q0, 128, uint32_t(-64), int32_t(uint32_t(b0q) << 3));
		cphase(dq0, b0q, c0);
		cq z[NCPIL], Z(0.f, 0.f);
		for (int i = 0; i < NCPIL; i++) {
			const int K = L.cpil[i], r = K & 7, mm = (K - r) / 8;
			const cq e = smad(smad(Yb_[binpos(K)], Q0[mm + 64], cq(0.f, 0.f)), c0[r], cq(0.f, 0.f));
			z[i] = rmad(L.pilot_sign(K), smad(e, std::conj(R_[i]), cq(0.f, 0.f)), cq(0.f, 0.f));
			Z = smad(z[i], cq(1.f, 0.f), Z);
			s3[NCPIL + i] = z[i];
		}
		s3[2 * NCPIL] = Z;
		phq = int16_t(atan2_q15(Z));
		int64_t S = 0;                            // int32 on the VCPU
		for (int i = 0; i < NCPIL; i++) {
			const int16_t th = int16_t(uint16_t(atan2_q15(z[i]) - phq));
			S += int64_t(L.cpil[i]) * th;
		}
		slq = (S * rk_) >> 24;
		// timing anchor: D = sum H[m+1] conj(H[m]) (8 carriers apart, +-64 samples unambiguous) over the 24 pairs
		// m = 4 q, q mod 4 != 3 (pairs without a pilot are 0), in the VSPA lane order bitrev5(q), H of the last symbol
		anch_ = 0;
		if (fx_.anchor && Hn_ok_ == int(H_.size())) {
			cq hs[128], D(0.f, 0.f);
			std::fill(hs, hs + 128, cq(0.f, 0.f));
			for (size_t c = 0; c < H_.size(); c++) hs[comb_pos_[c]] = H_[c];
			for (int k = 0; k < 24; k++)             // comb phase 0 = positions 0.., phase 1 = positions 64..
				D = smad(smad(hs[64 + k], std::conj(hs[k]), cq(0.f, 0.f)), cq(1.f, 0.f), D);
			const int32_t s8 = int32_t(atan2_q15(D)) << 13;  // Q15 of pi per 8 carriers -> Q32 turns per carrier
			anch_ = std::clamp(s8 >> fx_.anchor_shift, -fx_.anchor_max, fx_.anchor_max);
			slq += anch_;
		}
	}
	const double phi = double(phq) * M_PI / 32768, slope = double(slq) * M_PI / 2147483648.0;
	// S5 [VCPU] integer loops: kp = 1/2 (shift), ki/NSYM = KIN / 2^32 (multiply + shift, floor)
	{
		const int64_t phi32 = int64_t(phq) << 16;            // turns Q32
		dq_ += uint32_t(phi32 >> 1);
		const int64_t df = (phi32 * KIN) >> 32;
		fq_ += df;
		dq_ -= uint32_t(df * int64_t(w));                    // NCO phase continuous at w
		const int64_t et32 = -slq * 1024;                    // timing error, samples Q32 (-slope N / 2 pi)
		tq_ += (int64_t(NSYM) << 32) + NSYM * epsq_ + (et32 >> 1);
		epsq_ += (et32 * KIN) >> 32;
		t_ = double(tq_) / 4294967296.0;                     // for Rx (compact, re-acquisition)
		w_ = double(fq_) * TWO_PI / 4294967296.0;
		eps_ = double(epsq_) / 4294967296.0;
		nco_n_ = w;
		nco_ph_ = TWO_PI * double(uint32_t(dq_ + uint32_t(fq_ * int64_t(w)))) / 4294967296.0;
		st_.cpe_rad = float(phi);
		st_.timing_err = float(-slope * N / TWO_PI);
		st_.cfo_hz = w_ * FS / TWO_PI;
		st_.sfo_ppm = eps_ * 1e6;
		st_.pilot_phase = p;
	}

	// S4 ramp e^{-j(D + phi + b K)}, K = 8 m' + r, b_q = slope + b0q (Q32 turns per carrier):
	// Q[m'] = e^{-j 8 b m'} (F8 = b_q << 3), c_r = e^{-j(theta0 + b r)}, theta0 = D + phi
	const int32_t bq = int32_t(uint32_t(int64_t(b0q) + slq));
	const int32_t F8 = int32_t(uint32_t(bq) << 3);
	const uint32_t th0 = dq0 + (uint32_t(uint16_t(phq)) << 16);
	const double b0 = TWO_PI * double(b0q) / 4294967296.0, b = TWO_PI * double(bq) / 4294967296.0;   // dump only
	cq Q[128], cr[8];
	mixer(one, Q, 128, uint32_t(-64), F8);                   // Q[k] <-> m' = k - 64
	cphase(th0, bq, cr);
	auto ramp = [&](const cq &y, int K) {                   // [VCPU] y Q[m'] c_r, truncating float32
		const int r = K & 7, mm = (K - r) / 8;
		return smad(smad(y, Q[mm + 64], cq(0.f, 0.f)), cr[r], cq(0.f, 0.f));
	};

	// S6 [VCPU] references: R (24, alpha 1/16) and comb H of the 28 scattered pilots (alpha 1/4), float32 r_smad
	for (int i = 0; i < NCPIL; i++) {
		const int K = L.cpil[i];
		const cq v = rmad(L.pilot_sign(K), ramp(Yb_[binpos(K)], K), cq(0.f, 0.f));
		R_[i] = R_ok_ ? iir(cfg_.cref_alpha, v, R_[i]) : v;
	}
	R_ok_ = true;
	for (int c : pt_[p].spil_comb) {
		const int K = L.comb[c];
		const cq v = rmad(L.pilot_sign(K) / PILOT_AMP, ramp(Yb_[binpos(K)], K), cq(0.f, 0.f));
		if (!Hok_[c]) { H_[c] = v; Hok_[c] = 1; Hn_ok_++; }
		else H_[c] = iir(cfg_.chest_alpha, v, H_[c]);
	}

	if (Hn_ok_ == int(H_.size())) {
		// the channel as the FFT sees it is H e^{+j(D + phi + b K)}: the comb arrays get Qc[m'] = e^{+j 8 b m'}
		// (mixerc with -F8), the interpolation weights conj(c_r)
		cq Qc[128];
		mixer(one, Qc, 128, uint32_t(-64), int32_t(0u - uint32_t(F8)));
		// S7a [VCPU] comb H -> half_fixed, bitrev7 positions; [AU] gp/gc/gn = H(m-1 | m | m+1) Qc[m'] (target m')
		cq hq[128];
		std::fill(hq, hq + 128, cq(0.f, 0.f));
		for (size_t c = 0; c < H_.size(); c++) hq[comb_pos_[c]] = q15(H_[c]);
		cq gp[128], gc[128], gn[128];
		for (int q = 0; q < 128; q++) {
			const int m = pos_m_[q];
			const cq Qm = Qc[m + 64];
			gp[q] = q15(smad(hq[bitrev7((m - 1) & 127)], Qm, cq(0.f, 0.f)));
			gc[q] = q15(smad(hq[q], Qm, cq(0.f, 0.f)));
			gn[q] = q15(smad(hq[bitrev7((m + 1) & 127)], Qm, cq(0.f, 0.f)));
		}
		// S7b [AU] interpolation, 8 blocks of 128 (bitrev3(r)), complex broadcast weights w c_r (cmad + cmac)
		cq cwa[8], cwb[8];
		for (int r = 0; r < 8; r++) cwa[r] = wts_[2 * r] * std::conj(cr[r]), cwb[r] = wts_[2 * r + 1] * std::conj(cr[r]);
		const float T = float(T_Q15) / 32768.f;
		for (int P = 0; P < N; P++) {
			const int r = bitrev3(P >> 7), q = P & 127;
			const cq A = r < 4 ? gp[q] : gc[q], B = r < 4 ? gc[q] : gn[q];
			hi_[P] = q15(smad(cwb[r], B, smad(cwa[r], A, cq(0.f, 0.f))));
			// S7c [AU] csp_chf_rcpv: g = 1/h (single); eq z = half_fixed(y g); S7d [AU] decide, T = 20724
			ginv_[P] = rcpv(hi_[P]);
			z_[P] = q15(smad(Yb_[P], ginv_[P], cq(0.f, 0.f)));
			nibbr_[P] = decide_nib(z_[P], T);
		}
		// record: 16 B header + 512 B H layout
		rec_[0] = 0x315A4448u;                                // "HDZ1"
		rec_[1] = uint32_t(rsym_);
		rec_[2] = uint32_t(p) | 1u << 8 | uint32_t(uint16_t(phq)) << 16;
		rec_[3] = uint32_t(uint16_t(int16_t(std::clamp<int64_t>(-slq / 16384, -32767, 32767))));   // timing Q8 samples
		pack_record(nibbr_.data(), rec_ + 4);

		// [HOST] cell extraction (per-phase table data cell -> bitrev position); MER (model only: X = y g)
		const std::vector<int> &dp = dpos_[p];
		const int nd = int(dp.size());
		uint8_t nib[MAX_DATA];
		double esig = 0, eerr = 0;
		for (int i = 0; i < nd; i++) {
			nib[i] = record_nib(rec_ + 4, dp[i]);
			const cf ref = qam16_map(nib[i]);
			esig += norm2(ref);
			// z saturates at |z| = 1 (1.05 x the outer level): MER from the unsaturated product (model metric)
			eerr += norm2(smad(Yb_[dp[i]], ginv_[dp[i]], cq(0.f, 0.f)) - ref);
		}
		std::copy(nib, nib + nd, nib_);
		fl_.push(rsym_, p, nib_, nd, w - FFT_OFFSET, esig, eerr);

		if (df_[0] && dumped_ < fx_.dump_syms) {
			const uint64_t o0 = ((w - 32) / 16) * 16;
			auto wq = [](FILE *f, const cq *v, size_t n) {
				for (size_t i = 0; i < n; i++) { uint32_t x = word(v[i]); fwrite(&x, 4, 1, f); }
			};
			auto wf = [](FILE *f, const cq *v, size_t n) {
				for (size_t i = 0; i < n; i++) { float a[2] = {v[i].real(), v[i].imag()}; fwrite(a, 4, 2, f); }
			};
			fprintf(df_[0], "%d %d %llu %llu %llu %.9g %lld %lld %u %lld %d %lld %.17g %.17g %d %d %d %u\n", dumped_, p,
			        (unsigned long long)w, (unsigned long long)o0, (unsigned long long)(2 * o0 - 32), double(G_),
			        (long long)tq0, (long long)fq0, dq0, (long long)eq0, int(phq), (long long)slq, b0, b, b0q, bq, F8, th0);
			if (dec_) {
				const uint64_t i0 = 2 * o0 - 32;
				std::vector<cq> d(2272, cq(0.f, 0.f));
				for (size_t i = 0; i < 2272; i++)
					if (i0 + i >= in54_base_ && i0 + i - in54_base_ < in54_.size()) d[i] = in54_[i0 + i - in54_base_];
				wq(df_[1], d.data(), d.size());
			}
			wq(df_[2], buf_.data() + (o0 - base_), 1120);
			wq(df_[3], b_.data(), N);
			wq(df_[4], Yb_.data(), N);
			std::vector<cq> pil;
			for (int K : L.cpil) pil.push_back(Yb_[binpos(K)]);
			for (int c : pt_[p].spil_comb) pil.push_back(Yb_[binpos(L.comb[c])]);
			while (pil.size() < 52) pil.push_back(cq(0.f, 0.f));
			wq(df_[5], pil.data(), 52);
			wq(df_[6], hq, 128);
			wq(df_[7], Q, 128);
			wq(df_[7], Qc, 128);
			wf(df_[8], cr, 8);
			wq(df_[9], gp, 128);
			wq(df_[9], gc, 128);
			wq(df_[9], gn, 128);
			wq(df_[11], hi_.data(), N);
			wf(df_[12], ginv_.data(), N);
			wq(df_[13], z_.data(), N);
			fwrite(rec_, 4, 132, df_[14]);
			wf(df_[15], R_.data(), NCPIL);
			wf(df_[16], H_.data(), H_.size());
			wf(df_[17], s3, 2 * NCPIL + 1);
			dumped_++;
		}
	}
	st_.symbols++;
	rsym_++;
	if (rsym_ - fl_.last_sync_sym > uint64_t(cfg_.lost_syms)) enter_acq();
}

}  // namespace hdz
