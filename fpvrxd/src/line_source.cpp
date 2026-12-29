// SPDX-License-Identifier: MPL-2.0
// fpvrxd: VSPA line records -> frames (see line_source.h).
//
// decode_line() below is src/rx.cpp's pal_receiver::decode_line with this class's member
// names; the record replaces the receiver's video buffer (same as vspa/model/consumer.cpp, which G0
// measured). Keep the three in step when the colour decode changes.
#include "line_source.h"
#include "pal.h"
extern "C" {
#include "../vspa/kernels/chroma/src/fpv_chroma.h"       // the format-2 payload layout (= FPV_REC2_*)
#include "../vspa/kernels/chroma/src/fpv_chroma_tab.h"   // the luma taps (their sum: the blank offset)
}

#include <sys/stat.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <thread>

namespace fpvrx {

using T = pal_timing;

namespace {

inline double wrap_pi(double a) {
	while(a > M_PI) a -= 2 * M_PI;
	while(a < -M_PI) a += 2 * M_PI;
	return a;
}

// the line of the next record after `line`: the VSPA writes one for every line with a picture row
// or a colour burst (fpv_rec.h)
int next_rec_line(int line) {
	for(int k = 0; k < T::lines; k++) {
		line = line % T::lines + 1;
		if(pal_row_of_line(line) >= 0 || pal_has_burst(line)) return line;
	}
	return line;
}

// GCC honours __restrict on parameters, not on block-scope pointers: the loop that does not
// vectorise otherwise (too many alias checks) lives here
void mix(const float *__restrict tc, const float *__restrict ts, const float *__restrict y, float *__restrict wc, float *__restrict ws,
         float *__restrict mr, float *__restrict mi, size_t n, float c0, float s0) {
	for(size_t i = 0; i < n; i++) {
		const float c = c0 * tc[i] - s0 * ts[i], s = s0 * tc[i] + c0 * ts[i];
		wc[i] = c;
		ws[i] = s;
		mr[i] = 2.f * y[i] * c;
		mi[i] = -2.f * y[i] * s;
	}
}

// y[i] = g (x[i] + ... + x[i - L + 1]); x[-L+1..-1] readable. L is a template parameter so the
// tap loop unrolls and the sample loop vectorises (the 11.52 MS/s grid uses L = 5 and 6).
template <int L>
void boxcar_t(const float *__restrict x, float *__restrict y, size_t n, float g) {
	for(size_t i = 0; i < n; i++) {
		float a = 0;
		for(int m = 0; m < L; m++) a += x[(ptrdiff_t)i - m];
		y[i] = a * g;
	}
}
void boxcar(const float *x, float *y, size_t n, int L, float g) {
	switch(L) {
	case 3: boxcar_t<3>(x, y, n, g); return;
	case 4: boxcar_t<4>(x, y, n, g); return;
	case 5: boxcar_t<5>(x, y, n, g); return;
	case 6: boxcar_t<6>(x, y, n, g); return;
	case 7: boxcar_t<7>(x, y, n, g); return;
	case 8: boxcar_t<8>(x, y, n, g); return;
	default:
		for(size_t i = 0; i < n; i++) {
			float a = 0;
			for(int m = 0; m < L; m++) a += x[(ptrdiff_t)i - m];
			y[i] = a * g;
		}
	}
}

// out[k] = lerp(l, p0 + k step), k < n (all positions inside l)
void gather_lerp(const float *__restrict l, float *__restrict out, float p0, float step, int n) {
	for(int k = 0; k < n; k++) {
		const float pos = p0 + (float)k * step;
		const int i = (int)pos;
		const float f = pos - (float)i;
		out[k] = l[i] + f * (l[i + 1] - l[i]);
	}
}

// chroma: z = lerp(zr + j zi, p0 + k step) * rg = sV - jU
void gather_uv(const float *__restrict zr, const float *__restrict zi, float *__restrict u, float *__restrict v, float p0, float step, float rgr,
               float rgi, float sw, int n) {
	for(int k = 0; k < n; k++) {
		const float q = p0 + (float)k * step;
		const int kq = (int)q;
		const float fq = q - (float)kq;
		const float ar = zr[kq] + fq * (zr[kq + 1] - zr[kq]);
		const float ai = zi[kq] + fq * (zi[kq + 1] - zi[kq]);
		u[k] = -(ar * rgi + ai * rgr);
		v[k] = sw * (ar * rgr - ai * rgi);
	}
}

void to_u8(const float *__restrict x, uint8_t *__restrict o, float scale, float off, int n) {
	for(int k = 0; k < n; k++) o[k] = (uint8_t)(int)std::min(255.f, std::max(0.f, off + scale * x[k] + 0.5f));
}

// ---- format 2 helpers (vspa/kernels/chroma/host/chroma_decoder.cpp) ----
static_assert(FPV_CH_OUTN == FPV_REC2_N && FPV_CH_LUMA == FPV_REC2_LUMA && FPV_CH_ZR == FPV_REC2_ZR && FPV_CH_ZI == FPV_REC2_ZI &&
                  FPV_CH_YB == FPV_REC2_YB && FPV_CH_R0 == FPV_REC2_R0 && FPV_CH_NL == FPV_REC2_NL && FPV_CH_NC == FPV_REC2_NC,
              "fpv_rec.h format 2 = the kernel's output layout");

inline float sm16f(int32_t w) {   // branch-free SM16 -> float (vectorises)
	const int32_t sg = -(w >> 15), m = w & 0x7FFF;
	return (float)((m ^ sg) - sg);
}
void sm16_to_f(const uint16_t *__restrict s, float *__restrict o, int n, float g, float off) {
	for(int i = 0; i < n; i++) o[i] = (sm16f(s[i]) + off) * g;
}
// native grid: a constant 2-tap fractional shift per line, straight to 8 bit
void shift_u8(const uint16_t *__restrict s, uint8_t *__restrict o, int n, float wa, float wb, float g, float off) {
	for(int k = 0; k < n; k++) {
		const float v = (wa * sm16f(s[k]) + wb * sm16f(s[k + 1]) + off) * g;
		o[k] = (uint8_t)(int)std::min(255.f, std::max(0.f, v + 0.5f));
	}
}
void shift_uv(const uint16_t *__restrict zr, const uint16_t *__restrict zi, float *__restrict u, float *__restrict v, int n, float wa, float wb,
              float rgr, float rgi, float sw) {
	for(int k = 0; k < n; k++) {
		const float ar = wa * sm16f(zr[k]) + wb * sm16f(zr[k + 1]), ai = wa * sm16f(zi[k]) + wb * sm16f(zi[k + 1]);
		u[k] = -(ar * rgi + ai * rgr);
		v[k] = sw * (ar * rgr - ai * rgi);
	}
}
void pald_u8(const float *__restrict c, const float *__restrict q, float wa, float wb, uint8_t *__restrict o, float scale, int n) {
	for(int j = 0; j < n; j++) o[j] = (uint8_t)(int)std::min(255.f, std::max(0.f, 128.f + scale * (wa * c[j] + wb * q[j]) + 0.5f));
}
double luma_tap_sum() {   // sum of the kernel's Q15 luma taps: the notch's DC gain (the blank offset goes through it)
	double s = 0;
	for(int j = 0; j < 11; j++) s += sm16f((int32_t)(FPV_CH_TAPS[j] & 0xFFFFu)) / 32768.0;
	return s;
}

// PAL-D average of the H + 1 half-rate samples, then 2x up (odd pixels = mean of the neighbours)
// and to 8 bit (128 + scale * c)
void chroma_out(const float *__restrict c, const float *__restrict q, float wa, float wb, float *__restrict a, uint8_t *__restrict o, float scale, int H) {
	for(int j = 0; j <= H; j++) a[j] = wa * c[j] + wb * q[j];
	for(int j = 0; j < H; j++) {
		o[2 * j] = (uint8_t)(int)std::min(255.f, std::max(0.f, 128.f + scale * a[j] + 0.5f));
		o[2 * j + 1] = (uint8_t)(int)std::min(255.f, std::max(0.f, 128.f + scale * 0.5f * (a[j] + a[j + 1]) + 0.5f));
	}
}

} // namespace

// ---- line_decoder --------------------------------------------------------------------------------
line_decoder::line_decoder(const line_decoder_config &cfg) : cfg_(cfg) {
	setup_frame(T::width, false);
	lum_.assign(FPV_REC2_NL + 1, 0.f);
	z2r_.assign(FPV_REC2_NC + 1, 0.f);
	z2i_.assign(FPV_REC2_NC + 1, 0.f);
	prev_u_.assign(T::width / 2 + 1, 0.f);   // chroma at the even pixels + one guard
	prev_v_.assign(T::width / 2 + 1, 0.f);
	lu_.assign(T::width / 2 + 1, 0.f);
	lv_.assign(T::width / 2 + 1, 0.f);
	ca_.assign(T::width / 2 + 1, 0.f);
	py_.assign(T::width, 0.f);
	st_.edge_jitter_ns = NAN;
	st_.snr_db = NAN;
}

// frame geometry: 720 x 576 4:4:4, or (format 2, native) 600 x 576 with Cb/Cr 300 wide
void line_decoder::setup_frame(int w, bool c422) {
	if(fr_.w == w && fr_.c422 == c422 && !fr_.y.empty()) return;
	fr_.w = w;
	fr_.h = T::height;
	fr_.c422 = c422;
	fr_.y.assign((size_t)w * T::height, 16);
	fr_.cb.assign((size_t)(c422 ? w / 2 : w) * T::height, 128);
	fr_.cr.assign(fr_.cb.size(), 128);
	rows_f1_ = rows_f2_ = 0;
}

void line_decoder::emit() {
	if(rows_f1_ > T::height / 4 && rows_f2_ > T::height / 4 && on_frame) {
		fr_.seq = ++st_.frames;
		fr_.sample_index = (uint64_t)vend_ * cfg_.in_per_video;
		on_frame(fr_);
	}
	rows_f1_ = rows_f2_ = 0;
}

void line_decoder::push(const fpv_rec_hdr &h, const uint16_t *samples) {
	if(h.line < 1 || h.line > T::lines || h.row < -1 || h.row >= T::height || h.period_q16 <= 0) {
		bad_++;
		return;
	}
	records_++;
	// lost records: the seq counts records, so the gap is the number lost
	if(have_seq_ && h.seq != last_seq_ + 1) {
		seq_gaps_++;
		uint32_t d = h.seq - last_seq_ - 1;
		st_.lines_missed += d < 0x10000u ? d : 1;   // a restart (replay loop) counts once
	} else if(have_seq_ && h.line != next_rec_line(last_line_)) {
		st_.field_resyncs++;
	}
	have_seq_ = true;
	last_seq_ = h.seq;
	// frame end: line 623, or the line number wrapped without it (record of 623 lost)
	if(last_line_ && h.line < last_line_ && (rows_f1_ || rows_f2_)) emit();
	if(last_line_ && ((last_line_ < 313 && h.line >= 313) || h.line < last_line_)) st_.vsyncs++;
	last_line_ = h.line;
	// unwrap the 32-bit sample index
	if(have_s0_ && h.s0 < last_s0_ && last_s0_ - h.s0 > 0x80000000u) s0_hi_ += (int64_t)1 << 32;
	have_s0_ = true;
	last_s0_ = h.s0;
	vbase_ = s0_hi_ + h.s0;
	vend_ = vbase_ + FPV_REC_N;
	if(vfirst_ < 0) vfirst_ = vbase_;
	raw_ = samples;   // decode_line converts only the samples it uses
	pol_ = (h.flags & FPV_RF_POL_NEG) ? -1 : 1;
	sync_ = h.sync_q4 / 16.0;
	blank_ = h.blank_q4 / 16.0;
	const double t0 = (double)vbase_ + h.t0_q16 / 65536.0;
	const double period = h.period_q16 / 65536.0;
	if(fpv_rec_fmt(h.flags) == 2) {
		const bool nat = cfg_.native;
		setup_frame(nat ? native_width : T::width, nat);
		blank_int_ = fpv_rec2_blank(h.flags, h.blank_q4);
		decode_line2(h.line, t0, period / T::line_us, samples);
	} else {
		setup_frame(T::width, false);
		decode_line(h.line, t0, period / T::line_us);
	}
	// stats (rx_stats as rx.cpp fills it, from the header)
	st_.samples = (uint64_t)(vend_ - vfirst_) * cfg_.in_per_video;
	st_.polarity = pol_;
	st_.line_lock = (h.flags & FPV_RF_LINE_LOCK) != 0;
	st_.field_lock = (h.flags & FPV_RF_FIELD_LOCK) != 0;
	st_.lines = st_.lines_hit = records_;
	st_.sync_mhz = sync_ * cfg_.unit_hz * 1e-6;
	st_.blank_mhz = blank_ * cfg_.unit_hz * 1e-6;
	st_.depth_mhz = st_.blank_mhz - st_.sync_mhz;
	st_.burst_rel = burst_avg_ / T::burst_amp;
	st_.line_us = period / cfg_.vfs_hz * 1e6;
	if(h.line == T::f2_last) emit();
}

void line_decoder::decode_line(int line, double t0, double spus) {
	const int row = pal_row_of_line(line);
	const bool burst = pal_has_burst(line);
	if(row < 0 && !burst) return;
	const double gain = (blank_ - sync_) > 1e-6 ? 1.0 / ((blank_ - sync_) / (-T::sync_level)) : 0.0;   // units -> composite
	// segment: burst start .. end of the active line (+ the chroma filters' spans). The record grid
	// is the decimated one (11.52 MS/s, rx.cpp's dec_ > 1 branch): L1 = floor(2 vfs / fsc).
	const double lsub = 2.0 * cfg_.vfs_hz / T::fsc_hz;
	const int L1 = std::min(P_ / 2, std::max(3, (int)lsub));
	const int L2 = L1 + 1;
	const int pad = L1 + L2;
	const int64_t s0 = (int64_t)std::floor(t0 + 5.0 * spus) - pad;
	const int64_t s1 = (int64_t)std::ceil(t0 + (T::active_start_us + T::width / T::pix_hz * 1e6 + 0.3) * spus) + pad;
	if(s0 < vbase_ || s1 >= vbase_ + (int64_t)FPV_REC_N) return;
	const size_t n = (size_t)(s1 - s0);
	// burst-only lines need just the burst window
	const int64_t b0 = (int64_t)std::lround(t0 + 5.85 * spus) - s0, b1 = (int64_t)std::lround(t0 + 7.6 * spus) - s0;
	const size_t nm = row >= 0 ? n : (size_t)std::max<int64_t>(0, b1);
	// SM16 -> clamped, AGC'd composite (only the segment is converted)
	wy_.resize(n);
	const float pb = (float)(pol_ * blank_), g = (float)(pol_ * gain);
	{
		const uint16_t *__restrict src = raw_ + (s0 - vbase_);
		float *__restrict y = wy_.data();
		for(size_t i = 0; i < nm; i++) {   // fpv_sm16i, branch-free so it vectorises
			const int32_t w = src[i], sg = -(w >> 15), m = w & 0x7FFF;
			y[i] = ((float)((m ^ sg) - sg) - pb) * g;
		}
	}
	// subcarrier reference: exact phase at s0 (absolute sample index), then e^{j i dth} from a table
	// (rx.cpp runs a double rotator; the difference is < 1e-6)
	if(rot_c_.size() < n) {
		const double dth = 2 * M_PI * T::fsc_hz / cfg_.vfs_hz;
		size_t m = rot_c_.size();
		rot_c_.resize(n + 64);
		rot_s_.resize(n + 64);
		for(; m < rot_c_.size(); m++) {
			rot_c_[m] = (float)std::cos(dth * (double)m);
			rot_s_[m] = (float)std::sin(dth * (double)m);
		}
	}
	long double cyc = (long double)T::fsc_hz * (long double)s0 / (long double)cfg_.vfs_hz;
	const double ph = 2 * M_PI * (double)(cyc - std::floor(cyc));
	const float c0 = (float)std::cos(ph), sn0 = (float)std::sin(ph);
	// mixed samples m = 2 y e^{-j theta}, stored re/im with P_ zeros in front (the boxcars' history)
	wc_.resize(n);
	ws_.resize(n);
	mr_.assign(n + P_, 0.f);
	mi_.assign(n + P_, 0.f);
	mix(rot_c_.data(), rot_s_.data(), wy_.data(), wc_.data(), ws_.data(), mr_.data() + P_, mi_.data() + P_, nm, c0, sn0);
	// burst phasor: mean of the mixed samples over the middle of the burst
	if(burst) {
		std::complex<double> zb = 0;
		for(int64_t i = b0; i < b1; i++) zb += std::complex<double>(mr_[P_ + i], mi_[P_ + i]);
		zb /= (double)std::max<int64_t>(1, b1 - b0);
		// V switch: the burst swings +-90 degrees from line to line. Unlike rx.cpp, the decoder only
		// sees the lines it got records for: after an even number of lines (a lost record, or the
		// 10 lines 310 -> 320 across the field sync) the burst phase is the same, so the sign comes
		// from the parity instead of the (then ~0) phase step.
		const int k = pb_line_ ? (line - pb_line_ + T::lines) % T::lines : 1;
		if(std::abs(prev_burst_) > 0 && k > 0 && k % 2 == 0 && k < 64) {
			sw_ = pb_sw_;
		} else if(std::abs(prev_burst_) > 0) {
			double d = wrap_pi(std::arg(zb) - std::arg(prev_burst_));
			sw_ = d > 0 ? -1 : 1;
		} else {
			sw_ = -sw_;
		}
		prev_burst_ = zb;
		pb_line_ = line;
		pb_sw_ = sw_;
		std::complex<double> r = zb * std::polar(1.0, -(sw_ > 0 ? 45.0 : 135.0) * M_PI / 180.0);
		ref_ = std::abs(ref_) > 0 ? 0.7 * ref_ + 0.3 * r : r;
		burst_avg_ = 0.9 * burst_avg_ + 0.1 * std::abs(zb);
	} else {
		sw_ = -sw_;
	}
	if(row < 0) return;
	const bool colour = cfg_.colour && burst_avg_ > 0.25 * T::burst_amp && std::abs(ref_) > 1e-6;
	fr_.colour = colour;
	st_.colour = colour;
	// chroma low-pass: boxcar L1 then L2 (nulls near fsc and 2 fsc), as direct sums over the zero
	// history (= rx.cpp's running sums started at 0, but vectorisable); only with colour on
	const double D = (L1 - 1) / 2.0 + (L2 - 1) / 2.0;   // z[i] belongs to sample i - D
	if(colour) {
		tr_.assign(n + P_, 0.f);
		ti_.assign(n + P_, 0.f);
		zr_.resize(n + 1);
		zi_.resize(n + 1);
		const float g1 = 1.f / L1, g2 = 1.f / L2;
		// boxcars as direct sums over the zero history (x[-1..-P_] = 0)
		boxcar(mr_.data() + P_, tr_.data() + P_, n, L1, g1);
		boxcar(mi_.data() + P_, ti_.data() + P_, n, L1, g1);
		boxcar(tr_.data() + P_, zr_.data(), n, L2, g2);
		boxcar(ti_.data() + P_, zi_.data(), n, L2, g2);
		{
			float *zr = zr_.data(), *zi = zi_.data();
			zr[n] = zr[n - 1];   // one guard sample for the interpolations below
			zi[n] = zi[n - 1];
		}
	}
	const std::complex<float> rot = colour ? std::complex<float>(std::conj(ref_) / std::abs(ref_)) : std::complex<float>(0, 0);
	const float acc_gain = colour ? (float)std::min(4.0, T::burst_amp / std::max(1e-9, burst_avg_)) : 0.f;
	// luma = video - remodulated chroma, sampled on the 720 grid
	const int W = T::width;
	uint8_t *Y = &fr_.y[(size_t)row * W], *Cb = &fr_.cb[(size_t)row * W], *Cr = &fr_.cr[(size_t)row * W];
	const double base = t0 - (double)s0 + T::active_start_us * spus;
	const double step = spus * 1e6 / T::pix_hz;
	const float *ly = wy_.data();
	if(colour) {
		// luma of every segment sample: video - Re{z e^{j theta}}, z taken D samples later (integer
		// part of D, the half sample by interpolation)
		wl_.resize(n);
		const int64_t Di = (int64_t)D;
		const float Df = (float)(D - Di);
		const size_t jz = (int64_t)n - 1 - Di > 0 ? (size_t)((int64_t)n - 1 - Di) : 0;   // q + 1 < n below jz
		const float *__restrict zr = zr_.data() + Di, *__restrict zi = zi_.data() + Di;
		const float *__restrict y = wy_.data(), *__restrict wc = wc_.data(), *__restrict ws = ws_.data();
		float *__restrict wl = wl_.data();
		for(size_t j = 0; j < jz; j++) {
			float re = zr[j] + Df * (zr[j + 1] - zr[j]);
			float im = zi[j] + Df * (zi[j + 1] - zi[j]);
			wl[j] = y[j] - (re * wc[j] - im * ws[j]);
		}
		for(size_t j = jz; j < n; j++) wl[j] = y[j];
		ly = wl_.data();
	}
	// 720-sample grid: positions in float (segment-relative, < 2^10, error ~1e-4 sample). Luma at all
	// 720 pixels; chroma (U/V, PAL-D) at the even pixels and linearly interpolated for the odd ones
	// (rx.cpp: all 720) - chroma is < 1.5 MHz wide and the JPEG is 4:2:0. Pixels outside the
	// segment (never with a sane header) are black / grey.
	const float basef = (float)base, stepf = (float)step, Dq = (float)D, swf = (float)sw_;
	const int nn = (int)n;
	int k0 = 0, k1 = W;   // pixels with 0 <= pos, i + 1 < nn and kq + 1 <= nn (zr_/zi_ have the guard sample)
	while(k0 < W && basef + (float)k0 * stepf < 0.f) k0++;
	while(k1 > k0) {
		const float pos = basef + (float)(k1 - 1) * stepf;
		if((int)pos + 1 < nn && (int)(pos + Dq) + 1 <= nn) break;
		k1--;
	}
	float *py = py_.data();
	std::fill(py, py + k0, 0.f);
	std::fill(py + k1, py + W, 0.f);
	gather_lerp(ly, py + k0, basef + (float)k0 * stepf, stepf, k1 - k0);
	to_u8(py, Y, 255.f, 0.f, W);
	const int H = W / 2;   // chroma samples 0..H (H = pixel 720, a copy of H - 1)
	float *pu = lu_.data(), *pv = lv_.data();
	std::fill(pu, pu + H + 1, 0.f);
	std::fill(pv, pv + H + 1, 0.f);
	if(colour) {
		const int j0 = (k0 + 1) / 2, j1 = (k1 + 1) / 2;
		const std::complex<float> rg = rot * acc_gain;
		gather_uv(zr_.data(), zi_.data(), pu + j0, pv + j0, basef + Dq + (float)(2 * j0) * stepf, 2.f * stepf, rg.real(), rg.imag(), swf, j1 - j0);
	}
	pu[H] = pu[H - 1];
	pv[H] = pv[H - 1];
	// PAL delay line: average with the previous line of the same field (lu_/lv_ stay unaveraged
	// for the next line)
	const bool have_prev = cfg_.pal_d && prev_row_ == row - 2;
	const float wa = have_prev ? 0.5f : 1.f, wb = have_prev ? 0.5f : 0.f;
	chroma_out(pu, prev_u_.data(), wa, wb, ca_.data(), Cb, 291.8f, H);
	chroma_out(pv, prev_v_.data(), wa, wb, ca_.data(), Cr, 207.3f, H);
	prev_u_.swap(lu_);
	prev_v_.swap(lv_);
	prev_row_ = row;
	if(row & 1) rows_f2_++; else rows_f1_++;
}

// V switch, reference and burst level from one burst phasor zb (as decode_line)
void line_decoder::burst_update(int line, std::complex<double> zb) {
	const int k = pb_line_ ? (line - pb_line_ + T::lines) % T::lines : 1;
	if(std::abs(prev_burst_) > 0 && k > 0 && k % 2 == 0 && k < 64) {
		sw_ = pb_sw_;
	} else if(std::abs(prev_burst_) > 0) {
		double d = wrap_pi(std::arg(zb) - std::arg(prev_burst_));
		sw_ = d > 0 ? -1 : 1;
	} else {
		sw_ = -sw_;
	}
	prev_burst_ = zb;
	pb_line_ = line;
	pb_sw_ = sw_;
	std::complex<double> r = zb * std::polar(1.0, -(sw_ > 0 ? 45.0 : 135.0) * M_PI / 180.0);
	ref_ = std::abs(ref_) > 0 ? 0.7 * ref_ + 0.3 * r : r;
	burst_avg_ = 0.9 * burst_avg_ + 0.1 * std::abs(zb);
}

// Format 2: the payload p is the VSPA kernel's output (fpv_rec.h). Linear in y = x - blank_int_ (raw
// Q15 units, the VSPA's rounded blank); the host's level is pol * blank_, so y_host = y + yoff.
void line_decoder::decode_line2(int line, double t0, double spus, const uint16_t *p) {
	const int row = pal_row_of_line(line);
	const bool burst = pal_has_burst(line);
	if(row < 0 && !burst) return;
	const double gain = (blank_ - sync_) > 1e-6 ? 1.0 / ((blank_ - sync_) / (-T::sync_level)) : 0.0;
	const double g = pol_ * gain;                                         // raw units -> composite
	const double yoff = (double)blank_int_ - (pol_ > 0 ? blank_ : -blank_);
	const double dth = 2 * M_PI * T::fsc_hz / cfg_.vfs_hz;
	long double cyc = (long double)T::fsc_hz * (long double)vbase_ / (long double)cfg_.vfs_hz;
	const double ph0 = 2 * M_PI * (double)(cyc - std::floor(cyc));        // subcarrier phase at r = 0
	const double tr = t0 - (double)vbase_;                                 // 0H, record-relative
	if(burst) {
		// burst phasor from the y window: mixed here (~25 samples), e^{-j dth r} from a table, the
		// line's absolute phase is one complex scalar
		static thread_local std::complex<double> tab[64];
		static thread_local double tab_dth = 0;
		if(tab_dth != dth) {
			for(int r = 0; r < 64; r++) tab[r] = std::polar(1.0, -dth * (FPV_REC2_YB_R0 + r));
			tab_dth = dth;
		}
		const int b0 = (int)(std::lround(t0 + 5.85 * spus) - vbase_), b1 = (int)(std::lround(t0 + 7.6 * spus) - vbase_);
		std::complex<double> zb = 0;
		if(b0 >= FPV_REC2_YB_R0 && b1 <= FPV_REC2_YB_R0 + 64 && b1 > b0) {
			for(int r = b0; r < b1; r++) zb += (sm16f(p[FPV_REC2_YB + r - FPV_REC2_YB_R0]) + yoff) * tab[r - FPV_REC2_YB_R0];
			zb *= std::polar(2.0 * g / (double)(b1 - b0), -ph0);
		}
		burst_update(line, zb);
	} else {
		sw_ = -sw_;
	}
	if(row < 0) return;
	const bool colour = cfg_.colour && burst_avg_ > 0.25 * T::burst_amp && std::abs(ref_) > 1e-6;
	fr_.colour = colour;
	st_.colour = colour;
	static const double SL = luma_tap_sum();
	std::complex<double> rg = 0;
	if(colour) {
		const std::complex<double> rot = std::conj(ref_) / std::abs(ref_);
		const double acc_gain = std::min(4.0, T::burst_amp / std::max(1e-9, burst_avg_));
		rg = std::polar(1.0, -ph0) * rot * (acc_gain * g);
	}
	const bool have_prev = cfg_.pal_d && prev_row_ == row - 2;
	const float wa = have_prev ? 0.5f : 1.f, wb = have_prev ? 0.5f : 0.f;
	float *pu = lu_.data(), *pv = lv_.data();
	if(fr_.w == native_width) {
		// native 11.52 MHz grid: one constant 2-tap shift per line (the line's start phase), 4:2:2
		const int NW = native_width, NH = NW / 2;
		const double st = tr + native_start_us * spus - FPV_REC2_R0;      // first pixel, in luma-array samples
		const int i0 = std::max(0, std::min(FPV_REC2_NL - NW - 1, (int)std::floor(st)));
		const float f = (float)std::min(1.0, std::max(0.0, st - i0));
		uint8_t *Y = &fr_.y[(size_t)row * NW], *Cb = &fr_.cb[(size_t)row * NH], *Cr = &fr_.cr[(size_t)row * NH];
		shift_u8(p + FPV_REC2_LUMA + i0, Y, NW, 1.f - f, f, (float)(255.0 * g), (float)(yoff * SL));
		if(colour) {
			const int j0 = std::min(FPV_REC2_NC - NH - 1, i0 / 2);
			const float fc = (float)std::min(1.0, std::max(0.0, (st - 2 * j0) * 0.5));
			shift_uv(p + FPV_REC2_ZR + j0, p + FPV_REC2_ZI + j0, pu, pv, NH, 1.f - fc, fc, (float)rg.real(), (float)rg.imag(), (float)sw_);
		} else {
			std::fill(pu, pu + NH, 0.f);
			std::fill(pv, pv + NH, 0.f);
		}
		pald_u8(pu, prev_u_.data(), wa, wb, Cb, 291.8f, NH);
		pald_u8(pv, prev_v_.data(), wa, wb, Cr, 207.3f, NH);
	} else {
		// 720 grid (card PSNR): per-pixel lerp gathers as decode_line
		const int W = T::width, H = W / 2;
		uint8_t *Y = &fr_.y[(size_t)row * W], *Cb = &fr_.cb[(size_t)row * W], *Cr = &fr_.cr[(size_t)row * W];
		const double step = spus * 1e6 / T::pix_hz;
		const double pos0 = tr + T::active_start_us * spus - FPV_REC2_R0;  // pixel 0 in luma-array samples
		sm16_to_f(p + FPV_REC2_LUMA, lum_.data(), FPV_REC2_NL, (float)g, (float)(yoff * SL));
		lum_[FPV_REC2_NL] = lum_[FPV_REC2_NL - 1];
		int k0 = 0, k1 = W;
		while(k0 < W && pos0 + k0 * step < 0) k0++;
		while(k1 > k0 && (int)(pos0 + (k1 - 1) * step) + 1 > FPV_REC2_NL) k1--;
		float *py = py_.data();
		std::fill(py, py + k0, 0.f);
		std::fill(py + k1, py + W, 0.f);
		gather_lerp(lum_.data(), py + k0, (float)(pos0 + k0 * step), (float)step, k1 - k0);
		to_u8(py, Y, 255.f, 0.f, W);
		std::fill(pu, pu + H + 1, 0.f);
		std::fill(pv, pv + H + 1, 0.f);
		if(colour) {
			sm16_to_f(p + FPV_REC2_ZR, z2r_.data(), FPV_REC2_NC, 1.f, 0.f);
			sm16_to_f(p + FPV_REC2_ZI, z2i_.data(), FPV_REC2_NC, 1.f, 0.f);
			z2r_[FPV_REC2_NC] = z2r_[FPV_REC2_NC - 1];
			z2i_[FPV_REC2_NC] = z2i_[FPV_REC2_NC - 1];
			int j0 = (k0 + 1) / 2, j1 = (k1 + 1) / 2;
			while(j1 > j0 && (int)((pos0 + 2 * (j1 - 1) * step) * 0.5) + 1 > FPV_REC2_NC) j1--;
			gather_uv(z2r_.data(), z2i_.data(), pu + j0, pv + j0, (float)((pos0 + 2 * j0 * step) * 0.5), (float)step, (float)rg.real(),
			          (float)rg.imag(), (float)sw_, j1 - j0);
		}
		pu[H] = pu[H - 1];
		pv[H] = pv[H - 1];
		chroma_out(pu, prev_u_.data(), wa, wb, ca_.data(), Cb, 291.8f, H);
		chroma_out(pv, prev_v_.data(), wa, wb, ca_.data(), Cr, 207.3f, H);
	}
	prev_u_.swap(lu_);
	prev_v_.swap(lv_);
	prev_row_ = row;
	if(row & 1) rows_f2_++; else rows_f1_++;
}

size_t record_slot_bytes(uint32_t flags) {
	switch(fpv_rec_fmt(flags)) {
	case 1: return FPV_REC_BYTES;
	case 2: return FPV_REC2_SLOT;
	default: return 0;
	}
}

// ---- record-file replay --------------------------------------------------------------------------
namespace {

class record_replay_source : public line_source {
public:
	explicit record_replay_source(const record_replay_config &c) : cfg_(c) {}
	double vfs_hz() const override { return cfg_.vfs_hz; }
	const char *kind() const override { return "records"; }
	std::string describe() const override {
		char b[512];
		snprintf(b, sizeof b, "records %s format %u vfs=%.0f%s%s", cfg_.path.c_str(), (unsigned)fmt_.load(), cfg_.vfs_hz, cfg_.realtime ? " realtime" : "",
		         cfg_.loop ? " loop" : "");
		return b;
	}
	void stats(line_source_stats &o) const override {
		o = line_source_stats();
		o.records = records_;
		o.bytes = records_ * slot_;
		o.drops = drops_;
		o.reads = reads_;
		o.eof = eof_;
	}
	bool run(std::atomic<bool> &stop, const std::function<void(const fpv_rec_hdr &, const uint16_t *)> &cb) override {
		eof_ = false;
		FILE *f = fopen(cfg_.path.c_str(), "rb");
		if(!f) {
			fprintf(stderr, "fpvrxd: records: cannot open %s\n", cfg_.path.c_str());
			return false;
		}
		struct stat st;
		fpv_rec_hdr h0;
		if(fstat(fileno(f), &st) != 0 || st.st_size < (off_t)sizeof h0 || fread(&h0, sizeof h0, 1, f) != 1) {
			fprintf(stderr, "fpvrxd: records: empty or unreadable %s\n", cfg_.path.c_str());
			fclose(f);
			return false;
		}
		// the format from the first record's flags (format 1 = 1536-B slots, format 2 = 2752-B slots)
		const size_t SB = record_slot_bytes(h0.flags);
		if(!SB || st.st_size < (off_t)SB) {
			fprintf(stderr, "fpvrxd: records: %s: unknown record format %u (flags %08x) or shorter than one record\n", cfg_.path.c_str(),
			        (unsigned)fpv_rec_fmt(h0.flags), (unsigned)h0.flags);
			fclose(f);
			return false;
		}
		slot_ = SB;
		fmt_ = fpv_rec_fmt(h0.flags);
		if(st.st_size % SB) drops_++;              // torn tail record, ignored
		const size_t B = 64;                       // records per read (~4.4 ms of video)
		std::vector<uint8_t> buf(B * SB);
		using clk = std::chrono::steady_clock;
		do {
			fseeko(f, 0, SEEK_SET);
			// pace by the records' own video clock: s0 - s0(first) (unwrapped), per pass
			bool first = true;
			uint32_t s_first = 0, s_last = 0;
			int64_t hi = 0;
			clk::time_point t0 = clk::now();
			while(!stop) {
				size_t got = fread(buf.data(), SB, B, f);
				reads_++;
				if(!got) break;
				for(size_t r = 0; r < got && !stop; r++) {
					fpv_rec_hdr h;
					memcpy(&h, &buf[r * SB], sizeof h);
					if(fpv_rec_fmt(h.flags) != fmt_) {   // a file must not mix formats: count it, skip the record
						drops_++;
						continue;
					}
					const uint16_t *s = reinterpret_cast<const uint16_t *>(&buf[r * SB + sizeof h]);
					cb(h, s);
					records_++;
					if(first) { s_first = s_last = h.s0; first = false; }
					if(h.s0 < s_last && s_last - h.s0 > 0x80000000u) hi += (int64_t)1 << 32;
					s_last = h.s0;
				}
				if(cfg_.realtime && !first) {
					double due = (double)(hi + (int64_t)s_last - (int64_t)s_first) / cfg_.vfs_hz;
					double el = std::chrono::duration<double>(clk::now() - t0).count();
					if(due > el) std::this_thread::sleep_for(std::chrono::duration<double>(due - el));
				}
			}
		} while(cfg_.loop && !stop);
		fclose(f);
		eof_ = true;
		return true;
	}

private:
	record_replay_config cfg_;
	std::atomic<uint64_t> records_{ 0 }, drops_{ 0 }, reads_{ 0 };
	std::atomic<bool> eof_{ false };
	std::atomic<size_t> slot_{ FPV_REC_BYTES };
	std::atomic<uint32_t> fmt_{ 1 };
};

} // namespace

line_source *make_record_replay_source(const record_replay_config &cfg) { return new record_replay_source(cfg); }

double card_psnr(const frame_out &f, double in_fs, double *cb, double *cr, int loop_frames) {
	int fn = (int)(f.sample_index / (in_fs * T::frame_s)) - 1;
	if(loop_frames > 0) fn = ((fn % loop_frames) + loop_frames) % loop_frames;
	yuv_image ref;
	std::vector<uint8_t> RY, RCb, RCr;
	double best = -1;
	for(int d = -1; d <= 1; d++) {
		int g = fn + d;
		if(loop_frames > 0) g = ((g % loop_frames) + loop_frames) % loop_frames;
		make_test_pattern(ref, g);
		yuv_to_ycc8(ref, RY, RCb, RCr);
		double p = psnr_u8(RY, f.y, T::width, T::height, 16, 0, 704, 576);
		if(p > best) {
			best = p;
			if(cb) *cb = psnr_u8(RCb, f.cb, T::width, T::height, 16, 0, 704, 384);
			if(cr) *cr = psnr_u8(RCr, f.cr, T::width, T::height, 16, 0, 704, 384);
		}
	}
	return best;
}

// ---- ideal records from the test card ------------------------------------------------------------
void synth_records(int frames, double vfs, double dev_pp_hz, int polarity,
                   const std::function<void(const fpv_rec_hdr &, const uint16_t *)> &cb) {
	const int pol = polarity < 0 ? -1 : 1;
	const double unit_hz = vfs / 32768;                             // Q15 dphi/pi at 2 vfs: (x/32768) pi / 2pi * 2 vfs
	const double k = dev_pp_hz / (1.0 - T::sync_level) / unit_hz;   // composite unit -> Q15 (fm_modulator)
	const double mid = 0.5 * (1.0 + T::sync_level);
	const double spl = T::line_us * 1e-6 * vfs;                     // samples per line
	const size_t total = (size_t)std::ceil((frames * T::lines + 2) * spl) + FPV_REC_N;
	std::vector<float> comp(total);
	composite_gen gen(vfs);
	gen.generate(comp.data(), total);
	auto q15 = [&](double v) {   // raw discriminator word, SM16
		long x = std::lround(pol * k * (v - mid));
		x = std::max(-32767L, std::min(32767L, x));
		return (uint16_t)(x < 0 ? 0x8000u | (uint32_t)-x : (uint32_t)x);
	};
	uint16_t s[FPV_REC_N];
	fpv_rec_hdr h;
	memset(&h, 0, sizeof h);
	uint32_t seq = 0;
	for(int64_t g = 1; g < (int64_t)frames * T::lines; g++) {
		const int line = (int)(g % T::lines) + 1;
		const int row = pal_row_of_line(line);
		if(row < 0 && !pal_has_burst(line)) continue;
		const double t0h = g * spl;
		const int64_t s0 = (int64_t)std::floor(t0h) - FPV_REC_PRE;
		for(int i = 0; i < FPV_REC_N; i++) s[i] = q15(comp[(size_t)(s0 + i)]);
		h.seq = ++seq;
		h.line = (uint16_t)line;
		h.row = (int16_t)row;
		h.flags = FPV_RF_LINE_LOCK | FPV_RF_FIELD_LOCK | (pal_has_burst(line) ? FPV_RF_BURST : 0) | (pol < 0 ? FPV_RF_POL_NEG : 0) |
		          ((uint32_t)(g / T::lines) << FPV_RF_FRAME_SHIFT);
		h.s0 = (uint32_t)s0;
		h.t0_q16 = (int32_t)std::lround((t0h - s0) * 65536.0);
		h.period_q16 = (int32_t)std::lround(spl * 65536.0);
		h.sync_q4 = (int32_t)std::lround(16 * k * (T::sync_level - mid));
		h.blank_q4 = (int32_t)std::lround(16 * k * (0.0 - mid));
		cb(h, s);
	}
}

} // namespace fpvrx
