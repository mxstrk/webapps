// SPDX-License-Identifier: MPL-2.0
// fpvrxd VSPA path, host side (see consumer.h). decode_line() below is src/rx.cpp's with
// the member names of this class; the record replaces the receiver's video buffer.
#include "consumer.h"
#include "../../src/pal.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace fpvrx {

using T = pal_timing;

namespace {
inline double wrap_pi(double a) {
	while(a > M_PI) a -= 2 * M_PI;
	while(a < -M_PI) a += 2 * M_PI;
	return a;
}
} // namespace

line_consumer::line_consumer(double vfs_hz, uint32_t in_per_video, bool colour, bool pal_d)
	: vfs_(vfs_hz), ipv_(in_per_video), colour_cfg_(colour), pal_d_(pal_d) {
	fr_.w = T::width;
	fr_.h = T::height;
	fr_.y.assign((size_t)T::width * T::height, 16);
	fr_.cb.assign(fr_.y.size(), 128);
	fr_.cr.assign(fr_.y.size(), 128);
	prev_u_.assign(T::width, 0.f);
	prev_v_.assign(T::width, 0.f);
	lu_.assign(T::width, 0.f);
	lv_.assign(T::width, 0.f);
}

void line_consumer::push(const fpv_rec_hdr &h, const uint16_t *samples) {
	records++;
	if(have_seq_ && h.seq != last_seq_ + 1) seq_gaps++;
	have_seq_ = true;
	last_seq_ = h.seq;
	// unwrap the 32-bit sample index
	if(have_s0_ && h.s0 < last_s0_ && last_s0_ - h.s0 > 0x80000000u) s0_hi_ += (int64_t)1 << 32;
	have_s0_ = true;
	last_s0_ = h.s0;
	vbase_ = s0_hi_ + h.s0;
	vbuf_.resize(FPV_REC_N);
	for(int k = 0; k < FPV_REC_N; k++) vbuf_[k] = (float)fpv_sm16i(samples[k]);   // SM16 -> int on the host
	pol_ = (h.flags & FPV_RF_POL_NEG) ? -1 : 1;
	sync_ = h.sync_q4 / 16.0;
	blank_ = h.blank_q4 / 16.0;
	const double t0 = (double)vbase_ + h.t0_q16 / 65536.0;
	const double period = h.period_q16 / 65536.0;
	decode_line(h.line, t0, period / T::line_us);
	if(h.line == T::f2_last) {
		if(rows_f1_ > T::height / 4 && rows_f2_ > T::height / 4 && on_frame) {
			fr_.seq = ++frames_;
			fr_.sample_index = (uint64_t)(vbase_ + FPV_REC_N) * ipv_;
			on_frame(fr_);
		}
		rows_f1_ = rows_f2_ = 0;
	}
}

void line_consumer::decode_line(int line, double t0, double spus) {
	const int row = pal_row_of_line(line);
	const bool burst = pal_has_burst(line);
	if(row < 0 && !burst) return;
	const double gain = (blank_ - sync_) > 1e-6 ? 1.0 / ((blank_ - sync_) / (-T::sync_level)) : 0.0;   // MHz -> units
	// segment: burst start .. end of the active line (+ the chroma filters' spans)
	// at the decimated rate (12.5 MS/s: 2 vfs/fsc = 5.64) the shorter pair 5/6 measures better than
	// the rounded 6/7 (bench, 30 dB CNR: Cb 31.1 vs 30.5 dB, Cr 32.9 vs 32.2 dB)
	const double lsub = 2.0 * vfs_ / T::fsc_hz;
	const int L1 = std::max(3, true ? (int)lsub : (int)std::lround(lsub));
	const int L2 = L1 + 1;
	const int pad = L1 + L2;
	const int64_t s0 = (int64_t)std::floor(t0 + 5.0 * spus) - pad;
	const int64_t s1 = (int64_t)std::ceil(t0 + (T::active_start_us + T::width / T::pix_hz * 1e6 + 0.3) * spus) + pad;
	if(s0 < (int64_t)vbase_ || s1 >= (int64_t)(vbase_ + vbuf_.size())) return;
	const size_t n = (size_t)(s1 - s0);
	wy_.resize(n);
	wm_.resize(n);
	wz_.resize(n);
	wc_.resize(n);
	ws_.resize(n);
	const float pb = (float)(pol_ * blank_), g = (float)(pol_ * gain);
	const float *src = vbuf_.data() + (s0 - (int64_t)vbase_);
	for(size_t i = 0; i < n; i++) wy_[i] = (src[i] - pb) * g;
	// subcarrier reference from the absolute sample index (exact phase at s0, then a rotator)
	long double cyc = (long double)T::fsc_hz * (long double)s0 / (long double)vfs_;
	double ph = 2 * M_PI * (double)(cyc - std::floor(cyc));
	double c = std::cos(ph), s = std::sin(ph);
	const double dth = 2 * M_PI * T::fsc_hz / vfs_, cd = std::cos(dth), sd = std::sin(dth);
	for(size_t i = 0; i < n; i++) {
		wc_[i] = (float)c;
		ws_[i] = (float)s;
		wm_[i] = std::complex<float>(2.f * wy_[i] * (float)c, -2.f * wy_[i] * (float)s);
		double c2 = c * cd - s * sd;
		s = s * cd + c * sd;
		c = c2;
	}
	// burst phasor: mean of the mixed samples over the middle of the burst
	if(burst) {
		std::complex<double> zb = 0;
		int64_t b0 = (int64_t)std::lround(t0 + 5.85 * spus) - s0, b1 = (int64_t)std::lround(t0 + 7.6 * spus) - s0;
		for(int64_t i = b0; i < b1; i++) zb += std::complex<double>(wm_[i]);
		zb /= (double)std::max<int64_t>(1, b1 - b0);
		// V switch: the burst swings +-90 degrees from line to line (45 / 135 degrees around +U... )
		if(std::abs(prev_burst_) > 0) {
			double d = wrap_pi(std::arg(zb) - std::arg(prev_burst_));
			sw_ = d > 0 ? -1 : 1;
		} else {
			sw_ = -sw_;
		}
		prev_burst_ = zb;
		std::complex<double> r = zb * std::polar(1.0, -(sw_ > 0 ? 45.0 : 135.0) * M_PI / 180.0);
		ref_ = std::abs(ref_) > 0 ? 0.7 * ref_ + 0.3 * r : r;
		burst_avg_ = 0.9 * burst_avg_ + 0.1 * std::abs(zb);
	} else {
		sw_ = -sw_;
	}
	if(row < 0) return;
	const bool colour = colour_cfg_ && burst_avg_ > 0.25 * T::burst_amp && std::abs(ref_) > 1e-6;
	fr_.colour = colour;
	// chroma low-pass: boxcar L1 then L2 (nulls near fsc and 2 fsc)
	{
		std::complex<float> acc = 0;
		wt_.resize(n);
		const float g1 = 1.f / L1, g2 = 1.f / L2;
		for(size_t i = 0; i < n; i++) {
			acc += wm_[i];
			if(i >= (size_t)L1) acc -= wm_[i - L1];
			wt_[i] = acc * g1;
		}
		acc = 0;
		for(size_t i = 0; i < n; i++) {
			acc += wt_[i];
			if(i >= (size_t)L2) acc -= wt_[i - L2];
			wz_[i] = acc * g2;
		}
	}
	// wz_[i] belongs to sample i - D (D = the two boxcars' delay)
	const double D = (L1 - 1) / 2.0 + (L2 - 1) / 2.0;
	std::complex<float> rot = colour ? std::complex<float>(std::conj(ref_) / std::abs(ref_)) : std::complex<float>(0, 0);
	const float acc_gain = colour ? (float)std::min(4.0, T::burst_amp / std::max(1e-9, burst_avg_)) : 0.f;
	// luma = video - remodulated chroma, sampled on the 720 grid
	const int W = T::width;
	uint8_t *Y = &fr_.y[(size_t)row * W], *Cb = &fr_.cb[(size_t)row * W], *Cr = &fr_.cr[(size_t)row * W];
	const double base = t0 - (double)s0 + T::active_start_us * spus;
	const double step = spus * 1e6 / T::pix_hz;
	// luma of every segment sample: video - Re{z e^{j theta}}, z taken D samples later (integer
	// part of D here, the half sample by interpolation, as zc() does); no bounds test inside
	// the loop, so it vectorises
	const float *ly = wy_.data();
	if(colour) {
		wl_.resize(n);
		const int64_t Di = (int64_t)D;
		const float Df = (float)(D - Di);
		const size_t jz = (int64_t)n - 1 - Di > 0 ? (size_t)((int64_t)n - 1 - Di) : 0;   // q + 1 < n below jz
		const float *zr = reinterpret_cast<const float *>(wz_.data());
		for(size_t j = 0; j < jz; j++) {
			size_t q = j + (size_t)Di;
			float re = zr[2 * q] + Df * (zr[2 * q + 2] - zr[2 * q]);
			float im = zr[2 * q + 1] + Df * (zr[2 * q + 3] - zr[2 * q + 1]);
			wl_[j] = wy_[j] - (re * wc_[j] - im * ws_[j]);
		}
		for(size_t j = jz; j < n; j++) wl_[j] = wy_[j];
		ly = wl_.data();
	}
	// 720-sample grid: positions in float (segment-relative, < 2^10, error ~1e-4 sample)
	const std::complex<float> rg = rot * acc_gain;
	const float basef = (float)base, stepf = (float)step, Dq = (float)D, swf = (float)sw_;
	const int nn = (int)n;
	float *__restrict pu = lu_.data(), *__restrict pv = lv_.data();
	const std::complex<float> *__restrict zz = wz_.data();
	for(int k = 0; k < W; k++) {
		float pos = basef + (float)k * stepf;
		int i = (int)pos;
		float f = pos - (float)i;
		if(pos < 0.f || i + 1 >= nn) { pu[k] = pv[k] = 0; Y[k] = 0; continue; }
		float yv = ly[i] + f * (ly[i + 1] - ly[i]);
		float u = 0, v = 0;
		if(colour) {
			float q = pos + Dq;
			int kq = (int)q;
			float fq = q - (float)kq;
			std::complex<float> z = kq + 1 < nn ? zz[kq] + fq * (zz[kq + 1] - zz[kq]) : std::complex<float>(0, 0);
			z *= rg;   // z = sV - jU
			u = -z.imag();
			v = swf * z.real();
		}
		pu[k] = u;
		pv[k] = v;
		Y[k] = (uint8_t)std::min(255.f, std::max(0.f, 255.f * yv + 0.5f));
	}
	// PAL delay line: average with the previous line of the same field (weights instead of a
	// branch, so the loop vectorises; lu_/lv_ stay unaveraged for the next line)
	const bool have_prev = pal_d_ && prev_row_ == row - 2;
	const float wa = have_prev ? 0.5f : 1.f, wb = have_prev ? 0.5f : 0.f;
	{
		// local restrict pointers: the uint8_t stores could alias the vectors' own pointers
		const float *__restrict pu = lu_.data(), *__restrict pv = lv_.data();
		const float *__restrict qu = prev_u_.data(), *__restrict qv = prev_v_.data();
		uint8_t *__restrict cb = Cb, *__restrict cr = Cr;
		for(int k = 0; k < W; k++) {
			float u = wa * pu[k] + wb * qu[k], v = wa * pv[k] + wb * qv[k];
			cb[k] = (uint8_t)std::min(255.f, std::max(0.f, 128.f + 291.8f * u + 0.5f));
			cr[k] = (uint8_t)std::min(255.f, std::max(0.f, 128.f + 207.3f * v + 0.5f));
		}
	}
	prev_u_.swap(lu_);
	prev_v_.swap(lv_);
	prev_row_ = row;
	if(row & 1) rows_f2_++; else rows_f1_++;
}

} // namespace fpvrx
