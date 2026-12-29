// SPDX-License-Identifier: MPL-2.0
// fpvrxd: PAL test pattern, composite synthesis, FM modulator (see pal.h)
#include "pal.h"

#include <algorithm>
#include <cmath>

namespace fpvrx {

using T = pal_timing;

int pal_row_of_line(int line) {
	if(line >= T::f1_first && line <= T::f1_last) return 2 * (line - T::f1_first);
	if(line >= T::f2_first && line <= T::f2_last) return 2 * (line - T::f2_first) + 1;
	return -1;
}

// BT.470 625-line field sync: lines 1-2 broad/broad, 3 broad/eq, 4-5 eq/eq, 311-312 eq/eq,
// 313 eq/broad, 314-315 broad/broad, 316-317 eq/eq, 318 eq/-, 623 H/eq, 624-625 eq/eq
pulse_kind pal_pulse(int line, int half) {
	if(line == 1 || line == 2) return PULSE_BROAD;
	if(line == 3) return half ? PULSE_EQ : PULSE_BROAD;
	if(line == 4 || line == 5) return PULSE_EQ;
	if(line == 311 || line == 312) return PULSE_EQ;
	if(line == 313) return half ? PULSE_BROAD : PULSE_EQ;
	if(line == 314 || line == 315) return PULSE_BROAD;
	if(line == 316 || line == 317) return PULSE_EQ;
	if(line == 318) return half ? PULSE_NONE : PULSE_EQ;
	if(line == 623) return half ? PULSE_EQ : PULSE_H;
	if(line == 624 || line == 625) return PULSE_EQ;
	return half ? PULSE_NONE : PULSE_H;
}

bool pal_has_burst(int line) { return (line >= 7 && line <= 310) || (line >= 320 && line <= 622); }

void yuv_image::resize(int W, int H) {
	w = W;
	h = H;
	y.assign((size_t)W * H, 0.f);
	u.assign((size_t)W * H, 0.f);
	v.assign((size_t)W * H, 0.f);
}

namespace {

void put_rgb(yuv_image &img, int x, int y, float r, float g, float b) {
	if(x < 0 || y < 0 || x >= img.w || y >= img.h) return;
	float Y = 0.299f * r + 0.587f * g + 0.114f * b;
	size_t i = (size_t)y * img.w + x;
	img.y[i] = Y;
	img.u[i] = 0.493f * (b - Y);
	img.v[i] = 0.877f * (r - Y);
}

void fill_rect(yuv_image &img, int x0, int y0, int w, int h, float r, float g, float b) {
	for(int y = y0; y < y0 + h; y++)
		for(int x = x0; x < x0 + w; x++) put_rgb(img, x, y, r, g, b);
}

// seven-segment digit, segments a..g
void draw_digit(yuv_image &img, int x0, int y0, int d, float r, float g, float b) {
	static const uint8_t seg[10] = {0x3f, 0x06, 0x5b, 0x4f, 0x66, 0x6d, 0x7d, 0x07, 0x7f, 0x6f};
	const int W = 36, H = 60, t = 7;
	uint8_t s = seg[d % 10];
	if(s & 0x01) fill_rect(img, x0, y0, W, t, r, g, b);                       // a
	if(s & 0x02) fill_rect(img, x0 + W - t, y0, t, H / 2, r, g, b);           // b
	if(s & 0x04) fill_rect(img, x0 + W - t, y0 + H / 2, t, H / 2, r, g, b);   // c
	if(s & 0x08) fill_rect(img, x0, y0 + H - t, W, t, r, g, b);               // d
	if(s & 0x10) fill_rect(img, x0, y0 + H / 2, t, H / 2, r, g, b);           // e
	if(s & 0x20) fill_rect(img, x0, y0, t, H / 2, r, g, b);                   // f
	if(s & 0x40) fill_rect(img, x0, y0 + H / 2 - t / 2, W, t, r, g, b);       // g
}

// [1 2 1]/4 twice along each row: keeps the bar edges inside the video band
void soften_rows(std::vector<float> &p, int w, int h) {
	std::vector<float> tmp(w);
	for(int pass = 0; pass < 2; pass++) {
		for(int y = 0; y < h; y++) {
			float *r = &p[(size_t)y * w];
			for(int x = 0; x < w; x++) {
				float a = r[std::max(0, x - 1)], b = r[x], c = r[std::min(w - 1, x + 1)];
				tmp[x] = 0.25f * a + 0.5f * b + 0.25f * c;
			}
			std::copy(tmp.begin(), tmp.end(), r);
		}
	}
}

} // namespace

void make_test_pattern(yuv_image &img, int frame_no) {
	const int W = T::width, H = T::height;
	if(img.w != W || img.h != H) img.resize(W, H);
	std::fill(img.y.begin(), img.y.end(), 0.f);
	std::fill(img.u.begin(), img.u.end(), 0.f);
	std::fill(img.v.begin(), img.v.end(), 0.f);
	// EBU 100/0/75/0 bars between x = 8 and 712 (the edges of the 720 grid stay black)
	static const float bars[8][3] = {{1, 1, 1}, {.75f, .75f, 0}, {0, .75f, .75f}, {0, .75f, 0},
	                                 {.75f, 0, .75f}, {.75f, 0, 0}, {0, 0, .75f}, {0, 0, 0}};
	const int x0 = 8, bw = 88;
	for(int k = 0; k < 8; k++) fill_rect(img, x0 + k * bw, 0, bw, 384, bars[k][0], bars[k][1], bars[k][2]);
	for(int x = x0; x < x0 + 8 * bw; x++) {
		float g = (float)(x - x0) / (8 * bw - 1);
		fill_rect(img, x, 384, 1, 64, g, g, g);
	}
	// moving box (one step of 8 px per frame) and the frame counter mod 100
	int span = 8 * bw - 64 - 120;
	int bx = x0 + (frame_no * 8) % span;
	fill_rect(img, bx, 480, 64, 64, 1, 1, 1);
	int fn = ((frame_no % 100) + 100) % 100;
	draw_digit(img, x0 + 8 * bw - 100, 476, fn / 10, 1, 1, 0);
	draw_digit(img, x0 + 8 * bw - 52, 476, fn % 10, 1, 1, 0);
	soften_rows(img.y, W, H);
	soften_rows(img.u, W, H);
	soften_rows(img.v, W, H);
}

void yuv_to_ycc8(const yuv_image &img, std::vector<uint8_t> &Y, std::vector<uint8_t> &Cb, std::vector<uint8_t> &Cr) {
	size_t n = (size_t)img.w * img.h;
	Y.resize(n);
	Cb.resize(n);
	Cr.resize(n);
	auto c8 = [](float f) { return (uint8_t)std::min(255.f, std::max(0.f, f + 0.5f)); };
	for(size_t i = 0; i < n; i++) {
		Y[i] = c8(255.f * img.y[i]);
		Cb[i] = c8(128.f + 291.8f * img.u[i]);   // 0.564 (B-Y) * 255, U = 0.493 (B-Y)
		Cr[i] = c8(128.f + 207.3f * img.v[i]);   // 0.713 (R-Y) * 255, V = 0.877 (R-Y)
	}
}

// ---------------------------------------------------------------- composite generator

composite_gen::composite_gen(double fs_hz) : fs_(fs_hz) {}

void composite_gen::start_line() {
	line_ = (int)(gline_ % T::lines) + 1;
	int frame = (int)(gline_ / T::lines);
	if(frame != frame_) {
		frame_ = frame;
		if(prov_) prov_(img_, frame, ctx_);
		else make_test_pattern(img_, frame);
	}
	sw_ = (gline_ % 2 == 0) ? 1 : -1;
	line_t0_s_ = (double)gline_ * T::line_us * 1e-6;
	line_start_n_ = (uint64_t)std::ceil(line_t0_s_ * fs_ - 1e-9);
}

void composite_gen::generate(float *out, size_t n) {
	if(frame_ < 0) start_line();
	const double us_per_sample = 1e6 / fs_;
	const double burst_end = T::burst_start_us + T::burst_cycles / T::fsc_hz * 1e6;
	const float A = (float)(T::burst_amp / std::sqrt(2.0));
	const double dth = 2.0 * M_PI * T::fsc_hz / fs_;
	const double cd = std::cos(dth), sd = std::sin(dth);
	const int W = img_.w;
	size_t i = 0;
	while(i < n) {
		// one line (or the rest of it) per pass: exact subcarrier phase at the first sample
		double x_us = ((double)n_ / fs_ - line_t0_s_) * 1e6;
		if(x_us >= T::line_us) {
			gline_++;
			start_line();
			continue;
		}
		long double cyc = (long double)T::fsc_hz * (long double)n_ / (long double)fs_;
		double ph = 2.0 * M_PI * (double)(cyc - std::floor(cyc));
		double c = std::cos(ph), s = std::sin(ph);
		const int row = pal_row_of_line(line_);
		const bool burst = pal_has_burst(line_);
		pulse_kind p0 = pal_pulse(line_, 0), p1 = pal_pulse(line_, 1);
		auto low_in = [](pulse_kind k, double xh) {
			return (k == PULSE_H && xh < T::hsync_us) || (k == PULSE_EQ && xh < T::eq_us) || (k == PULSE_BROAD && xh < T::broad_us);
		};
		for(; i < n && x_us < T::line_us; i++, n_++, x_us += us_per_sample) {
			const int half = x_us >= 32.0;
			const double xh = half ? x_us - 32.0 : x_us;
			float v = 0.f;
			if(low_in(half ? p1 : p0, xh)) {
				v = (float)T::sync_level;
			} else {
				if(burst && x_us >= T::burst_start_us && x_us < burst_end) v = A * (float)(-s + sw_ * c);
				bool act = row >= 0 && !(line_ == T::f1_first && !half) && !(line_ == T::f2_last && half);
				if(act) {
					double px = (x_us - T::active_start_us) * T::pix_hz * 1e-6;
					if(px >= 0 && px < W - 1) {
						int k = (int)px;
						float f = (float)(px - k);
						size_t b = (size_t)row * W + k;
						float Y = img_.y[b] + f * (img_.y[b + 1] - img_.y[b]);
						float U = img_.u[b] + f * (img_.u[b + 1] - img_.u[b]);
						float V = img_.v[b] + f * (img_.v[b + 1] - img_.v[b]);
						v = Y + U * (float)s + sw_ * V * (float)c;
					}
				}
			}
			out[i] = v;
			double c2 = c * cd - s * sd;
			s = s * cd + c * sd;
			c = c2;
		}
	}
}

// ---------------------------------------------------------------- FM modulator

fm_modulator::fm_modulator(double fs_hz, double dev_pp_hz, double f_offset_hz, float amplitude)
    : fs_(fs_hz), dev_pp_(dev_pp_hz), f_off_(f_offset_hz), amp_(amplitude) {
	k_ = dev_pp_hz / (1.0 - T::sync_level);
	mid_ = 0.5 * (1.0 + T::sync_level);
	const int N = 1 << 14;
	lut_.resize(2 * N);
	for(int i = 0; i < N; i++) {
		double a = 2.0 * M_PI * i / N;
		lut_[2 * i] = (int16_t)std::lround(32767.0 * amp_ * std::cos(a));
		lut_[2 * i + 1] = (int16_t)std::lround(32767.0 * amp_ * std::sin(a));
	}
}

void fm_modulator::run(const float *comp, int16_t *iq, size_t n) {
	const double scale = 4294967296.0 / fs_;
	const double base = f_off_ - k_ * mid_;
	for(size_t i = 0; i < n; i++) {
		double f = base + k_ * comp[i];
		phase_ += (uint32_t)(int32_t)std::lround(f * scale);
		uint32_t idx = phase_ >> 18;
		iq[2 * i] = lut_[2 * idx];
		iq[2 * i + 1] = lut_[2 * idx + 1];
	}
}

} // namespace fpvrx
