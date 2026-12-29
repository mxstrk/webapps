// SPDX-License-Identifier: MPL-2.0
// fpvrxd VSPA path, host side: line records (vspa/common/fpv_rec.h) -> PAL colour decode -> frames.
// The per-line colour decode is src/rx.cpp's decode_line() applied to the record's samples
// with the record's 0H, period and levels; frame assembly as rx.cpp (rows of both fields, emit at line 623).
#pragma once

#include "../../src/rx.h"
extern "C" {
#include "../common/fpv_rec.h"
}

#include <complex>
#include <functional>
#include <vector>

namespace fpvrx {

class line_consumer {
public:
	explicit line_consumer(double vfs_hz = 11.52e6, uint32_t in_per_video = 8, bool colour = true, bool pal_d = true);
	void push(const fpv_rec_hdr &h, const uint16_t *samples);  // FPV_REC_N samples, SM16 (the wire format)
	std::function<void(const frame_out &)> on_frame;
	uint64_t records = 0, seq_gaps = 0;

private:
	void decode_line(int line, double t0, double spus);
	double vfs_;
	uint32_t ipv_;
	bool colour_cfg_, pal_d_;
	// current record as the "video buffer"
	std::vector<float> vbuf_;
	int64_t vbase_ = 0;
	uint32_t last_s0_ = 0;
	int64_t s0_hi_ = 0;
	bool have_s0_ = false, have_seq_ = false;
	uint32_t last_seq_ = 0;
	int pol_ = 1;
	double sync_ = 0, blank_ = 0;
	// colour state (rx.cpp)
	std::complex<double> ref_{0, 0}, prev_burst_{0, 0};
	int sw_ = 1;
	double burst_avg_ = 0;
	std::vector<float> lu_, lv_, prev_u_, prev_v_;
	int prev_row_ = -10;
	std::vector<float> wy_, wc_, ws_, wl_;
	std::vector<std::complex<float>> wm_, wz_, wt_;
	frame_out fr_;
	int rows_f1_ = 0, rows_f2_ = 0;
	uint64_t frames_ = 0;
};

} // namespace fpvrx
