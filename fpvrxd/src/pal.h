// SPDX-License-Identifier: MPL-2.0
// fpvrxd: PAL-B/G timing, the test pattern, composite synthesis and the FM modulator (the
// transmit half: what an analog 5.8/2.4 GHz FPV VTX puts on the air, built in software so
// the receiver can be proven on one board without a VTX).
//
// Units: composite video is normalised so that blanking = 0, peak white = 1 and the sync tip
// = -0.3/0.7 (the 0.7 V / 0.3 V split of a 1 V p-p signal). Chroma is U = 0.493 (B - Y),
// V = 0.877 (R - Y) in the same units. Time inside a line is counted in microseconds from 0H,
// the 50 % point of the falling edge of the line sync.
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace fpvrx {

// ITU-R BT.470 / BT.1700 PAL-B/G, the parts both ends need
struct pal_timing {
	static constexpr double line_us = 64.0;
	static constexpr int lines = 625;
	static constexpr double frame_s = 0.04;
	static constexpr double fsc_hz = 4433618.75;        // colour subcarrier
	static constexpr double hsync_us = 4.7;
	static constexpr double eq_us = 2.35;               // equalising pulse
	static constexpr double broad_us = 27.3;            // broad (field sync) pulse
	static constexpr double burst_start_us = 5.6;
	static constexpr double burst_cycles = 10.0;
	static constexpr double burst_amp = 0.15 / 0.7;     // burst peak amplitude (0.3 V p-p)
	static constexpr double sync_level = -0.3 / 0.7;
	static constexpr int width = 720;                   // ITU-R BT.601 sampling grid
	static constexpr int height = 576;
	static constexpr double pix_hz = 13.5e6;
	static constexpr double active_start_us = 132.0 / 13.5;   // 0H -> first of the 720 samples
	// active picture lines: field 1 = 23..310 (23 second half only), field 2 = 336..623 (623 first half only)
	static constexpr int f1_first = 23, f1_last = 310, f2_first = 336, f2_last = 623;
};

// frame row (0..575) of a line number (1..625), -1 outside the picture
int pal_row_of_line(int line);
// sync structure: the pulse that starts each half line (0 = first half, 1 = second half)
enum pulse_kind { PULSE_NONE = 0, PULSE_H, PULSE_EQ, PULSE_BROAD };
pulse_kind pal_pulse(int line, int half);
bool pal_has_burst(int line);

// planar float image, U/V as above (not offset)
struct yuv_image {
	int w = 0, h = 0;
	std::vector<float> y, u, v;
	void resize(int W, int H);
};

// the test card: 75 % EBU colour bars (top), a grey ramp, a white box that moves one step per
// frame and a two-digit frame counter (bottom). frame_no drives the moving parts.
void make_test_pattern(yuv_image &img, int frame_no);
// 8-bit JFIF YCbCr (full range) of a yuv_image (for comparisons and JPEG)
void yuv_to_ycc8(const yuv_image &img, std::vector<uint8_t> &Y, std::vector<uint8_t> &Cb, std::vector<uint8_t> &Cr);

// continuous PAL composite at fs: frames come from a provider (called once per frame with the
// frame number). Interlace, field sync, burst with the PAL V switch and the 8-field subcarrier
// sequence follow from the absolute sample counter, so the stream is seamless.
class composite_gen {
public:
	explicit composite_gen(double fs_hz);
	using provider = void (*)(yuv_image &img, int frame_no, void *ctx);
	void set_provider(provider p, void *ctx) { prov_ = p; ctx_ = ctx; }
	void generate(float *out, size_t n);
	uint64_t sample_index() const { return n_; }
	double fs() const { return fs_; }

private:
	void start_line();
	double fs_;
	uint64_t n_ = 0;
	provider prov_ = nullptr;
	void *ctx_ = nullptr;
	yuv_image img_;
	int frame_ = -1;
	// per-line state
	uint64_t gline_ = 0;            // global line counter
	uint64_t line_start_n_ = 0;     // first sample index whose time lies in this line
	double line_t0_s_ = 0;          // absolute time of 0H of this line
	int line_ = 1;                  // 1..625
	int sw_ = 1;                    // PAL V switch of this line
};

// FM modulator: composite (normalised) -> cs16 IQ. f = f_offset + dev_hz_per_unit * (v - mid),
// mid = the centre of the sync tip .. peak white range, so the deviation is symmetric.
class fm_modulator {
public:
	fm_modulator(double fs_hz, double dev_pp_hz, double f_offset_hz = 0.0, float amplitude = 0.7f);
	void run(const float *comp, int16_t *iq, size_t n);
	double dev_pp_hz() const { return dev_pp_; }

private:
	double fs_, dev_pp_, f_off_;
	float amp_;
	double k_, mid_;
	uint32_t phase_ = 0;            // 32-bit phase accumulator (cycles * 2^32)
	std::vector<int16_t> lut_;       // 2^14 entries of cos, sin interleaved
};

} // namespace fpvrx
