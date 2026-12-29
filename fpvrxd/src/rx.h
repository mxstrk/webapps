// SPDX-License-Identifier: MPL-2.0
// fpvrxd: the receiver - cs16 IQ in, decoded PAL frames out.
//
//   IQ -> [NCO] -> FM discriminator (MHz) -> video low-pass -> sync slicer (edges, pulse widths)
//      -> line PLL (flywheel on the 0H edges) -> field sync from the broad pulses
//      -> per line: clamp + AGC from sync tip / back porch, burst phasor, PAL V-switch,
//         chroma demod (boxcar pair), luma = video - remodulated chroma, 720-px resample
//      -> frame (8-bit YCbCr 4:4:4) when field 2 ends
//
// Everything is driven by the absolute sample index of the stream; push() may be called with
// any block size. Not thread-safe: one thread pushes. on_frame runs on that thread, or with
// rx_config::pipeline on a worker thread while that thread is blocked inside push().
#pragma once

#include <complex>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace fpvrx {

struct rx_config {
	double fs_hz = 25e6;
	double nco_hz = 0;          // the signal sits at +nco_hz in the IQ (mixed down first)
	int polarity = 0;           // 0 = auto (sync tip found from the pulse widths), +1 / -1 forced
	bool colour = true;
	bool pal_d = true;          // average U/V with the previous line of the field (PAL delay line)
	double video_bw_hz = 5.5e6; // video low-pass after the discriminator
	bool dc_block = true;       // remove the receiver's DC/LO-leak spur (block mean, smoothed) before the discriminator
	bool pipeline = false;      // two threads: push() demodulates block N while a worker slices and
	                            // decodes block N-1 (frames come one push later; push(nullptr, 0) flushes)
};

struct frame_out {
	int w = 0, h = 0;
	std::vector<uint8_t> y, cb, cr;   // JFIF full range, 4:4:4 (c422: Cb/Cr (w / 2) x h)
	bool c422 = false;
	uint64_t seq = 0;
	uint64_t sample_index = 0;        // stream position at the end of the frame
	bool colour = false;
};

struct rx_stats {
	uint64_t samples = 0;
	int polarity = 0;                 // 0 while undecided
	bool line_lock = false, field_lock = false, colour = false;
	uint64_t lines = 0, lines_hit = 0, lines_missed = 0, relocks = 0;
	uint64_t vsyncs = 0, field_resyncs = 0, frames = 0;
	double sync_mhz = 0, blank_mhz = 0;    // discriminator levels (deviation of sync tip / blanking)
	double depth_mhz = 0;                  // blank - sync, i.e. the sync depth in MHz
	double burst_rel = 0;                  // burst amplitude / nominal
	double line_us = 0;                    // measured line period
	double edge_jitter_ns = 0;             // rms phase error of the hits
	double snr_db = 0;                     // sync-tip flatness vs depth
};

class pal_receiver {
public:
	explicit pal_receiver(const rx_config &cfg);
	~pal_receiver();
	pal_receiver(const pal_receiver &) = delete;
	pal_receiver &operator=(const pal_receiver &) = delete;
	void push(const int16_t *iq, size_t n);
	void reset();
	const rx_stats &stats() const { return st_; }
	std::function<void(const frame_out &)> on_frame;

private:
	struct edge { double tf; double width; };
	void demod(const int16_t *iq, size_t n, std::vector<float> &out);
	void back(const float *v, size_t nv, size_t n_in);   // everything after demod, for one block
	void worker();
	void slice(size_t from);
	bool decide_polarity();
	void run_lines();
	void decode_line(int line, double t0, double spus);
	void finish_frame();
	float at(double abs) const;          // linear interpolation in the video buffer

	rx_config cfg_;
	rx_stats st_;
	// demod state
	std::complex<float> prev_{1.f, 0.f};
	double nco_ph_ = 0, nco_step_ = 0;
	std::vector<float> taps_;
	std::vector<float> hist_;            // discriminator history for the FIR (+ decimation phase)
	std::vector<float> dwork_;
	std::vector<int16_t> dcw_;           // DC-corrected copy of the input block
	double dc_i_ = 0, dc_q_ = 0;
	bool dc_init_ = false;           // discriminator output of one push (reused)
	// pipeline: stage_[i] holds one block of demodulated video; the worker runs back() on it
	std::vector<float> stage_[2];
	int scur_ = 0;
	size_t pend_in_ = 0;                 // input samples of the pending block, 0 = none
	std::thread wk_;
	std::mutex pmx_;
	std::condition_variable pcv_;
	bool wjob_ = false, wquit_ = false;
	int dec_ = 1;                        // video decimation after the FIR (2 at >= 23 MS/s)
	double vfs_ = 0;                     // video sample rate = fs_hz / dec_; every time below is in video samples
	// video buffer: vbuf_[i] is the sample at absolute index vbase_ + i
	std::vector<float> vbuf_;
	uint64_t vbase_ = 0;
	double fir_delay_ = 0;
	// slicer
	int pol_ = 0;
	bool low_ = false;
	double fall_t_ = 0;
	double thr_ = 0, hyst_ = 0;
	size_t sliced_ = 0;                  // vbuf_ index up to which the slicer has run
	std::deque<edge> edges_;
	// line PLL
	enum { ACQ, TRACK } state_ = ACQ;
	double next0h_ = 0, period_ = 0, nominal_ = 0;
	int run_hits_ = 0, run_miss_ = 0;
	int line_ = 0;                       // 1..625, 0 = field unknown
	double last_broad_ = -1e18;
	double jit_acc_ = 0;
	// levels (discriminator MHz, polarity applied: sync is the low side)
	double sync_ = 0, blank_ = 0;
	bool levels_ = false;
	// colour
	std::complex<double> ref_{0, 0};
	std::complex<double> prev_burst_{0, 0};
	int sw_ = 1;
	double burst_avg_ = 0;
	std::vector<float> lu_, lv_, prev_u_, prev_v_;
	int prev_row_ = -10;
	std::vector<float> wy_, wu_, wv_;    // per-line work arrays
	std::vector<std::complex<float>> wm_, wz_;
	std::vector<float> wc_, ws_;
	std::vector<std::complex<float>> wt_; // first boxcar output
	std::vector<float> wl_;              // luma = video - remodulated chroma, per segment sample
	// frame
	frame_out fr_;
	int rows_f1_ = 0, rows_f2_ = 0;
	double sig_acc_ = 0, sig_n_ = 0;
};

// helpers shared with the selftest
double psnr_u8(const std::vector<uint8_t> &a, const std::vector<uint8_t> &b, int w, int h, int x0, int y0, int x1, int y1);

} // namespace fpvrx
