// SPDX-License-Identifier: MPL-2.0
// fpvrxd: FM demod + PAL decoder (see rx.h)
#include "rx.h"
#include "pal.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#if defined(__aarch64__)
#include <arm_neon.h>
#endif

#ifndef fpvrx_bench_fir_mark
#define fpvrx_bench_fir_mark() ((void)0)   // the perf bench (tools/bench) times discriminator vs FIR here
#endif
#ifndef FPVRX_DEC_TAPS_US
#define FPVRX_DEC_TAPS_US 1.2e-6           // FIR span when decimating (31 taps at 25 MS/s)
#endif
#ifndef FPVRX_DEC_FC_HZ
#define FPVRX_DEC_FC_HZ 5.0e6              // its cut-off (-6 dB); alias band starts at vfs_ - 5.5 MHz
#endif

namespace fpvrx {

using T = pal_timing;

namespace {

// |error| < 1e-5 rad, branch-light so the demod loop vectorises
inline float fast_atan2(float y, float x) {
	float ax = std::fabs(x), ay = std::fabs(y);
	float mn = std::min(ax, ay), mx = std::max(ax, ay);
	float a = mn / (mx + 1e-30f);
	float s = a * a;
	float r = ((-0.0464964749f * s + 0.15931422f) * s - 0.327622764f) * s * a + a;
	r = ay > ax ? 1.57079637f - r : r;
	r = x < 0 ? 3.14159274f - r : r;
	return y < 0 ? -r : r;
}

std::vector<float> lowpass(double fc_norm, int ntaps) {
	std::vector<float> h(ntaps);
	double sum = 0;
	int m = ntaps - 1;
	for(int i = 0; i < ntaps; i++) {
		double x = i - m / 2.0;
		double sinc = x == 0 ? 2 * fc_norm : std::sin(2 * M_PI * fc_norm * x) / (M_PI * x);
		double w = 0.42 - 0.5 * std::cos(2 * M_PI * i / m) + 0.08 * std::cos(4 * M_PI * i / m);   // Blackman
		h[i] = (float)(sinc * w);
		sum += h[i];
	}
	for(auto &v : h) v = (float)(v / sum);
	return h;
}

// symmetric FIR evaluated at every DEC-th input: out[j] = sum_t h[t] d[j*DEC + t]. Eight outputs
// per pass so the compiler vectorises across outputs (a float reduction over the taps would need
// -ffast-math); the tap order per output is the plain loop's, so the result is the same.
template <int DEC>
void fir_fold(const float *d, size_t nd, const float *h, size_t nt, float *out) {
	const size_t nout = nd >= nt ? (nd - nt) / DEC + 1 : 0;
	const size_t half = nt / 2;
	size_t j = 0;
#if defined(__aarch64__)
	if(DEC == 2) {
		// ld2 splits even/odd inputs: eight outputs per pass, two fmla per tap pair. A pass reads
		// d[2j .. 2j + nt + 14]; the bound keeps that inside d.
		for(; 2 * j + nt + 15 <= nd; j += 8) {
			const float *pa = d + 2 * j, *pb = pa + (nt - 1);
			float32x4_t acc0 = vmulq_n_f32(vld2q_f32(pa + half).val[0], h[half]);
			float32x4_t acc1 = vmulq_n_f32(vld2q_f32(pa + half + 8).val[0], h[half]);
			for(size_t t = 0; t < half; t++, pa++, pb--) {
				float32x4_t s0 = vaddq_f32(vld2q_f32(pa).val[0], vld2q_f32(pb).val[0]);
				float32x4_t s1 = vaddq_f32(vld2q_f32(pa + 8).val[0], vld2q_f32(pb + 8).val[0]);
				acc0 = vfmaq_n_f32(acc0, s0, h[t]);
				acc1 = vfmaq_n_f32(acc1, s1, h[t]);
			}
			vst1q_f32(out + j, acc0);
			vst1q_f32(out + j + 4, acc1);
		}
	}
#endif
	for(; j + 8 <= nout; j += 8) {
		float acc[8];
		for(int q = 0; q < 8; q++) acc[q] = h[half] * d[(j + q) * DEC + half];
		for(size_t t = 0; t < half; t++) {
			const float ht = h[t];
			const float *a = d + j * DEC + t, *b = d + j * DEC + (nt - 1 - t);
			for(int q = 0; q < 8; q++) acc[q] += ht * (a[q * DEC] + b[q * DEC]);
		}
		for(int q = 0; q < 8; q++) out[j + q] = acc[q];
	}
	for(; j < nout; j++) {
		const float *x = d + j * DEC;
		float acc = h[half] * x[half];
		for(size_t t = 0; t < half; t++) acc += h[t] * (x[t] + x[nt - 1 - t]);
		out[j] = acc;
	}
}

inline double wrap_pi(double a) {
	while(a > M_PI) a -= 2 * M_PI;
	while(a < -M_PI) a += 2 * M_PI;
	return a;
}

} // namespace

pal_receiver::pal_receiver(const rx_config &cfg) : cfg_(cfg) { reset(); }

void pal_receiver::reset() {
	dc_i_ = dc_q_ = 0;
	dc_init_ = false;
	st_ = rx_stats();
	prev_ = {1.f, 0.f};
	nco_ph_ = 0;
	nco_step_ = -2 * M_PI * cfg_.nco_hz / cfg_.fs_hz;
	// Decimate the video by 2 right in the FIR when the input rate allows it (>= 23 MS/s, i.e. a
	// video rate >= 11.5 MS/s: the chroma band up to ~5.5 MHz stays below the new Nyquist rate;
	// at 20 MS/s -> 10 MS/s the bench loses 10 dB of Cb). Everything after demod() runs on video
	// samples at vfs_. The FIR gets steeper so the folded band (vfs_ - video_bw) stays clean.
	dec_ = cfg_.fs_hz >= 23e6 ? 2 : 1;
	vfs_ = cfg_.fs_hz / dec_;
	int nt = dec_ > 1 ? (std::max(9, (int)std::lround(FPVRX_DEC_TAPS_US * cfg_.fs_hz)) | 1)
	                  : (std::max(9, (int)std::lround(0.7e-6 * cfg_.fs_hz)) | 1);
	taps_ = lowpass((dec_ > 1 ? FPVRX_DEC_FC_HZ : cfg_.video_bw_hz) / cfg_.fs_hz, nt);
	for(int t = 0; t < nt / 2; t++) taps_[nt - 1 - t] = taps_[t];   // exactly symmetric for the folded FIR
	hist_.assign(taps_.size() - 1, 0.f);
	fir_delay_ = (taps_.size() - 1) / 2.0 + 0.5;
	vbuf_.clear();
	vbase_ = 0;
	pend_in_ = 0;   // reset() is only called between push()es, the worker is idle then
	pol_ = cfg_.polarity;
	low_ = false;
	sliced_ = 0;
	edges_.clear();
	state_ = ACQ;
	nominal_ = T::line_us * 1e-6 * vfs_;
	period_ = nominal_;
	run_hits_ = run_miss_ = 0;
	line_ = 0;
	levels_ = false;
	ref_ = prev_burst_ = {0, 0};
	burst_avg_ = 0;
	fr_ = frame_out();
	fr_.w = T::width;
	fr_.h = T::height;
	fr_.y.assign((size_t)T::width * T::height, 16);
	fr_.cb.assign(fr_.y.size(), 128);
	fr_.cr.assign(fr_.y.size(), 128);
	prev_u_.assign(T::width, 0.f);
	prev_v_.assign(T::width, 0.f);
	lu_.assign(T::width, 0.f);
	lv_.assign(T::width, 0.f);
	rows_f1_ = rows_f2_ = 0;
}

pal_receiver::~pal_receiver() {
	if(wk_.joinable()) {
		{
			std::lock_guard<std::mutex> lk(pmx_);
			wquit_ = true;
		}
		pcv_.notify_all();
		wk_.join();
	}
}

void pal_receiver::push(const int16_t *iq, size_t n) {
	if(!cfg_.pipeline) {
		if(!n) return;
		size_t from = vbuf_.size();
		demod(iq, n, vbuf_);
		st_.samples += n;
		if(!pol_) {
			if(!decide_polarity()) return;
			from = 0;
			sliced_ = 0;
		}
		slice(std::max(from, sliced_));
		run_lines();
		return;
	}
	// fork-join pipeline: the worker runs back() on the pending block while this thread
	// demodulates the new one; both are done when push() returns, so stats() stays race-free
	if(!wk_.joinable()) wk_ = std::thread([this] { worker(); });
	const bool have = pend_in_ > 0;
	if(have) {
		std::lock_guard<std::mutex> lk(pmx_);
		wjob_ = true;
	}
	if(have) pcv_.notify_all();
	if(n) {
		stage_[scur_].clear();
		demod(iq, n, stage_[scur_]);
	}
	if(have) {
		std::unique_lock<std::mutex> lk(pmx_);
		pcv_.wait(lk, [this] { return !wjob_; });
	}
	pend_in_ = n;   // the block just demodulated is the next pending one
	scur_ ^= 1;
}

void pal_receiver::worker() {
	std::unique_lock<std::mutex> lk(pmx_);
	for(;;) {
		pcv_.wait(lk, [this] { return wjob_ || wquit_; });
		if(wquit_) return;
		lk.unlock();
		const std::vector<float> &v = stage_[scur_ ^ 1];
		back(v.data(), v.size(), pend_in_);
		lk.lock();
		wjob_ = false;
		pcv_.notify_all();
	}
}

void pal_receiver::back(const float *v, size_t nv, size_t n_in) {
	size_t from = vbuf_.size();
	vbuf_.insert(vbuf_.end(), v, v + nv);
	st_.samples += n_in;
	if(!pol_) {
		if(!decide_polarity()) return;
		from = 0;
		sliced_ = 0;
	}
	slice(std::max(from, sliced_));
	run_lines();
}

// discriminator (MHz) -> FIR (folded, decimating by dec_) -> vbuf_
void pal_receiver::demod(const int16_t *iq, size_t n, std::vector<float> &vout) {
	if(cfg_.dc_block && n) {
		// the board's LO leak / DC offset sits right in the middle of the FM spectrum and drags
		// the discriminator; its level changes slowly, so a smoothed block mean is enough
		int64_t si = 0, sq = 0;
		for(size_t i = 0; i < n; i++) { si += iq[2 * i]; sq += iq[2 * i + 1]; }
		const double mi = (double)si / n, mq = (double)sq / n;
		const double a = dc_init_ ? std::min(1.0, n / 2.5e6) : 1.0;   // ~0.1 s time constant at 25 MS/s
		dc_i_ += a * (mi - dc_i_);
		dc_q_ += a * (mq - dc_q_);
		dc_init_ = true;
		const int di = (int)std::lround(dc_i_), dq = (int)std::lround(dc_q_);
		dcw_.resize(2 * n);
		for(size_t i = 0; i < n; i++) {
			dcw_[2 * i] = (int16_t)std::max(-32768, std::min(32767, iq[2 * i] - di));
			dcw_[2 * i + 1] = (int16_t)std::max(-32768, std::min(32767, iq[2 * i + 1] - dq));
		}
		iq = dcw_.data();
	}
	const float k = (float)(cfg_.fs_hz / (2 * M_PI) / 1e6);
	const size_t nt = taps_.size();
	const size_t nh = hist_.size();
	dwork_.resize(nh + n);
	std::vector<float> &d = dwork_;
	std::copy(hist_.begin(), hist_.end(), d.begin());
	float *dd = d.data() + nh;
	if(nco_step_ != 0) {
		std::complex<float> p = prev_;
		// rotator in blocks of 1024, exact phase at every block start (no per-sample sin/cos)
		const std::complex<float> step((float)std::cos(nco_step_), (float)std::sin(nco_step_));
		for(size_t b = 0; b < n; b += 1024) {
			std::complex<float> r((float)std::cos(nco_ph_), (float)std::sin(nco_ph_));
			size_t e = std::min(n, b + 1024);
			for(size_t i = b; i < e; i++) {
				std::complex<float> x((float)iq[2 * i] * r.real() - (float)iq[2 * i + 1] * r.imag(),
				                      (float)iq[2 * i] * r.imag() + (float)iq[2 * i + 1] * r.real());
				r *= step;
				std::complex<float> c = x * std::conj(p);
				dd[i] = k * fast_atan2(c.imag(), c.real());
				p = x;
			}
			nco_ph_ = std::fmod(nco_ph_ + nco_step_ * (double)(e - b), 2 * M_PI);
		}
		prev_ = p;
	} else if(n) {
		// x[i] * conj(x[i-1]) with x[i-1] read from the input, not carried in a register: the loop
		// has no dependency between iterations and vectorises (NEON below, auto-vectorised elsewhere)
		{
			float xr = iq[0], xi = iq[1];
			float cr = xr * prev_.real() + xi * prev_.imag();
			float ci = xi * prev_.real() - xr * prev_.imag();
			dd[0] = k * fast_atan2(ci, cr);
		}
		size_t i = 1;
#if defined(__aarch64__)
		// 4 samples per pass; the division in fast_atan2 becomes a reciprocal estimate + two
		// Newton steps (rel. error ~1e-7, far below the polynomial's 1e-5 rad)
		const float32x4_t c0 = vdupq_n_f32(-0.0464964749f), c1 = vdupq_n_f32(0.15931422f), c2 = vdupq_n_f32(-0.327622764f);
		const float32x4_t hpi = vdupq_n_f32(1.57079637f), pi = vdupq_n_f32(3.14159274f), kk = vdupq_n_f32(k), tiny = vdupq_n_f32(1e-30f);
		for(; i + 4 <= n; i += 4) {
			int16x4x2_t a = vld2_s16(iq + 2 * i), b = vld2_s16(iq + 2 * (i - 1));
			float32x4_t xr = vcvtq_f32_s32(vmovl_s16(a.val[0])), xi = vcvtq_f32_s32(vmovl_s16(a.val[1]));
			float32x4_t pr = vcvtq_f32_s32(vmovl_s16(b.val[0])), pq = vcvtq_f32_s32(vmovl_s16(b.val[1]));
			float32x4_t cr = vmlaq_f32(vmulq_f32(xr, pr), xi, pq);
			float32x4_t ci = vmlsq_f32(vmulq_f32(xi, pr), xr, pq);
			float32x4_t ax = vabsq_f32(cr), ay = vabsq_f32(ci);
			float32x4_t mn = vminq_f32(ax, ay), mx = vaddq_f32(vmaxq_f32(ax, ay), tiny);
			float32x4_t r = vrecpeq_f32(mx);
			r = vmulq_f32(r, vrecpsq_f32(mx, r));
			r = vmulq_f32(r, vrecpsq_f32(mx, r));
			float32x4_t q = vmulq_f32(mn, r);
			float32x4_t s2 = vmulq_f32(q, q);
			float32x4_t t = vmlaq_f32(c1, c0, s2);
			t = vmlaq_f32(c2, t, s2);
			t = vmlaq_f32(q, vmulq_f32(t, s2), q);
			t = vbslq_f32(vcgtq_f32(ay, ax), vsubq_f32(hpi, t), t);
			t = vbslq_f32(vcltq_f32(cr, vdupq_n_f32(0.f)), vsubq_f32(pi, t), t);
			t = vbslq_f32(vcltq_f32(ci, vdupq_n_f32(0.f)), vnegq_f32(t), t);
			vst1q_f32(dd + i, vmulq_f32(kk, t));
		}
#endif
		for(; i < n; i++) {
			float xr = iq[2 * i], xi = iq[2 * i + 1], pr = iq[2 * i - 2], pq = iq[2 * i - 1];
			float cr = xr * pr + xi * pq;
			float ci = xi * pr - xr * pq;
			dd[i] = k * fast_atan2(ci, cr);
		}
		prev_ = {(float)iq[2 * n - 2], (float)iq[2 * n - 1]};
	}
	fpvrx_bench_fir_mark();
	// FIR at the output rate only: symmetric taps folded (nt/2 + 1 multiplies per output)
	const size_t nout = d.size() >= nt ? (d.size() - nt) / dec_ + 1 : 0;
	size_t old = vout.size();
	vout.resize(old + nout);
	float *out = vout.data() + old;
	if(dec_ == 2) fir_fold<2>(d.data(), d.size(), taps_.data(), nt, out);
	else fir_fold<1>(d.data(), d.size(), taps_.data(), nt, out);
	// keep what the next push needs: everything from the next output's first tap on
	hist_.assign(d.begin() + nout * dec_, d.end());
}

// Sync path: a 0.6 us moving average of the video. The pulses are 2.35..27 us wide, so this
// costs no timing (the delay is taken out again) and buys ~8 dB on the slicer at weak signals.
static inline int sync_len(double vfs) { return std::max(1, (int)std::lround(0.6e-6 * vfs)); }
static inline float smooth_at(const std::vector<float> &b, size_t i, int L) {
	if(i + 1 < (size_t)L) return b[i];
	float a = 0;
	for(int k = 0; k < L; k++) a += b[i - k];
	return a / L;
}

// The sync tip is the side whose pulses are 4.7 us wide on a 64 us grid; picture content
// on the other side does not repeat with that width. Needs ~100 lines of samples.
bool pal_receiver::decide_polarity() {
	const size_t need = (size_t)(100 * nominal_);
	if(vbuf_.size() < need) return false;
	const size_t n = vbuf_.size();
	const int SL = sync_len(vfs_);
	std::vector<float> s(need);
	for(size_t i = 0; i < need; i++) s[i] = smooth_at(vbuf_, n - need + i, SL);
	std::vector<float> srt(s);
	std::nth_element(srt.begin(), srt.begin() + need / 100, srt.end());
	float p1 = srt[need / 100];
	std::nth_element(srt.begin(), srt.begin() + need - need / 100, srt.end());
	float p99 = srt[need - need / 100];
	const double spus = vfs_ * 1e-6;
	int best = 0, best_cnt = 0;
	for(int sign : {1, -1}) {
		float lo = sign > 0 ? p1 : -p99, hi = sign > 0 ? p99 : -p1;
		float thr = lo + 0.25f * (hi - lo);
		bool low = false;
		double tf = 0, last = -1e18;
		int cnt = 0;
		for(size_t i = 1; i < s.size(); i++) {
			float v = sign * s[i];
			if(!low && v < thr) { low = true; tf = (double)i; }
			else if(low && v > thr) {
				low = false;
				double w = (i - tf) / spus;
				if(std::fabs(w - T::hsync_us) < 1.2) {
					double gap = (tf - last) / nominal_;
					if(std::fabs(gap - std::round(gap)) < 0.04 && gap < 3.5) cnt++;
					last = tf;
				}
			}
		}
		if(cnt > best_cnt) { best_cnt = cnt; best = sign; }
	}
	if(best_cnt < 25) {
		// no video here: keep a short tail and try again with the next samples
		size_t keep = (size_t)(2 * nominal_);
		if(vbuf_.size() > keep) {
			vbase_ += vbuf_.size() - keep;
			vbuf_.erase(vbuf_.begin(), vbuf_.end() - keep);
		}
		return false;
	}
	pol_ = best;
	st_.polarity = best;
	float lo = best > 0 ? p1 : -p99, hi = best > 0 ? p99 : -p1;
	sync_ = lo;
	blank_ = lo + 0.3 * (hi - lo);   // provisional, the lines refine it
	thr_ = 0.5 * (sync_ + blank_);
	hyst_ = 0.12 * (blank_ - sync_);
	levels_ = true;
	return true;
}

// edge detector with hysteresis on the polarity-corrected video; fractional crossing times
void pal_receiver::slice(size_t from) {
	const double spus = vfs_ * 1e-6;
	const float s = (float)pol_;
	const float lo = (float)(thr_ - hyst_), hi = (float)(thr_ + hyst_);
	const float th = (float)thr_;
	const int SL = sync_len(vfs_);
	const double dly = (SL - 1) / 2.0;   // the moving average's delay, taken out of the edge times
	auto sv = [&](size_t i) { return s * smooth_at(vbuf_, i, SL); };
	for(size_t i = std::max<size_t>(from, 1); i < vbuf_.size(); i++) {
		float v = sv(i);
		if(!low_ && v < lo) {
			// walk back to the threshold crossing
			size_t j = i;
			while(j > 1 && sv(j - 1) < th) j--;
			float a = sv(j - 1), b = sv(j);
			double frac = (b != a) ? (a - th) / (a - b) : 0.0;
			fall_t_ = (double)(vbase_ + j - 1) + frac - dly;
			low_ = true;
		} else if(low_ && v > hi) {
			size_t j = i;
			while(j > 1 && sv(j - 1) > th) j--;
			float a = sv(j - 1), b = sv(j);
			double frac = (b != a) ? (th - a) / (b - a) : 0.0;
			double rise = (double)(vbase_ + j - 1) + frac - dly;
			low_ = false;
			double w = (rise - fall_t_) / spus;
			if(w > 1.2) edges_.push_back({fall_t_, w});
		}
	}
	sliced_ = vbuf_.size();
}

float pal_receiver::at(double abs) const {
	double r = abs - (double)vbase_;
	if(r < 0) return vbuf_.empty() ? 0.f : vbuf_.front();
	size_t i = (size_t)r;
	if(i + 1 >= vbuf_.size()) return vbuf_.empty() ? 0.f : vbuf_.back();
	float f = (float)(r - i);
	return vbuf_[i] + f * (vbuf_[i + 1] - vbuf_[i]);
}

void pal_receiver::run_lines() {
	const double spus = vfs_ * 1e-6;
	const double end_abs = (double)(vbase_ + vbuf_.size());
	for(;;) {
		if(state_ == ACQ) {
			// first line sync in the edge list starts the flywheel
			while(!edges_.empty() && std::fabs(edges_.front().width - T::hsync_us) > 1.0) edges_.pop_front();
			if(edges_.empty()) break;
			next0h_ = edges_.front().tf;
			period_ = nominal_;
			state_ = TRACK;
			run_hits_ = run_miss_ = 0;
			line_ = 0;
			st_.relocks++;
		}
		// the whole line (+ margin) must be sliced before it is handled
		if(next0h_ + period_ + 3 * spus > end_abs) break;
		const double win = (run_hits_ >= 10 ? 1.0 : 2.5) * spus;
		// drop edges that are behind this line
		while(!edges_.empty() && edges_.front().tf < next0h_ - win) edges_.pop_front();
		const edge *hit = nullptr;
		for(const edge &e : edges_) {
			if(e.tf > next0h_ + period_) break;
			if(std::fabs(e.tf - next0h_) <= win && !hit) hit = &e;
			// field sync: the first broad pulse of a sequence; its place in the line says the field
			if(e.width > 15.0 && e.tf > last_broad_ + 0.25 * period_) {
				double ph = (e.tf - next0h_) / period_;
				if(e.tf - last_broad_ > 4 * period_) {
					int want = 0;
					if(std::fabs(ph) < 0.1) want = 1;            // field 1: broad pulses start at line 1 0H
					else if(std::fabs(ph - 0.5) < 0.1) want = 313;   // field 2: mid-line of 313
					if(want) {
						st_.vsyncs++;
						if(line_ != want) {
							if(line_) st_.field_resyncs++;
							if(want == 1 && line_ && line_ != 1) rows_f1_ = rows_f2_ = 0;
							line_ = want;
						}
					}
				}
				last_broad_ = e.tf;
			}
		}
		if(hit) {
			double err = hit->tf - next0h_;
			jit_acc_ = 0.98 * jit_acc_ + 0.02 * err * err;
			next0h_ += 0.3 * err;
			period_ += 0.002 * err;
			period_ = std::min(nominal_ * 1.002, std::max(nominal_ * 0.998, period_));
			run_hits_++;
			run_miss_ = 0;
			st_.lines_hit++;
		} else {
			run_miss_++;
			st_.lines_missed++;
			if(run_miss_ > 40) {
				state_ = ACQ;
				run_hits_ = 0;
				line_ = 0;
				st_.line_lock = st_.field_lock = false;
				continue;
			}
		}
		st_.line_lock = run_hits_ >= 10 || (run_hits_ > 0 && run_miss_ < 3 && st_.line_lock);
		st_.field_lock = st_.line_lock && line_ > 0;
		st_.lines++;
		if(line_ > 0) {
			// levels from every line that has a normal sync (tip 1..4 us, porch after the burst)
			if(pal_pulse(line_, 0) == PULSE_H && line_ > 6) {
				double sp = period_ / T::line_us;
				double tip = 0, porch = 0, tip2 = 0;
				int nt = 0, np = 0;
				for(double t = 1.0; t < 4.0; t += 1.0 / sp) { double v = pol_ * at(next0h_ + t * sp); tip += v; tip2 += v * v; nt++; }
				for(double t = 8.3; t < 9.5; t += 1.0 / sp) { porch += pol_ * at(next0h_ + t * sp); np++; }
				tip /= nt;
				porch /= np;
				double var = std::max(0.0, tip2 / nt - tip * tip);
				const double a = levels_ ? 0.05 : 1.0;
				sync_ += a * (tip - sync_);
				blank_ += a * (porch - blank_);
				sig_acc_ = 0.95 * sig_acc_ + 0.05 * var;
				levels_ = true;
				thr_ = 0.5 * (sync_ + blank_);
				hyst_ = 0.12 * std::max(1e-3, blank_ - sync_);
			}
			if(st_.field_lock) decode_line(line_, next0h_, period_ / T::line_us);
			if(line_ == T::f2_last) finish_frame();
			line_ = line_ % T::lines + 1;
		}
		next0h_ += period_;
	}
	// keep the buffer short: two lines behind the flywheel (or behind the end while acquiring)
	double keep_from = (state_ == TRACK ? next0h_ - 2 * period_ : end_abs - 3 * nominal_);
	if(keep_from > (double)vbase_ + 4096) {
		size_t drop = (size_t)(keep_from - (double)vbase_);
		drop = std::min(drop, vbuf_.size());
		drop = std::min(drop, sliced_);
		vbuf_.erase(vbuf_.begin(), vbuf_.begin() + drop);
		vbase_ += drop;
		sliced_ -= drop;
	}
	const double us = 1.0 / spus;
	st_.sync_mhz = pol_ * sync_;
	st_.blank_mhz = pol_ * blank_;
	st_.depth_mhz = blank_ - sync_;
	st_.line_us = period_ * us;
	st_.edge_jitter_ns = std::sqrt(jit_acc_) * us * 1000.0;
	st_.snr_db = (blank_ - sync_) > 0 && sig_acc_ > 0 ? 20 * std::log10((blank_ - sync_) / std::sqrt(sig_acc_)) : 0;
	st_.burst_rel = burst_avg_ / T::burst_amp;
}

void pal_receiver::decode_line(int line, double t0, double spus) {
	const int row = pal_row_of_line(line);
	const bool burst = pal_has_burst(line);
	if(row < 0 && !burst) return;
	const double gain = (blank_ - sync_) > 1e-6 ? 1.0 / ((blank_ - sync_) / (-T::sync_level)) : 0.0;   // MHz -> units
	// segment: burst start .. end of the active line (+ the chroma filters' spans)
	// at the decimated rate (12.5 MS/s: 2 vfs/fsc = 5.64) the shorter pair 5/6 measures better than
	// the rounded 6/7 (bench, 30 dB CNR: Cb 31.1 vs 30.5 dB, Cr 32.9 vs 32.2 dB)
	const double lsub = 2.0 * vfs_ / T::fsc_hz;
	const int L1 = std::max(3, dec_ > 1 ? (int)lsub : (int)std::lround(lsub));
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
	const bool colour = cfg_.colour && burst_avg_ > 0.25 * T::burst_amp && std::abs(ref_) > 1e-6;
	st_.colour = colour;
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
	const bool have_prev = cfg_.pal_d && prev_row_ == row - 2;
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

void pal_receiver::finish_frame() {
	if(rows_f1_ > T::height / 4 && rows_f2_ > T::height / 4 && on_frame) {
		fr_.seq = ++st_.frames;
		fr_.sample_index = st_.samples;
		on_frame(fr_);
	}
	rows_f1_ = rows_f2_ = 0;
}

double psnr_u8(const std::vector<uint8_t> &a, const std::vector<uint8_t> &b, int w, int h, int x0, int y0, int x1, int y1) {
	double se = 0;
	size_t cnt = 0;
	for(int y = std::max(0, y0); y < std::min(h, y1); y++)
		for(int x = std::max(0, x0); x < std::min(w, x1); x++) {
			double d = (double)a[(size_t)y * w + x] - b[(size_t)y * w + x];
			se += d * d;
			cnt++;
		}
	if(!cnt) return 0;
	double mse = se / cnt;
	return mse <= 1e-12 ? 99.0 : 10 * std::log10(255.0 * 255.0 / mse);
}

} // namespace fpvrx
