// SPDX-License-Identifier: MPL-2.0
// hdzd: HDZ-B frame generator and bench channel (see hdz_tx.h)
// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
#include "hdz_tx.h"
#include "hdz_resample.h"
#include "hdz_rx.h"
#include "hdz_pic.h"
#include "hdz_testcard.h"

#include <chrono>
#include <cstdio>
#include <map>

#include <algorithm>
#include <cmath>
#include <memory>

namespace hdz {

void picture_nibbles(uint64_t frame_counter, std::vector<uint8_t> &nib) {
	// the moving test card of frame n, coded by the B720 codec (unscrambled; the modem scrambles)
	hdz_frame f;
	hdz_testcard(uint32_t(frame_counter), f);
	hdz_pic_encode(f, nib);
}

Tx::Tx(PicSource src) : src_(std::move(src)) {}

void Tx::build_symbol(int p, const uint8_t *d, bool qam, cf *bins) {
	const Layout &L = layout();
	std::fill(bins, bins + N, cf(0, 0));
	for (int K : L.spil[p]) bins[kbin(K)] = cf(L.pilot_sign(K) * PILOT_AMP, 0);
	for (int K : L.cpil) bins[kbin(K)] = cf(L.pilot_sign(K) * PILOT_AMP, 0);
	for (int K : L.res) bins[kbin(K)] = cf(L.pilot_sign(K), 0);
	const auto &D = L.data[p];
	for (size_t c = 0; c < D.size(); c++) bins[kbin(D[c])] = qam ? qam16_map(d[c]) : axis_map(d[c]);
}

std::vector<float> Tx::preemph_gains(const std::vector<float> &h, int L) {
	double dc = 0;
	for (float v : h) dc += v;
	std::vector<float> g(2 * KMAX + 1);
	for (int K = -KMAX; K <= KMAX; K++) {
		const double w = 2 * M_PI * K * DF / (L * FS);
		double re = 0, im = 0;
		for (size_t n = 0; n < h.size(); n++) {
			re += h[n] * std::cos(w * double(n));
			im -= h[n] * std::sin(w * double(n));
		}
		g[K + KMAX] = float(std::fabs(dc) / std::hypot(re, im));
	}
	return g;
}

void Tx::set_preemph(const std::vector<float> &h, int L) {
	pe_.clear();
	if (h.empty()) return;
	auto g = preemph_gains(h, L);
	pe_.assign(N, 1.f);
	for (int K = -KMAX; K <= KMAX; K++) pe_[kbin(K)] = g[K + KMAX];
}

void Tx::emit(const cf *bins_in, std::vector<int16_t> &iq) {
	alignas(32) cf body[N];
	alignas(32) cf pb[N];
	const cf *bins = bins_in;
	if (!pe_.empty()) {
		for (int i = 0; i < N; i++) pb[i] = bins_in[i] * pe_[i];
		bins = pb;
	}
	fft_.inverse(bins, body);
	const float g = float(4096.0 / std::sqrt(double(NACT)));
	size_t o = iq.size();
	iq.resize(o + 2 * NSYM);
	for (int n = 0; n < NSYM; n++) {
		cf v = body[(n - NCP) & (N - 1)] * g;
		float re = std::nearbyint(v.real()), im = std::nearbyint(v.imag());
		if (std::fabs(re) > 32767 || std::fabs(im) > 32767) clipped_++;
		iq[o + 2 * n] = int16_t(std::clamp(re, -32767.f, 32767.f));
		iq[o + 2 * n + 1] = int16_t(std::clamp(im, -32767.f, 32767.f));
	}
}

int Tx::next_frame(std::vector<int16_t> &iq) {
	const Layout &Ly = layout();
	const FrameTables &T = frame_tables();
	const int L = frame_len(fc_);
	src_(fc_, nib_);
	const int p0 = int(gsym_ & 3);
	InfoBlock ib;
	ib.frame_counter = uint16_t(fc_ & 0xFFFF);
	ib.L = uint16_t(L);
	auto icells = info_cells(ib);
	alignas(32) cf bins[N];
	uint8_t d[MAX_DATA];
	int icell = 0;
	size_t pcell = 0;
	for (int j = 0; j < L; j++, gsym_++) {
		const int p = int(gsym_ & 3);
		const int nd = int(Ly.data[p].size());
		if (j < SYNC_SYMS) {
			build_symbol(p, T.sync[p0][j].data(), false, bins);
		} else if (j < PIC_FIRST) {
			for (int c = 0; c < nd; c++) d[c] = icells[icell++ % INFO_CODED_CELLS];
			build_symbol(p, d, false, bins);
		} else {
			for (int c = 0; c < nd; c++, pcell++)
				d[c] = uint8_t((pcell < nib_.size() ? nib_[pcell] : 0) ^ T.scr[pcell]);
			build_symbol(p, d, true, bins);
		}
		emit(bins, iq);
	}
	fc_++;
	return L;
}

// ---------------------------------------------------------------------------------------------
Channel::Channel(const ChannelCfg &c) : c_(c), rng_(c.seed) {
	if (c_.sfo_ppm != 0) sfo_ = new FracResampler(1.0 + c_.sfo_ppm * 1e-6);
	if (c_.mp_delay > 0) mp_hist_.assign(c_.mp_delay, cf(0, 0));
	if (c_.cnr_db < 99) {
		double nvar = c_.sig_power / std::pow(10.0, c_.cnr_db / 10.0) * (c_.fs / FS);
		sigma_ = float(std::sqrt(nvar / 2));
	}
}

Channel::~Channel() { delete sfo_; }

void Channel::process(const cf *in, size_t n, std::vector<cf> &out) {
	const cf *x = in;
	if (c_.mp_delay > 0) {
		tmp_.resize(n);
		const size_t D = size_t(c_.mp_delay);
		for (size_t i = 0; i < n; i++) {
			cf old = i < D ? mp_hist_[i] : in[i - D];
			tmp_[i] = in[i] + c_.mp_gain * old;
		}
		// keep the last D inputs
		if (n >= D) mp_hist_.assign(in + n - D, in + n);
		else {   // short block: shift history
			std::vector<cf> nh(mp_hist_.begin() + n, mp_hist_.end());
			nh.insert(nh.end(), in, in + n);
			mp_hist_ = nh;
		}
		x = tmp_.data();
	}
	if (sfo_) {
		tmp2_.clear();
		sfo_->process(x, n, tmp2_);
		x = tmp2_.data();
		n = tmp2_.size();
	}
	const double w = 2 * M_PI * c_.cfo_hz / c_.fs;
	size_t o = out.size();
	out.resize(o + n);
	for (size_t i = 0; i < n; i++) {
		cf r(float(std::cos(ph_)), float(std::sin(ph_)));
		ph_ += w;
		cf v = x[i] * r;
		if (sigma_ > 0) v += cf(sigma_ * nd_(rng_), sigma_ * nd_(rng_));
		out[o + i] = v;
	}
	ph_ = std::fmod(ph_, 2 * M_PI);
}

// ---------------------------------------------------------------------------------------------
namespace {
double mse8(const std::vector<uint8_t> &a, const std::vector<uint8_t> &b) {
	double s = 0;
	for (size_t i = 0; i < a.size(); i++) {
		const double d = double(a[i]) - double(b[i]);
		s += d * d;
	}
	return s / double(a.size());
}
double psnr_of(double m) { return m <= 0 ? 99.0 : 10.0 * std::log10(255.0 * 255.0 / m); }
void write_ppm(const std::string &path, const hdz_frame &f) {
	std::vector<uint8_t> rgb;
	hdz_frame_to_rgb(f, rgb);
	FILE *fp = std::fopen(path.c_str(), "wb");
	if (!fp) { std::perror(path.c_str()); return; }
	std::fprintf(fp, "P6\n%d %d\n255\n", f.w, f.h);
	std::fwrite(rgb.data(), 1, rgb.size(), fp);
	std::fclose(fp);
}
}  // namespace

LoopResult loop_run(const LoopCfg &cfg) {
	using clk = std::chrono::steady_clock;
	LoopResult res;
	// TX source pictures by 16-bit frame counter (only kept when PSNR is wanted)
	std::map<uint16_t, hdz_frame> src_pic;
	Tx tx([&](uint64_t fc, std::vector<uint8_t> &nib) {
		hdz_frame f;
		hdz_testcard(uint32_t(fc), f);
		hdz_pic_encode(f, nib);
		if (cfg.psnr) src_pic[uint16_t(fc & 0xFFFF)] = std::move(f);
	});
	RxConfig rc;
	std::unique_ptr<RxBase> rxp = cfg.rx_factory ? cfg.rx_factory(rc) : std::unique_ptr<RxBase>(new Rx(rc));
	RxBase &rx = *rxp;
	std::map<uint16_t, std::vector<uint8_t>> truth;
	double mer_sum = 0;
	double m_y = 0, m_cb = 0, m_cr = 0, c_y = 0, c_cb = 0, c_cr = 0, ch_y = 0;
	int npic = 0;
	bool exact = true;
	hdz_frame dec, rec;
	rx.on_frame = [&](const RxFrame &f) {
		res.rx_frames++;
		if (!f.info_ok) return;
		res.rx_info_ok++;
		auto it = truth.find(f.info.frame_counter);
		if (it == truth.end() || f.info.frame_counter == 0) return;
		res.locked++;
		long e = 0;
		for (int i = 0; i < PIC_NIBBLES; i++) e += f.nibbles[i] != it->second[i];
		res.cells += PIC_NIBBLES;
		res.cell_err += double(e);
		mer_sum += f.mer_db;
		if (cfg.psnr) {
			auto sp = src_pic.find(f.info.frame_counter);
			if (sp != src_pic.end()) {
				dec = hdz_frame();
				rec = hdz_frame();
				hdz_pic_decode(f.nibbles.data(), nullptr, dec);
				hdz_pic_decode(it->second.data(), nullptr, rec);
				m_y += mse8(dec.y, sp->second.y);
				m_cb += mse8(dec.cb, sp->second.cb);
				m_cr += mse8(dec.cr, sp->second.cr);
				c_y += mse8(rec.y, sp->second.y);
				c_cb += mse8(rec.cb, sp->second.cb);
				c_cr += mse8(rec.cr, sp->second.cr);
				ch_y += mse8(dec.y, rec.y);
				exact = exact && dec.y == rec.y && dec.cb == rec.cb && dec.cr == rec.cr;
				npic++;
				if (!cfg.ppm_path.empty()) write_ppm(cfg.ppm_path, dec);
			}
		}
		if (cfg.verbose)
			std::printf("  frame %u  sync %.3f  MER %.1f dB  cell err %ld  CFO %.0f Hz  SFO %.2f ppm\n",
			            f.info.frame_counter, f.sync_score, f.mer_db, e, rx.stats().cfo_hz, rx.stats().sfo_ppm);
	};
	const bool rs = cfg.radio_fs > 0;
	int Lr = 1, Mr = 1;
	if (rs) {
		// 27 * L / M = radio rate
		long long fr = std::llround(cfg.radio_fs / 1e4), f27 = 2700;
		long long g = fr, b = f27;
		while (b) { long long t = g % b; g = b; b = t; }
		Lr = int(fr / g);
		Mr = int(f27 / g);
	}
	const bool is54 = rs && std::fabs(cfg.radio_fs - 54e6) < 1 && !cfg.kaiser54;
	std::vector<float> ut = cfg.up_taps, dt = cfg.dn_taps;
	if (ut.empty()) ut = is54 ? hb54_taps() : Resampler::design(Lr, Mr, FS);
	if (dt.empty()) dt = is54 ? hb54_taps() : Resampler::design(Mr, Lr, rs ? cfg.radio_fs : FS);
	const bool up_hb54 = rs && Mr == 1 && Lr == 2 && ut == hb54_taps();
	if (cfg.tx_preemph > 0 || (cfg.tx_preemph < 0 && up_hb54)) tx.set_preemph(ut, Lr);
	res.preemph = tx.preemph();
	Resampler up(Lr, Mr, ut);
	Resampler dn(Mr, Lr, dt);
	// ADC model: quantise at the radio rate (always when the receiver takes the radio rate itself)
	const bool rx_at_radio = rs && std::fabs(rx.input_fs() - cfg.radio_fs) < 1;
	const bool adc = cfg.rx_dbfs < 0 || rx_at_radio;
	double adc_k = cfg.rx_dbfs < 0 ? 0 : 1, adc_clip = 0, adc_n = 0;
	std::vector<cf> za;
	ChannelCfg cc = cfg.ch;
	cc.fs = rs ? cfg.radio_fs : FS;
	std::unique_ptr<Channel> ch;
	std::vector<int16_t> iq, q;
	std::vector<cf> x, y, z, w;
	uint64_t nsig = 0;
	double cs8_clip = 0;
	for (int f = 0; f < cfg.frames; f++) {
		iq.clear();
		tx.next_frame(iq);
		truth[uint16_t((tx.frame_counter() - 1) & 0xFFFF)] = tx.nibbles();
		const size_t n = iq.size() / 2;
		nsig += n;
		x.resize(n);
		if (cfg.cs8_rms > 0) {
			// cs8 buffer at 27 MS/s (board DDR loop): scale 4096 -> cs8_rms, round, clip at +-127, then back
			// to the cs16 scale so CNR and RX levels are unchanged
			const float s = float(cfg.cs8_rms) / 4096.f, inv = 1.f / s;
			for (size_t i = 0; i < n; i++) {
				float re = std::nearbyint(iq[2 * i] * s), im = std::nearbyint(iq[2 * i + 1] * s);
				cs8_clip += (std::fabs(re) > 127) + (std::fabs(im) > 127);
				x[i] = cf(std::clamp(re, -127.f, 127.f) * inv, std::clamp(im, -127.f, 127.f) * inv);
			}
		} else
			for (size_t i = 0; i < n; i++) x[i] = cf(iq[2 * i], iq[2 * i + 1]);
		const std::vector<cf> *src = &x;
		if (rs) {
			y.clear();
			up.process(x.data(), n, y);
			src = &y;
		}
		if (!ch) {
			// CNR reference (SPEC §8): the signal as it enters the channel, i.e. AFTER the TX interpolator, at
			// the radio rate. Its images (>= 38 dB down for hb54) add < 0.001 dB, so total = in-band power.
			double p = 0, p27 = 0;
			for (const cf &v : *src) p += norm2(v);
			for (const cf &v : x) p27 += norm2(v);
			cc.sig_power = p / double(src->size());
			res.tx_interp_gain_db = 10 * std::log10(cc.sig_power / (p27 / double(n)));
			ch.reset(new Channel(cc));
		}
		z.clear();
		ch->process(src->data(), src->size(), z);
		const std::vector<cf> *rin = &z;
		if (adc) {
			if (adc_k == 0) {
				double pz = 0;
				for (const cf &v : z) pz += norm2(v);
				adc_k = 32767.0 * std::pow(10.0, cfg.rx_dbfs / 20) / std::sqrt(pz / double(z.size()));
			}
			q.resize(2 * z.size());
			za.resize(z.size());
			for (size_t i = 0; i < z.size(); i++) {
				const float re = std::nearbyint(float(z[i].real() * adc_k)), im = std::nearbyint(float(z[i].imag() * adc_k));
				adc_clip += (std::fabs(re) > 32767) + (std::fabs(im) > 32767);
				q[2 * i] = int16_t(std::clamp(re, -32767.f, 32767.f));
				q[2 * i + 1] = int16_t(std::clamp(im, -32767.f, 32767.f));
				za[i] = cf(q[2 * i], q[2 * i + 1]);
			}
			adc_n += 2.0 * double(z.size());
			if (rs && !rx_at_radio) {
				w.clear();
				auto t0 = clk::now();
				dn.process(za.data(), za.size(), w);
				res.rs_seconds += std::chrono::duration<double>(clk::now() - t0).count();
			}
			const bool raw = !rs || rx_at_radio;
			const size_t nn = raw ? z.size() : w.size();
			for (size_t o = 0; o < nn; o += cfg.chunk) {
				size_t k = std::min(cfg.chunk, nn - o);
				auto t0 = clk::now();
				if (raw) rx.push(q.data() + 2 * o, k);
				else rx.push(w.data() + o, k);
				res.rx_seconds += std::chrono::duration<double>(clk::now() - t0).count();
			}
			continue;
		}
		if (rs) {
			w.clear();
			auto t0 = clk::now();
			dn.process(z.data(), z.size(), w);
			res.rs_seconds += std::chrono::duration<double>(clk::now() - t0).count();
			rin = &w;
		}
		if (cfg.rx_cs16) {
			q.resize(2 * rin->size());
			for (size_t i = 0; i < rin->size(); i++) {
				q[2 * i] = int16_t(std::clamp(std::nearbyint((*rin)[i].real()), -32767.f, 32767.f));
				q[2 * i + 1] = int16_t(std::clamp(std::nearbyint((*rin)[i].imag()), -32767.f, 32767.f));
			}
		}
		for (size_t o = 0; o < rin->size(); o += cfg.chunk) {
			size_t k = std::min(cfg.chunk, rin->size() - o);
			auto t0 = clk::now();
			if (cfg.rx_cs16) rx.push(q.data() + 2 * o, k);
			else rx.push(rin->data() + o, k);
			res.rx_seconds += std::chrono::duration<double>(clk::now() - t0).count();
		}
	}
	res.expected = cfg.frames - 1;
	res.mer_db = res.locked ? mer_sum / res.locked : 0;
	res.signal_seconds = double(nsig) / FS;
	res.bit_exact = res.locked == res.expected && res.cell_err == 0;
	if (npic) {
		res.psnr_y = psnr_of(m_y / npic);
		res.psnr_cb = psnr_of(m_cb / npic);
		res.psnr_cr = psnr_of(m_cr / npic);
		res.psnr_codec_y = psnr_of(c_y / npic);
		res.psnr_codec_cb = psnr_of(c_cb / npic);
		res.psnr_codec_cr = psnr_of(c_cr / npic);
		res.psnr_ch_y = psnr_of(ch_y / npic);
	}
	res.recon_exact = npic > 0 && npic == res.locked && exact;
	res.tx_clipped = tx.clipped();
	res.adc_clip = adc_n ? adc_clip / adc_n : 0;
	res.cs8_clip = cs8_clip / (2.0 * double(nsig));
	res.cfo_hz = rx.stats().cfo_hz;
	res.sfo_ppm = rx.stats().sfo_ppm;
	res.acquisitions = rx.stats().acquisitions;
	res.sync_miss = rx.stats().sync_miss;
	return res;
}

}  // namespace hdz
