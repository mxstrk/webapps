// SPDX-License-Identifier: MPL-2.0
// hdzd: self test of the HDZ-B host modem. `make selftest` -> RESULT: PASS/FAIL
// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
#include "hdz_phy.h"
#include "hdz_resample.h"
#include "hdz_rx.h"
#include "hdz_rx_fx.h"
#include "hdz_tx.h"

#include <cmath>
#include <cstdio>
#include <random>
#include <string>

using namespace hdz;

static int fails = 0;
static void check(bool ok, const char *what, const std::string &detail = "") {
	std::printf("%s  %s%s%s\n", ok ? "ok  " : "FAIL", what, detail.empty() ? "" : "  ", detail.c_str());
	if (!ok) fails++;
}

static std::string bits(const std::vector<uint8_t> &v) {
	std::string s;
	for (size_t i = 0; i < v.size(); i++) {
		if (i && i % 4 == 0) s += ' ';
		s += char('0' + v[i]);
	}
	return s;
}

// worst stop-band gain (dB rel. DC) of a prototype at rate fs_p, from f_stop to f_end
static double stopband_db(const std::vector<float> &h, double fs_p, double f_stop, double f_end, int npts) {
	double dc = 0;
	for (float v : h) dc += v;
	double worst = 0;
	for (int k = 0; k < npts; k++) {
		double f = f_stop + (f_end - f_stop) * k / (npts - 1);
		double w = 2 * M_PI * f / fs_p, re = 0, im = 0;
		// Goertzel-free direct sum with a rotating phasor (double)
		double c = std::cos(w), s = std::sin(w), pr = 1, pi = 0;
		for (float v : h) {
			re += v * pr;
			im -= v * pi;
			double t = pr * c - pi * s;
			pi = pr * s + pi * c;
			pr = t;
		}
		worst = std::max(worst, std::hypot(re, im) / std::fabs(dc));
	}
	return 20 * std::log10(worst + 1e-30);
}

static double passband_ripple_db(const std::vector<float> &h, double fs_p, double f_pass) {
	double dc = 0;
	for (float v : h) dc += v;
	double lo = 1e9, hi = -1e9;
	for (int k = 0; k <= 50; k++) {
		double f = f_pass * k / 50, w = 2 * M_PI * f / fs_p, re = 0, im = 0;
		for (size_t n = 0; n < h.size(); n++) {
			re += h[n] * std::cos(w * n);
			im -= h[n] * std::sin(w * n);
		}
		double g = 20 * std::log10(std::hypot(re, im) / std::fabs(dc));
		lo = std::min(lo, g);
		hi = std::max(hi, g);
	}
	return hi - lo;
}

int main() {
	char tmp[256];
	// --- sequences ---
	check(bits(prbs15(16)) == "0000 0011 1111 0110", "prbs15 first 16", bits(prbs15(16)));
	check(bits(prbs11(16)) == "1111 1111 1110 0110", "prbs11 first 16", bits(prbs11(16)));

	// --- carrier sets ---
	const Layout &L = layout();
	check(L.active.size() == 877, "|A| = 877");
	check(L.comb.size() == 111, "|C| = 111");
	check(L.spil[0].size() == 28 && L.spil[1].size() == 28 && L.spil[2].size() == 28 && L.spil[3].size() == 27,
	      "|S_p| = 28 28 28 27");
	check(L.data[0].size() == 822 && L.data[1].size() == 822 && L.data[2].size() == 822 && L.data[3].size() == 823,
	      "|D_p| = 822 822 822 823");
	const int spec_P[24] = {-440, -402, -363, -325, -287, -249, -210, -173, -134, -96, -57, -19,
	                        19,   57,   96,   134,  173,  210,  249,  287,  325,  363,  402, 440};
	bool pok = true;
	for (int i = 0; i < 24; i++) pok &= L.cpil[i] == spec_P[i] && (((L.cpil[i] % 8) + 8) % 8) != 4;
	check(pok, "continual pilots = SPEC §2 list (generated)");
	bool desc = true;
	for (int p = 0; p < 4; p++)
		for (size_t c = 1; c < L.data[p].size(); c++) desc &= L.data[p][c] < L.data[p][c - 1];
	check(desc, "data cells K-descending");

	// --- mappings ---
	bool qok = true;
	for (int n = 0; n < 16; n++) qok &= qam16_decide(qam16_map(uint8_t(n))) == n;
	double pw = 0;
	for (int n = 0; n < 16; n++) pw += std::norm(qam16_map(uint8_t(n)));
	check(qok && std::fabs(pw / 16 - 1) < 1e-6, "16QAM map/decide round trip, unit power");
	bool aok = true;
	for (int q1 = 0; q1 < 2; q1++)
		for (int q0 = 0; q0 < 2; q0++) {
			uint8_t m = axis_m_from_bits(q1, q0);
			int a, b;
			axis_bits_from_m(m, a, b);
			aok &= a == q1 && b == q0;
			aok &= axis_m_from_nibble(qam16_decide(axis_map(m))) == m;
			aok &= std::fabs(std::norm(axis_map(m)) - 1.3f) < 1e-5;
		}
	// Gray: neighbours (m, m+1) differ in one bit
	for (int m = 0; m < 4; m++) {
		int a1, b1, a2, b2;
		axis_bits_from_m(uint8_t(m), a1, b1);
		axis_bits_from_m(uint8_t((m + 1) & 3), a2, b2);
		aok &= ((a1 ^ a2) + (b1 ^ b2)) == 1;
	}
	check(aok, "axis-QPSK bits<->m, Gray, from 16QAM nibble, power 1.3");

	// --- info block ---
	const uint8_t s9[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
	check(crc16_ccitt_false(s9, 9) == 0x29B1, "CRC-16/CCITT-FALSE('123456789') = 0x29B1");
	InfoBlock ib;
	ib.frame_counter = 0xBEEF;
	ib.L = 427;
	InfoBlock ob;
	check(info_unpack(info_pack(ib), ob) && ob.frame_counter == 0xBEEF && ob.L == 427, "info pack/unpack");
	{
		std::mt19937 rng(7);
		std::normal_distribution<float> nd(0, 1);
		int errs = 0, trials = 200, hard_errs = 0;
		for (int t = 0; t < trials; t++) {
			std::vector<uint8_t> b(102);
			for (int i = 0; i < 96; i++) b[i] = rng() & 1;
			auto c = conv_encode(b);
			std::vector<float> soft(c.size()), hard(c.size());
			const float sigma = 0.75f;   // Eb/N0 = 1/(2 R sigma^2) = 2.5 dB
			for (size_t i = 0; i < c.size(); i++) {
				soft[i] = (c[i] ? 1.f : -1.f) + sigma * nd(rng);
				hard[i] = (rng() % 100 < 3) ? (c[i] ? -1.f : 1.f) : (c[i] ? 1.f : -1.f);   // 3 % flips
			}
			auto d = viterbi_decode(soft, 102), dh = viterbi_decode(hard, 102);
			for (int i = 0; i < 96; i++) { errs += d[i] != b[i]; hard_errs += dh[i] != b[i]; }
		}
		std::snprintf(tmp, sizeof tmp, "soft 2.5 dB: %d/%d bit errors, hard 3%% flips: %d", errs, trials * 96, hard_errs);
		check(errs < trials * 96 / 1000 && hard_errs < trials * 96 / 1000, "Viterbi K=7 on noisy bits", tmp);
	}

	// --- FFT ---
	{
		Fft fft;
		std::vector<cf> x(N), X(N), xr(N);
		std::mt19937 rng(3);
		std::normal_distribution<float> nd(0, 1);
		for (auto &v : x) v = cf(nd(rng), nd(rng));
		fft.forward(x.data(), X.data());
		double emax = 0;
		for (int k = 0; k < N; k += 37) {
			std::complex<double> s(0, 0);
			for (int n = 0; n < N; n++) s += std::complex<double>(x[n]) * std::polar(1.0, -2 * M_PI * double(k) * n / N);
			emax = std::max(emax, std::abs(s - std::complex<double>(X[k])) / 32.0);
		}
		fft.inverse(X.data(), xr.data());
		double er = 0;
		for (int n = 0; n < N; n++) er = std::max(er, double(std::abs(xr[n] / float(N) - x[n])));
		std::snprintf(tmp, sizeof tmp, "vs DFT %.1e, round trip %.1e", emax, er);
		check(emax < 1e-4 && er < 1e-5, "FFT 1024", tmp);
	}

	// --- resampler designs: own Kaiser designs >= 60 dB from the image edge on; hb54 (clock plan) as delivered ---
	{
		struct D { int L, M; double fs_in; const char *name; } ds[] = {
			{256, 225, 27e6, "Kaiser 27 -> 30.72"}, {225, 256, 30.72e6, "Kaiser 30.72 -> 27"},
			{3, 2, 27e6, "Kaiser 27 -> 40.5"}, {2, 3, 40.5e6, "Kaiser 40.5 -> 27"},
			{2, 1, 27e6, "Kaiser 27 -> 54"}, {1, 2, 54e6, "Kaiser 54 -> 27"}};
		for (auto &d : ds) {
			auto h = Resampler::design(d.L, d.M, d.fs_in);
			const double fs_p = d.L * d.fs_in;
			// stop band from 15.25 MHz to 4x the higher rate (beyond that the Kaiser floor only falls),
			// at most to fs_p/2 (the prototype's response is periodic in fs_p)
			double f_end = std::min(fs_p / 2, 4 * std::max(d.fs_in, d.fs_in * d.L / d.M));
			double sb = stopband_db(h, fs_p, 15.25e6, f_end, 1500);
			double rp = passband_ripple_db(h, fs_p, 11.75e6);
			std::snprintf(tmp, sizeof tmp, "%d taps/out, stop %.1f dB, ripple %.3f dB", int(h.size() / d.L), sb, rp);
			check(sb < -60 && rp < 0.1, d.name, tmp);
		}
		// hb54 at 54 MS/s: stop band 15.2 .. 27 MHz (everything up to the input Nyquist folds onto 27 MS/s)
		const auto &h = hb54_taps();
		double sum = 0;
		for (float v : h) sum += v;
		double sb = stopband_db(h, 54e6, 15.2e6, 27e6, 1500);
		double rp = passband_ripple_db(h, 54e6, 11.75e6);
		std::snprintf(tmp, sizeof tmp, "32 taps, sum %.6f, stop %.1f dB, ripple %.3f dB (clock plan target >= 50 / <= 0.2)",
		              sum, sb, rp);
		check(h.size() == 32 && std::fabs(sum - 1) < 1e-5 && sb < -45 && rp < 0.4, "hb54 (54 -> 27 ÷2, as delivered)", tmp);
	}

	// --- loops ---
	{
		LoopCfg c;
		c.frames = 4;
		c.psnr = true;
		auto r = loop_run(c);
		std::snprintf(tmp, sizeof tmp, "PSNR Y/Cb/Cr %.2f / %.2f / %.2f dB vs source (= codec alone %.2f / %.2f / %.2f)",
		              r.psnr_y, r.psnr_cb, r.psnr_cr, r.psnr_codec_y, r.psnr_codec_cb, r.psnr_codec_cr);
		check(r.recon_exact && r.psnr_y == r.psnr_codec_y && r.psnr_y > 15,
		      "clean loop decodes to the encoder's own reconstruction bit-exactly", tmp);
		std::snprintf(tmp, sizeof tmp, "locked %d/%d, cell errors %.0f, MER %.1f dB, clipped %d", r.locked, r.expected,
		              r.cell_err, r.mer_db, r.tx_clipped);
		check(r.bit_exact, "clean loop 27 MS/s bit-exact", tmp);
	}
	{
		LoopCfg c;
		c.frames = 3;
		c.radio_fs = 54e6;
		c.chunk = 777;            // odd block size through the streaming interfaces
		auto r = loop_run(c);
		std::snprintf(tmp, sizeof tmp, "locked %d/%d, cell errors %.0f, MER %.1f dB", r.locked, r.expected, r.cell_err,
		              r.mer_db);
		check(r.bit_exact && r.mer_db > 35, "clean loop via 54 MS/s x2/÷2 (hb54), 777-sample pushes, bit-exact", tmp);
	}
	{
		LoopCfg c;
		c.frames = 3;
		c.radio_fs = 30.72e6;
		c.chunk = 4099;
		auto r = loop_run(c);
		std::snprintf(tmp, sizeof tmp, "locked %d/%d, cell errors %.0f, MER %.1f dB", r.locked, r.expected, r.cell_err,
		              r.mer_db);
		check(r.bit_exact && r.mer_db > 50, "clean loop via 30.72 MS/s (secondary), bit-exact", tmp);
	}
	{
		LoopCfg c;                // 54 MS/s board path: pre-emphasis (auto) + cs8 = cs16 >> 7, no noise
		c.frames = 3;
		c.radio_fs = 54e6;
		c.cs8_rms = 32;
		auto r = loop_run(c);
		std::snprintf(tmp, sizeof tmp, "pre-emphasis %s, in-band power after x2 %+.3f dB vs buffer, MER %.1f dB, clip %.1e",
		              r.preemph ? "on" : "OFF", r.tx_interp_gain_db, r.mer_db, r.cs8_clip);
		check(r.preemph && r.bit_exact && r.mer_db > 36 && r.tx_interp_gain_db < -0.15 && r.tx_interp_gain_db > -0.2,
		      "54 MS/s + cs8 (32 LSB RMS) + hb54 pre-emphasis, bit-exact", tmp);
	}
	for (double rate : {0.0, 54e6}) {
		LoopCfg c;
		c.frames = 6;
		c.radio_fs = rate;
		c.ch.cnr_db = 14;
		c.ch.cfo_hz = 50e3;
		c.ch.sfo_ppm = 20;
		auto r = loop_run(c);
		std::snprintf(tmp, sizeof tmp, "locked %d/%d, CER %.2e, MER %.1f dB, CFO %.0f Hz, SFO %.2f ppm", r.locked,
		              r.expected, r.cells ? r.cell_err / r.cells : 1.0, r.mer_db, r.cfo_hz, r.sfo_ppm);
		check(r.locked == r.expected,
		      rate ? "14 dB loop @54 MS/s, CFO +50 kHz, SFO +20 ppm: lock" : "14 dB loop @27 MS/s, CFO +50 kHz, SFO +20 ppm: lock",
		      tmp);
	}

	// model/RxFx (VSPA numerics of TRACK): bit-exact primitives are gated by `make modelcheck`; here the chain
	{
		auto fxf = [](double fs) {
			return [fs](const RxConfig &rc) -> std::unique_ptr<RxBase> {
				RxFxConfig fc;
				fc.in_fs = fs;
				return std::unique_ptr<RxBase>(new RxFx(rc, fc));
			};
		};
		vspa::cq a[1024], y[1024];
		for (int i = 0; i < 1024; i++) a[i] = vspa::cq(i == 3 ? 0.25f : 0.f, 0.f);
		vspa::fft_sc128_br(a, y);
		bool ok = true;   // impulse at n = 3 -> 0.25/128 e^{-j 2 pi 3 k/1024} at bitrev position of k
		for (int k = 0; k < 1024; k++) {
			const double ph = -2 * M_PI * 3 * k / 1024.0;
			const vspa::cq v = y[vspa::bitrev10(k)];
			ok = ok && std::fabs(v.real() - 0.25 / 128 * std::cos(ph)) < 2.5e-4 && std::fabs(v.imag() - 0.25 / 128 * std::sin(ph)) < 2.5e-4;
		}
		check(ok, "fx FFT sc128: impulse -> twiddle row, bit-reversed order");
		LoopCfg c;
		c.frames = 4;
		c.radio_fs = 54e6;
		c.rx_factory = fxf(54e6);
		auto r = loop_run(c);
		std::snprintf(tmp, sizeof tmp, "locked %d/%d, MER %.1f dB", r.locked, r.expected, r.mer_db);
		check(r.bit_exact && r.mer_db > 35, "fx clean loop via 54 MS/s ADC + vendor decimator model, bit-exact", tmp);
		c.radio_fs = 0;
		c.rx_factory = fxf(FS);
		c.rx_dbfs = -30;
		r = loop_run(c);
		std::snprintf(tmp, sizeof tmp, "locked %d/%d, MER %.1f dB", r.locked, r.expected, r.mer_db);
		check(r.bit_exact && r.mer_db > 30, "fx clean loop 27 MS/s at -30 dBFS (no AGC), bit-exact", tmp);
		c.frames = 6;
		c.radio_fs = 54e6;
		c.rx_factory = fxf(54e6);
		c.rx_dbfs = -6;
		c.ch.cnr_db = 14;
		c.ch.cfo_hz = 50e3;
		c.ch.sfo_ppm = -20;
		r = loop_run(c);
		std::snprintf(tmp, sizeof tmp, "locked %d/%d, CER %.2e, MER %.1f dB", r.locked, r.expected,
		              r.cells ? r.cell_err / r.cells : 1.0, r.mer_db);
		check(r.locked == r.expected && r.mer_db > 14, "fx 14 dB loop @54 MS/s, -6 dBFS, CFO +50 kHz, SFO -20 ppm: lock", tmp);
	}

	std::printf("RESULT: %s\n", fails ? "FAIL" : "PASS");
	return fails ? 1 : 0;
}
