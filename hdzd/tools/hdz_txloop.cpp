// SPDX-License-Identifier: MPL-2.0
// hdz_txloop: the board TX loop for the VSPA image's DAC playback (SPEC §7).
//
//   Tx (pre-emphasis for the hb54 ×2) -> 27 MS/s cs16 -> cs8 quantiser (RMS 32 LSB, clip ±127, SPEC §7)
//   -> hb54 ×2 to 54 MS/s, applied CIRCULARLY over the whole loop -> ×128 -> cs16 LE (I, Q) at 54 MS/s.
//
// The VSPA only fetches and plays it (no ×2 on the VSPA). Default loop: 4 frames
// (counter 0..3, 4 × 426 = 1 704 symbols = 3 598 848 samples = 7 029 × 512-sample fetches, 14.4 MB). The symbol
// count must be a multiple of 4 for a whole number of 256/512-sample fetches (2 112 = 64 × 33 samples per symbol);
// 7 frames (one fc mod 7 cycle incl. the 427-symbol frame) give 6 300 096 samples, a multiple of 64 only.
// The loop is seamless: the ×2 runs over it as a ring, so the wrap point is an ordinary sample. The receiver
// takes L from the info block and accepts the counter step back to 0.
//
//   hdz_txloop OUT.cs16 [--frames 4] [--rms 32] [--pad N] [--conj] [--check]
//     --pad N:  round the sample count up to a multiple of N by repeating the start (default 1 = none; the
//               image's fetch granularity is given by vspa/image; padding breaks seamlessness, so prefer N | count)
//     --repeat R: write the loop R times (e.g. 2: 4 frames twice = 7 029 commands of 1 024 samples, 28.8 MB)
//     --conj:   write the conjugated loop (this board mirrors the spectrum between card 0 TX and card 1 RX; the app
//               uses it); --check looks at the unconjugated samples
//     --check:  decimate the file back with hb54 ÷2 and run it twice through the fx receiver (RxFx at 54 MS/s):
//               lock, frames with info ok, MER. Exit 1 on failure.
#include "hdz_rx.h"
#include "hdz_resample.h"
#include "hdz_tx.h"
#include "../model/hdz_rx_fx.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

using namespace hdz;

int main(int argc, char **argv) {
	if (argc < 2) {
		fprintf(stderr, "usage: hdz_txloop OUT.cs16 [--frames 4] [--rms 32] [--pad N] [--repeat R] [--conj] [--check]\n");
		return 2;
	}
	std::string out = argv[1];
	int frames = 4, rms = 32, pad = 1, repeat = 1, fs = 54;
	bool check = false, conj = false;
	for (int i = 2; i < argc; i++) {
		const std::string a = argv[i];
		if (a == "--frames" && i + 1 < argc) frames = atoi(argv[++i]);
		else if (a == "--rms" && i + 1 < argc) rms = atoi(argv[++i]);
		else if (a == "--pad" && i + 1 < argc) pad = atoi(argv[++i]);
		else if (a == "--repeat" && i + 1 < argc) repeat = atoi(argv[++i]);
		else if (a == "--fs" && i + 1 < argc) fs = atoi(argv[++i]);   // 54 (default) or 27: no x2, no pre-emphasis, Tx output as is (stock-path tests)
		else if (a == "--conj") conj = true;
		else if (a == "--check") check = true;
		else { fprintf(stderr, "unknown argument %s\n", a.c_str()); return 2; }
	}

	// 1. 27 MS/s frames with the hb54 pre-emphasis, quantised to cs8 (kept on the cs8 scale)
	if (fs != 54 && fs != 27) { fprintf(stderr, "--fs 54|27\n"); return 2; }
	Tx tx;
	if (fs == 54) tx.set_preemph(hb54_taps(), 2);
	std::vector<int16_t> iq;
	std::vector<cf> x;
	const float s = float(rms) / 4096.f;
	size_t clip = 0;
	std::vector<int> lens;
	for (int f = 0; f < frames; f++) {
		iq.clear();
		lens.push_back(tx.next_frame(iq));
		for (size_t i = 0; i < iq.size() / 2; i++) {
			const float re = std::nearbyint(iq[2 * i] * s), im = std::nearbyint(iq[2 * i + 1] * s);
			clip += (std::fabs(re) > 127) + (std::fabs(im) > 127);
			x.emplace_back(std::clamp(re, -127.f, 127.f), std::clamp(im, -127.f, 127.f));
		}
	}
	const size_t n27 = x.size();

	// 2. circular hb54 ×2: run over [x x], keep the second half (the filter state then holds the loop's tail).
	//    --fs 27: the cs8 loop itself (×128), no interpolation
	std::vector<cf> xx(x);
	xx.insert(xx.end(), x.begin(), x.end());
	Resampler up(2, 1, hb54_taps());
	std::vector<cf> y;
	up.process(xx.data(), xx.size(), y);
	if (fs == 27) { y.assign(x.begin(), x.end()); y.insert(y.end(), x.begin(), x.end()); }
	const size_t n54 = fs == 27 ? n27 : 2 * n27;
	if (y.size() < 2 * n54) { fprintf(stderr, "interpolator returned %zu of %zu\n", y.size(), 2 * n54); return 1; }
	std::vector<int16_t> o(2 * n54);
	double p = 0;
	size_t clip16 = 0;
	for (size_t i = 0; i < n54; i++) {
		const cf v = y[n54 + i] * 128.f;   // cs8 << 7 scale (SPEC §7: cs8 = cs16 >> 7)
		p += double(v.real()) * v.real() + double(v.imag()) * v.imag();
		const float re = std::nearbyint(v.real()), im = std::nearbyint(v.imag());
		clip16 += (std::fabs(re) > 32767) + (std::fabs(im) > 32767);
		o[2 * i] = int16_t(std::clamp(re, -32767.f, 32767.f));
		o[2 * i + 1] = int16_t(std::clamp(im, -32767.f, 32767.f));
	}
	size_t total = n54;
	if (pad > 1 && total % pad) {
		const size_t add = pad - total % pad;
		for (size_t i = 0; i < add; i++) { o.push_back(o[2 * i]); o.push_back(o[2 * i + 1]); }
		total += add;
	}
	const size_t padded = total - n54;
	if (repeat > 1) {
		const size_t one = o.size();
		for (int r = 1; r < repeat; r++) o.insert(o.end(), o.begin(), o.begin() + one);
		total *= repeat;
	}
	FILE *f = fopen(out.c_str(), "wb");
	if (!f) { perror(out.c_str()); return 1; }
	if (conj) for (size_t i = 1; i < o.size(); i += 2) o[i] = int16_t(-o[i]);
	fwrite(o.data(), sizeof(int16_t), o.size(), f);
	if (conj) for (size_t i = 1; i < o.size(); i += 2) o[i] = int16_t(-o[i]);
	fclose(f);
	int syms = 0;
	for (int l : lens) syms += l;
	printf("{\"file\":\"%s\",\"frames\":%d,\"symbols\":%d,\"samples\":%zu,\"fs_msps\":%d,\"bytes\":%zu,\"padded\":%zu,\"repeat\":%d,"
	       "\"rms_dbfs\":%.2f,\"cs8_clip\":%.2e,\"cs16_clip\":%zu,\"seconds\":%.6f}\n",
	       out.c_str(), frames, syms, total, fs, total * 4, padded, repeat, 10 * std::log10(p / double(n54) / (32768.0 * 32768.0)),
	       double(clip) / double(2 * n27), clip16, double(total) / (fs * 1e6));

	if (!check) return 0;
	// 3. loop it twice through the fx receiver at 54 MS/s (its own decimator + AGC), no channel
	RxConfig rc;
	RxFxConfig fc;
	fc.in_fs = fs == 27 ? FS : 54e6;
	RxFx rx(rc, fc);
	int ok = 0, bad = 0;
	float mer_min = 99;
	rx.on_frame = [&](const RxFrame &fr) {
		if (fr.info_ok) { ok++; mer_min = std::min(mer_min, fr.mer_db); } else bad++;
		fprintf(stderr, "  frame fc %u info %s MER %.1f dB\n", (unsigned)fr.info.frame_counter, fr.info_ok ? "ok" : "FAIL", fr.mer_db);
	};
	for (int r = 0; r < 2; r++) rx.push(o.data(), total);
	const bool pass = ok >= frames && bad == 0 && rx.stats().frame_lock;
	printf("check: frames ok %d bad %d, MER min %.1f dB, lock %d -> RESULT %s\n", ok, bad, mer_min,
	       (int)rx.stats().frame_lock, pass ? "PASS" : "FAIL");
	return pass ? 0 : 1;
}
