// SPDX-License-Identifier: MPL-2.0
// quick DSP harness: pattern -> composite -> FM -> AWGN -> receiver -> PSNR (host only)
#include "../src/pal.h"
#include "../src/rx.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>

using namespace fpvrx;

int main(int argc, char **argv) {
	double fs = argc > 1 ? atof(argv[1]) : 25e6;
	double cnr = argc > 2 ? atof(argv[2]) : 40;    // dB in fs bandwidth
	int frames = argc > 3 ? atoi(argv[3]) : 6;
	int conj = argc > 4 ? atoi(argv[4]) : 0;
	composite_gen gen(fs);
	fm_modulator mod(fs, 8e6, 0.0, 0.5f);
	rx_config rc;
	rc.fs_hz = fs;
	pal_receiver rx(rc);
	yuv_image ref;
	std::vector<uint8_t> RY, RCb, RCr;
	int got = 0;
	rx.on_frame = [&](const frame_out &f) {
		got++;
		// frame k in the stream carries the counter of the frame that was generated then
		int fn = (int)(f.sample_index / (fs * 0.04)) - 1;
		double best = 0, bc = 0, bcr = 0;
		int bf = 0;
		for(int d = -1; d <= 1; d++) {
			make_test_pattern(ref, fn + d);
			yuv_to_ycc8(ref, RY, RCb, RCr);
			double p = psnr_u8(RY, f.y, 720, 576, 16, 0, 704, 576);
			if(p > best) { best = p; bf = fn + d; bc = psnr_u8(RCb, f.cb, 720, 576, 16, 0, 704, 384); bcr = psnr_u8(RCr, f.cr, 720, 576, 16, 0, 704, 384); }
		}
		const rx_stats &s = rx.stats();
		printf("frame %llu (src %d) Y %.1f dB Cb %.1f Cr %.1f colour %d | pol %d depth %.2f MHz burst %.2f jit %.1f ns snr %.1f dB line %.4f us vs %llu resync %llu miss %llu\n",
		       (unsigned long long)f.seq, bf, best, bc, bcr, (int)f.colour, s.polarity, s.depth_mhz, s.burst_rel, s.edge_jitter_ns, s.snr_db, s.line_us,
		       (unsigned long long)s.vsyncs, (unsigned long long)s.field_resyncs, (unsigned long long)s.lines_missed);
		if(f.seq == 4) {
			FILE *o = fopen("/tmp/fpvrx_y.pgm", "wb");
			if(o) { fprintf(o, "P5 720 576 255\n"); fwrite(f.y.data(), 1, f.y.size(), o); fclose(o); }
		}
	};
	std::mt19937 rng(1);
	double sig_p = 2 * std::pow(0.5 * 32767, 2) / 2;   // per I/Q component: amp^2/2
	double sigma = std::sqrt(sig_p / std::pow(10, cnr / 10));
	std::normal_distribution<float> nd(0.f, (float)sigma);
	const size_t B = 65536;
	std::vector<float> comp(B);
	std::vector<int16_t> iq(2 * B);
	size_t total = (size_t)(frames * 0.04 * fs);
	for(size_t done = 0; done < total; done += B) {
		gen.generate(comp.data(), B);
		mod.run(comp.data(), iq.data(), B);
		for(size_t i = 0; i < 2 * B; i++) {
			float v = iq[i] + nd(rng);
			iq[i] = (int16_t)std::max(-32768.f, std::min(32767.f, v));
		}
		if(getenv("FPVRX_DC")) { int dc = atoi(getenv("FPVRX_DC")); for(size_t i = 0; i < B; i++) { iq[2 * i] = (int16_t)std::max(-32768, std::min(32767, iq[2 * i] + dc)); iq[2 * i + 1] = (int16_t)std::max(-32768, std::min(32767, iq[2 * i + 1] - dc / 2)); } }
		if(conj) for(size_t i = 0; i < B; i++) iq[2 * i + 1] = -iq[2 * i + 1];
		rx.push(iq.data(), B);
	}
	printf("frames %d, lines %llu hit %llu\n", got, (unsigned long long)rx.stats().lines, (unsigned long long)rx.stats().lines_hit);
	return got > 0 ? 0 : 1;
}
