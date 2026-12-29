// SPDX-License-Identifier: MPL-2.0
// hdzd: picture-codec test bench (host only).
//
//   pic_test [--out DIR]     PSNR at zero cell errors and at random cell errors, timings, snapshots in DIR
//                            (default build/)
//   pic_test --dump DIR      write the training/test pictures as I420 .yuv for tools/gen_alloc.py
//
// Cell error model: a cell error flips exactly one of the cell's 4 bits, chosen uniformly (the 16QAM mapping of
// SPEC §4 is Gray per axis, so a nearest-neighbour decision error flips one bit). Errors are independent per cell.
// "flags": unit_bad is set for exactly the units that contain an error (an ideal detector; an upper bound).
#include "../src/hdz_pic.h"
#include "../src/hdz_pic_tables.h"
#include "../src/hdz_testcard.h"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <string>
#include <sys/stat.h>

using namespace hdz;

namespace {

struct pic { std::string name; bool train; };

const pic k_pics[] = {
	{"testcard_0000", true}, {"testcard_0050", true}, {"testcard_0333", true},
	{"fpv_scene_1", true},   {"fpv_scene_2", true},   {"fractal_1", true},     {"fractal_2", true},
	{"shapes_1", true},      {"shapes_2", true},      {"gradients_1", true},
	{"testcard_0777", false}, {"fpv_scene_3", false}, {"fractal_3", false},    {"shapes_3", false},
	{"gradients_2", false},  {"white_noise_1", false},
};

bool make_pic(const std::string& name, hdz_frame& f) {
	const size_t us = name.rfind('_');
	const std::string base = name.substr(0, us);
	const uint32_t n = uint32_t(std::strtoul(name.c_str() + us + 1, nullptr, 10));
	if (base == "testcard") { hdz_testcard(n, f); return true; }
	const synth all[] = {synth::fpv_scene, synth::fractal, synth::shapes, synth::gradients, synth::white_noise};
	for (synth s : all)
		if (base == synth_name(s)) { hdz_synth(s, n, f); return true; }
	return false;
}

double mse(const std::vector<uint8_t>& a, const std::vector<uint8_t>& b) {
	double s = 0;
	for (size_t i = 0; i < a.size(); i++) { const double d = double(a[i]) - b[i]; s += d * d; }
	return s / double(a.size());
}
double psnr(double m) { return m <= 0 ? 99.0 : 10.0 * std::log10(255.0 * 255.0 / m); }

void write_ppm(const std::string& path, const hdz_frame& f) {
	std::vector<uint8_t> rgb;
	hdz_frame_to_rgb(f, rgb);
	FILE* fp = std::fopen(path.c_str(), "wb");
	if (!fp) { std::perror(path.c_str()); return; }
	std::fprintf(fp, "P6\n%d %d\n255\n", f.w, f.h);
	std::fwrite(rgb.data(), 1, rgb.size(), fp);
	std::fclose(fp);
}

void write_yuv(const std::string& path, const hdz_frame& f) {
	FILE* fp = std::fopen(path.c_str(), "wb");
	if (!fp) { std::perror(path.c_str()); std::exit(1); }
	std::fwrite(f.y.data(), 1, f.y.size(), fp);
	std::fwrite(f.cb.data(), 1, f.cb.size(), fp);
	std::fwrite(f.cr.data(), 1, f.cr.size(), fp);
	std::fclose(fp);
}

// Inject cell errors at rate p; returns the number of errored cells, sets flags for the hit units.
int inject(std::vector<uint8_t>& nib, double p, std::mt19937_64& rng, std::vector<uint8_t>& flags) {
	flags.assign(UNITS, 0);
	if (p <= 0) return 0;
	std::geometric_distribution<long> gap(p);
	std::uniform_int_distribution<int> bit(0, 3);
	int n = 0;
	for (long i = gap(rng); i < long(nib.size()); i += 1 + gap(rng)) {
		nib[size_t(i)] ^= uint8_t(1u << bit(rng));
		flags[size_t(i) / CELLS_PER_UNIT] = 1;
		n++;
	}
	return n;
}

// Float reference decoder (exact IDCT, same bit format) to measure the loss of the fixed-point IDCT.
void decode_float(const std::vector<uint8_t>& nib, hdz_frame& out) {
	out.w = PIC_W; out.h = PIC_H; out.alloc();
	auto basis = [](int n, int k, int x) {
		return (k ? std::sqrt(2.0 / n) : std::sqrt(1.0 / n)) * std::cos((2 * x + 1) * k * M_PI / (2 * n));
	};
	size_t pos = 0;
	auto get = [&](int b) {
		uint32_t v = 0;
		for (int i = 0; i < b; i++, pos++) v = (v << 1) | ((nib[pos >> 2] >> (3 - (pos & 3))) & 1u);
		return int32_t(v << (32 - b)) >> (32 - b);
	};
	auto blk = [&](int rows, const uint8_t* zz, const uint8_t* B, const uint16_t* Q, int n, uint8_t* px, int stride) {
		double F[8][8] = {};
		for (int k = 0; k < n; k++)
			if (B[k]) F[zz[k] / 8][zz[k] % 8] = double(get(B[k]) * int(Q[k]));
		for (int y = 0; y < rows; y++)
			for (int x = 0; x < 8; x++) {
				double s = 128;
				for (int v = 0; v < rows; v++)
					for (int u = 0; u < 8; u++) s += F[v][u] * basis(rows, v, y) * basis(8, u, x);
				px[y * stride + x] = uint8_t(std::min(255.0, std::max(0.0, std::floor(s + 0.5))));
			}
	};
	for (int u = 0; u < UNITS; u++) {
		const int uy = u / UNITS_X, ux = u % UNITS_X;
		uint8_t* y0 = &out.y[size_t(uy * 8) * PIC_W + ux * 16];
		blk(8, tables::ZZ_LUMA, tables::B_LUMA, tables::Q_LUMA, 64, y0, PIC_W);
		blk(8, tables::ZZ_LUMA, tables::B_LUMA, tables::Q_LUMA, 64, y0 + 8, PIC_W);
		const size_t co = size_t(uy * 4) * (PIC_W / 2) + ux * 8;
		blk(4, tables::ZZ_CHROMA, tables::B_CHROMA, tables::Q_CHROMA, 32, &out.cb[co], PIC_W / 2);
		blk(4, tables::ZZ_CHROMA, tables::B_CHROMA, tables::Q_CHROMA, 32, &out.cr[co], PIC_W / 2);
	}
}

template <class F> double time_ms(int reps, F&& f) {
	const auto t0 = std::chrono::steady_clock::now();
	for (int i = 0; i < reps; i++) f();
	return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count() / reps;
}

int sanity() {
	int bad = 0;
	std::vector<uint8_t> nib;
	for (int v : {0, 1, 64, 127, 128, 129, 200, 254, 255}) {
		hdz_frame f; f.alloc(uint8_t(v));
		hdz_pic_encode(f, nib);
		if (nib.size() != size_t(PIC_CELLS)) { std::printf("FAIL size %zu\n", nib.size()); bad++; }
		for (uint8_t c : nib) if (c > 15) { std::printf("FAIL nibble > 15\n"); bad++; break; }
		if (v == 128) for (uint8_t c : nib) if (c) { std::printf("FAIL grey frame not all-zero\n"); bad++; break; }
		hdz_frame d;
		hdz_pic_decode(nib.data(), nullptr, d);
		int worst = 0;
		for (size_t i = 0; i < d.y.size(); i++) worst = std::max(worst, std::abs(int(d.y[i]) - v));
		for (size_t i = 0; i < d.cb.size(); i++) worst = std::max(worst, std::abs(int(d.cb[i]) - v));
		if (worst > 8) { std::printf("FAIL flat %d: max error %d\n", v, worst); bad++; }
	}
	// bit order: a flat white frame has the luma DC at its positive maximum region -> first stream bit (DC MSB,
	// two's complement sign) is 0, and a flat black frame has it 1: nibble 0 bit 3.
	hdz_frame f; f.alloc(0);
	hdz_pic_encode(f, nib);
	if (!(nib[0] & 8)) { std::printf("FAIL bit order: black DC sign not in nibble bit 3\n"); bad++; }
	std::printf("sanity: %s\n", bad ? "FAIL" : "ok");
	return bad;
}

} // namespace

int main(int argc, char** argv) {
	std::string out = "build", dump;
	for (int i = 1; i < argc; i++) {
		if (!std::strcmp(argv[i], "--out") && i + 1 < argc) out = argv[++i];
		else if (!std::strcmp(argv[i], "--dump") && i + 1 < argc) dump = argv[++i];
		else { std::fprintf(stderr, "usage: pic_test [--out DIR] | --dump DIR\n"); return 2; }
	}
	hdz_frame f, d;
	if (!dump.empty()) {
		mkdir(dump.c_str(), 0755);
		for (const pic& p : k_pics) {
			make_pic(p.name, f);
			write_yuv(dump + "/" + p.name + ".yuv", f);
			std::printf("%s/%s.yuv\n", dump.c_str(), p.name.c_str());
		}
		return 0;
	}
	mkdir(out.c_str(), 0755);
	std::printf("HDZ-B B720 picture codec, table version %d\n", hdz_pic_table_version());
	int fails = sanity();

	// ---- zero cell errors ----
	std::printf("\n## Zero cell errors (PSNR dB vs. the 4:2:0 input; float = exact-IDCT reference decoder)\n\n");
	std::printf("| picture | set | Y | Cb | Cr | Y float |\n|---|---|---|---|---|---|\n");
	std::vector<uint8_t> nib;
	double tr[3] = {}, te[3] = {};
	int ntr = 0, nte = 0;
	for (const pic& p : k_pics) {
		make_pic(p.name, f);
		hdz_pic_encode(f, nib);
		d = hdz_frame();
		hdz_pic_decode(nib.data(), nullptr, d);
		hdz_frame df;
		decode_float(nib, df);
		const double m[3] = {mse(f.y, d.y), mse(f.cb, d.cb), mse(f.cr, d.cr)};
		std::printf("| %s | %s | %.2f | %.2f | %.2f | %.2f |\n", p.name.c_str(), p.train ? "train" : "test",
		            psnr(m[0]), psnr(m[1]), psnr(m[2]), psnr(mse(f.y, df.y)));
		if (p.name != "white_noise_1")
			for (int c = 0; c < 3; c++) (p.train ? tr : te)[c] += m[c];
		if (p.name != "white_noise_1") (p.train ? ntr : nte)++;
		write_ppm(out + "/" + p.name + "_orig.ppm", f);
		write_ppm(out + "/" + p.name + "_dec.ppm", d);
	}
	std::printf("| **mean-MSE train** | | %.2f | %.2f | %.2f | |\n", psnr(tr[0] / ntr), psnr(tr[1] / ntr), psnr(tr[2] / ntr));
	std::printf("| **mean-MSE test (w/o white noise)** | | %.2f | %.2f | %.2f | |\n", psnr(te[0] / nte), psnr(te[1] / nte),
	            psnr(te[2] / nte));

	// ---- cell errors, stills ----
	const double cers[3] = {1e-4, 1e-3, 1e-2};
	std::printf("\n## Random cell errors, stills: PSNR-Y (dB), mean MSE over 3 error draws; "
	            "flags = ideal unit_bad, bad units mid-grey (no previous frame)\n\n");
	std::printf("| picture | clean | 1e-4 none | 1e-4 flags | 1e-3 none | 1e-3 flags | 1e-2 none | 1e-2 flags |\n");
	std::printf("|---|---|---|---|---|---|---|---|\n");
	const char* stills[] = {"testcard_0777", "fpv_scene_3", "fractal_3", "shapes_3"};
	std::mt19937_64 rng(12345);
	std::vector<uint8_t> flags;
	for (const char* nm : stills) {
		make_pic(nm, f);
		std::vector<uint8_t> clean;
		hdz_pic_encode(f, clean);
		d = hdz_frame();
		hdz_pic_decode(clean.data(), nullptr, d);
		std::printf("| %s | %.2f", nm, psnr(mse(f.y, d.y)));
		for (double p : cers) {
			double mn = 0, mf = 0;
			for (int t = 0; t < 3; t++) {
				nib = clean;
				inject(nib, p, rng, flags);
				d = hdz_frame();
				hdz_pic_decode(nib.data(), nullptr, d);
				mn += mse(f.y, d.y) / 3;
				if (t == 0 && !std::strcmp(nm, "fpv_scene_3"))
					write_ppm(out + "/" + nm + "_cer" + std::to_string(int(-std::log10(p) + 0.5)) + "_none.ppm", d);
				d = hdz_frame();
				hdz_pic_decode(nib.data(), flags.data(), d);
				mf += mse(f.y, d.y) / 3;
				if (t == 0 && !std::strcmp(nm, "fpv_scene_3"))
					write_ppm(out + "/" + nm + "_cer" + std::to_string(int(-std::log10(p) + 0.5)) + "_grey.ppm", d);
			}
			std::printf(" | %.2f | %.2f", psnr(mn), psnr(mf));
		}
		std::printf(" |\n");
	}

	// ---- cell errors, moving test card: decode into the same frame object (concealment = previous frame) ----
	std::printf("\n## Random cell errors, moving test card frames 1..60: mean PSNR-Y (dB); "
	            "flags = ideal unit_bad, concealed from the previous decoded frame\n\n");
	std::printf("| CER | none | flags (prev. frame) | errored cells/frame | flagged units/frame |\n|---|---|---|---|---|\n");
	for (double p : cers) {
		hdz_frame dn, dfl;
		double mn = 0, mf = 0, ncell = 0, nunit = 0;
		for (uint32_t n = 0; n <= 60; n++) {
			make_pic("testcard_" + std::to_string(n), f);
			hdz_pic_encode(f, nib);
			if (n == 0) {   // clean first frame: the receiver has a picture to conceal from
				hdz_pic_decode(nib.data(), nullptr, dn);
				hdz_pic_decode(nib.data(), nullptr, dfl);
				continue;
			}
			ncell += inject(nib, p, rng, flags);
			for (uint8_t x : flags) nunit += x;
			hdz_pic_decode(nib.data(), nullptr, dn);
			hdz_pic_decode(nib.data(), flags.data(), dfl);
			mn += mse(f.y, dn.y) / 60;
			mf += mse(f.y, dfl.y) / 60;
		}
		const int e = int(-std::log10(p) + 0.5);
		write_ppm(out + "/testcard_seq60_cer" + std::to_string(e) + "_none.ppm", dn);
		write_ppm(out + "/testcard_seq60_cer" + std::to_string(e) + "_prev.ppm", dfl);
		std::printf("| 1e-%d | %.2f | %.2f | %.0f | %.0f |\n", e, psnr(mn), psnr(mf), ncell / 60, nunit / 60);
	}

	// ---- timing ----
	make_pic("fpv_scene_3", f);
	hdz_pic_encode(f, nib);
	const double te_ms = time_ms(10, [&] { hdz_pic_encode(f, nib); });
	const double td_ms = time_ms(50, [&] { hdz_pic_decode(nib.data(), nullptr, d); });
	std::printf("\n## Timing (x86 host, one thread)\n\nencode %.2f ms/frame, decode %.2f ms/frame\n", te_ms, td_ms);
	std::printf("\nsnapshots: %s/*.ppm\n", out.c_str());
	return fails ? 1 : 0;
}
