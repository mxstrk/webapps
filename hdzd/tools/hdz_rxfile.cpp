// SPDX-License-Identifier: MPL-2.0
// hdz_rxfile: decode a cs16 capture (LE I,Q) with the host receivers — the "host fallback first" board check:
// stock librfnm stream (no own VSPA image), TX card 0 plays the hdz_txloop file, RX card 1 is captured
// to a cs16 file with any librfnm recorder, and this program decodes the capture offline.
//
//   hdz_rxfile IN.cs16 [--fs 54e6] [--rx fx|float] [--ppm DIR] [--iqswap] [--psnr]
//     --rx fx:    model/hdz_rx_fx (VSPA numerics, own ÷2 decimator + AGC at 54 MS/s)   [default]
//     --rx float: the float reference receiver (src/hdz_rx) after a hb54 ÷2 (54 MS/s) or straight (27 MS/s)
//     --iqswap:   swap I and Q on input (a swapped IQ shows as no lock)
//     --dc:       remove DC (one-pole IIR, time constant 2^16 samples) before the receiver: the RFNM RX
//                 carries a strong DC spur that would otherwise set the fx AGC level
//     --psnr:     PSNR-Y of each decoded picture against the test card of its frame counter
// Prints one line per frame and a JSON summary; exit 0 when at least one frame had info ok.
#include "hdz_pic.h"
#include "hdz_resample.h"
#include "hdz_rx.h"
#include "hdz_testcard.h"
#include "../model/hdz_rx_fx.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

using namespace hdz;

static void write_ppm(const std::string &path, const hdz_frame &f) {
	FILE *o = fopen(path.c_str(), "wb");
	if (!o) return;
	fprintf(o, "P6\n%d %d\n255\n", f.w, f.h);
	std::vector<uint8_t> row((size_t)f.w * 3);
	for (int y = 0; y < f.h; y++) {
		for (int x = 0; x < f.w; x++) {
			const double Y = f.y[(size_t)y * f.w + x], U = f.cb[(size_t)(y / 2) * (f.w / 2) + x / 2] - 128.0,
			             V = f.cr[(size_t)(y / 2) * (f.w / 2) + x / 2] - 128.0;
			const double rgb[3] = {Y + 1.402 * V, Y - 0.344136 * U - 0.714136 * V, Y + 1.772 * U};
			for (int c = 0; c < 3; c++) row[(size_t)x * 3 + c] = (uint8_t)std::lround(std::min(255.0, std::max(0.0, rgb[c])));
		}
		fwrite(row.data(), 1, row.size(), o);
	}
	fclose(o);
}

int main(int argc, char **argv) {
	if (argc < 2) {
		fprintf(stderr, "usage: hdz_rxfile IN.cs16 [--fs 54e6] [--rx fx|float] [--ppm DIR] [--iqswap] [--dc] [--psnr]\n");
		return 2;
	}
	const std::string in = argv[1];
	double fs = 54e6;
	std::string mode = "fx", ppm;
	bool iqswap = false, psnr = false, dc = false;
	for (int i = 2; i < argc; i++) {
		const std::string a = argv[i];
		if (a == "--fs" && i + 1 < argc) fs = atof(argv[++i]);
		else if (a == "--rx" && i + 1 < argc) mode = argv[++i];
		else if (a == "--ppm" && i + 1 < argc) ppm = argv[++i];
		else if (a == "--iqswap") iqswap = true;
		else if (a == "--psnr") psnr = true;
		else if (a == "--dc") dc = true;
		else { fprintf(stderr, "unknown argument %s\n", a.c_str()); return 2; }
	}
	const bool is54 = std::fabs(fs - 54e6) < 1, is27 = std::fabs(fs - FS) < 1;
	if (!is54 && !is27) { fprintf(stderr, "--fs must be 54e6 or 27e6\n"); return 2; }

	RxConfig rc;
	std::unique_ptr<RxBase> rx;
	if (mode == "fx") {
		RxFxConfig fc;
		fc.in_fs = is54 ? 54e6 : FS;
		rx.reset(new RxFx(rc, fc));
	} else if (mode == "float") {
		rx.reset(new Rx(rc));
	} else { fprintf(stderr, "--rx fx|float\n"); return 2; }
	std::unique_ptr<Resampler> dn;
	if (mode == "float" && is54) dn.reset(new Resampler(1, 2, hb54_taps()));

	int ok = 0, bad = 0, n = 0, scored = 0;
	double mer_sum = 0, psnr_sum = 0;
	hdz_frame pic, ref;
	std::vector<uint8_t> unit_bad(size_t(UNITS_X) * UNITS_Y, 0);
	rx->on_frame = [&](const RxFrame &fr) {
		n++;
		if (fr.info_ok) { ok++; mer_sum += fr.mer_db; } else bad++;
		double p = -1;
		if (fr.info_ok && (psnr || !ppm.empty())) {
			pic.alloc();
			hdz_pic_decode(fr.nibbles.data(), unit_bad.data(), pic);
			if (psnr) {
				hdz_testcard(fr.info.frame_counter, ref);
				double e = 0;
				for (size_t i = 0; i < pic.y.size(); i++) { const double d = double(pic.y[i]) - ref.y[i]; e += d * d; }
				e /= double(pic.y.size());
				p = e > 0 ? 10 * std::log10(255.0 * 255.0 / e) : 99;
				psnr_sum += p; scored++;
			}
			if (!ppm.empty()) {
				char name[512];
				snprintf(name, sizeof name, "%s/hdz_rx_%04d.ppm", ppm.c_str(), n - 1);
				write_ppm(name, pic);
			}
		}
		printf("frame %d fc %u info %s sync %.2f MER %.1f dB%s\n", n - 1, (unsigned)fr.info.frame_counter,
		       fr.info_ok ? "ok" : "FAIL", fr.sync_score, fr.mer_db,
		       p >= 0 ? (" PSNR-Y " + std::to_string(p).substr(0, 5) + " dB").c_str() : "");
	};

	FILE *f = fopen(in.c_str(), "rb");
	if (!f) { perror(in.c_str()); return 1; }
	std::vector<int16_t> buf(2 * 65536);
	std::vector<cf> x, y;
	uint64_t total = 0;
	double pw = 0;
	size_t got;
	double dci = 0, dcq = 0;
	bool dc0 = true;
	while ((got = fread(buf.data(), 4, buf.size() / 2, f)) > 0) {
		if (iqswap) for (size_t i = 0; i < got; i++) std::swap(buf[2 * i], buf[2 * i + 1]);
		if (dc) {
			if (dc0) {   // start the estimate at the first block's mean
				for (size_t i = 0; i < got; i++) { dci += buf[2 * i]; dcq += buf[2 * i + 1]; }
				dci /= double(got); dcq /= double(got); dc0 = false;
			}
			const double a = 1.0 / 65536;
			for (size_t i = 0; i < got; i++) {
				dci += a * (buf[2 * i] - dci); dcq += a * (buf[2 * i + 1] - dcq);
				buf[2 * i] = int16_t(std::clamp(std::lround(buf[2 * i] - dci), -32768L, 32767L));
				buf[2 * i + 1] = int16_t(std::clamp(std::lround(buf[2 * i + 1] - dcq), -32768L, 32767L));
			}
		}
		for (size_t i = 0; i < 2 * got; i++) pw += double(buf[i]) * buf[i];
		total += got;
		if (dn) {
			x.resize(got);
			for (size_t i = 0; i < got; i++) x[i] = cf(buf[2 * i], buf[2 * i + 1]);
			y.clear();
			dn->process(x.data(), got, y);
			rx->push(y.data(), y.size());
		} else
			rx->push(buf.data(), got);
	}
	fclose(f);
	const RxStats &s = rx->stats();
	printf("{\"file\":\"%s\",\"rx\":\"%s\",\"fs\":%.0f,\"samples\":%llu,\"seconds\":%.4f,\"rms_dbfs\":%.1f,"
	       "\"sym_lock\":%s,\"frame_lock\":%s,\"cfo_hz\":%.0f,\"sfo_ppm\":%.2f,\"int_cfo\":%d,\"frames\":%d,\"info_ok\":%d,"
	       "\"info_bad\":%d,\"mer_mean_db\":%.1f,\"psnr_y_mean\":%.2f,\"acquisitions\":%llu}\n",
	       in.c_str(), mode.c_str(), fs, (unsigned long long)total, total / fs,
	       total ? 10 * std::log10(pw / double(total) / (32768.0 * 32768.0)) : -200.0, s.sym_lock ? "true" : "false",
	       s.frame_lock ? "true" : "false", s.cfo_hz, s.sfo_ppm, s.int_cfo, n, ok, bad, ok ? mer_sum / ok : 0.0,
	       scored ? psnr_sum / scored : 0.0, (unsigned long long)s.acquisitions);
	return ok > 0 ? 0 : 1;
}
