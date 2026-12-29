// SPDX-License-Identifier: MPL-2.0
// hdz_acqdump: host-assisted acquisition of HDZ-B from a raw ADC dump (model acq_from_dump / acq_advance, the VSPA
// acquisition's numerics bit for bit) -> the handover in the units of the image's inj_* words (hdz_img.h) / hdz_init.
//
//   hdz_acqdump IN.cs16 [--s0 N54] [--k0 K] [--dc] [--tmin N27 | --lat MS] [--syms S] [--taps]
//     IN.cs16   54 MS/s complex int16 (I, Q little endian), as the AXIQ ring / librfnm deliver it
//     --s0      absolute 54 MS/s stream index of the first sample of the file (image: 0 = first sample after the
//               FIFO enable); default 0
//     --k0      start gain index (default 0)
//     --dc      subtract the dump mean first (RFNM DC spur); the VSPA does not, gain_k may differ then
//     --tmin    move the handover to the first symbol start at or after this 27 MS/s index (default: the dump end)
//     --lat     ... or to dump end + MS milliseconds (host latency)
//     --taps    also print the 32 decimator taps for gain_k (float32 bits = what the VSPA's set_taps writes)
// Prints one JSON object; exit 0 on a handover, 1 without.
// Drift: with a dump >= ~8 ms two acquisitions measure the symbol period (sample clock offset); without it the
// handover can only be moved by latency x |SFO| << 32 samples (CP).
#include "../model/hdz_acq_fx.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

using namespace hdz;

int main(int argc, char **argv) {
	if (argc < 2) {
		std::fprintf(stderr, "usage: hdz_acqdump IN.cs16 [--s0 N54] [--k0 K] [--dc] [--tmin N27 | --lat MS] [--syms S] [--taps]\n");
		return 2;
	}
	uint64_t s0 = 0, tmin = 0;
	int32_t k0 = 0;
	int syms = 8;
	bool dc = false, taps = false, have_tmin = false;
	double lat = 0;
	for (int i = 2; i < argc; i++) {
		std::string a = argv[i];
		auto next = [&]() -> const char * {
			if (i + 1 >= argc) { std::fprintf(stderr, "missing value for %s\n", a.c_str()); std::exit(2); }
			return argv[++i];
		};
		if (a == "--s0") s0 = std::strtoull(next(), nullptr, 0);
		else if (a == "--k0") k0 = std::atoi(next());
		else if (a == "--dc") dc = true;
		else if (a == "--tmin") tmin = std::strtoull(next(), nullptr, 0), have_tmin = true;
		else if (a == "--lat") lat = std::atof(next());
		else if (a == "--syms") syms = std::atoi(next());
		else if (a == "--taps") taps = true;
		else { std::fprintf(stderr, "unknown option %s\n", a.c_str()); return 2; }
	}
	FILE *f = std::fopen(argv[1], "rb");
	if (!f) { std::perror(argv[1]); return 2; }
	std::vector<int16_t> iq;
	int16_t buf[8192];
	size_t r;
	while ((r = std::fread(buf, 2, 8192, f)) > 0) iq.insert(iq.end(), buf, buf + r);
	std::fclose(f);
	const size_t n54 = iq.size() / 2;
	const HostAcq h = acq_from_dump(iq.data(), n54, s0, k0, syms, dc);
	const uint64_t end27 = (s0 + n54) / 2;
	if (!have_tmin) tmin = end27 + uint64_t(std::llround(lat * 1e-3 * FS));
	std::printf("{\"file\":\"%s\",\"n54\":%zu,\"s0\":%llu,\"ok\":%s,\"handovers\":%d", argv[1], n54,
	            (unsigned long long)s0, h.ok ? "true" : "false", h.handovers);
	if (h.ok) {
		uint64_t t27;
		const AcqOut o = acq_advance(h, tmin, &t27);
		std::printf(",\"drift_ok\":%s,\"sym27\":%.5f,\"sfo_ppm\":%.2f,\"t27_dump\":%llu,\"t27\":%llu"
		            ",\"inj_t_hi\":%u,\"inj_t_lo\":%u,\"inj_f\":%u,\"inj_p0\":%u,\"gain_k\":%d"
		            ",\"cfo_hz\":%.1f,\"int_cfo\":%d,\"tpk\":%d,\"phi_q15\":%d",
		            h.drift_ok ? "true" : "false", h.sym27, (h.sym27 / NSYM - 1) * 1e6, (unsigned long long)h.t27,
		            (unsigned long long)t27, o.t_int, o.t_frac, o.f, o.p0, o.gain_k,
		            double(int32_t(o.f)) / 4294967296.0 * FS, o.d, o.tpk, o.phi_q15);
		if (taps) {
			const std::vector<float> t = AcqFx::taps(o.gain_k);
			std::printf(",\"taps\":[");
			for (size_t i = 0; i < t.size(); i++) {
				uint32_t u;
				std::memcpy(&u, &t[i], 4);
				std::printf("%s\"0x%08X\"", i ? "," : "", u);
			}
			std::printf("]");
		}
	}
	std::printf("}\n");
	return h.ok ? 0 : 1;
}
