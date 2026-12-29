// SPDX-License-Identifier: MPL-2.0
// hdzd: loop bench of the HDZ-B host modem.
//   TX -> [27 -> radio rate] -> channel (multipath, SFO, CFO, AWGN) -> [radio rate -> 27] -> RX
// Default: CNR sweep 8..30 dB at 27 MS/s, at 54 MS/s (board path: DCS 108, ADC/DAC 54,
// x2 / ÷2 with the clock plan's 32-tap hb54) and at 30.72 MS/s (secondary, fractional 256/225),
// CFO +50 kHz, SFO +20 ppm; then the SPEC §8 gate (27 and 54) and the x86 real-time factor of the RX.
//
//   hdz_loop [--frames N] [--rates 27,54,30.72,40.5] [--cnr 8:30:2 | --cnr 14] [--cfo HZ] [--sfo PPM]
//            [--mp DELAY,GAIN_DB] [--kaiser54] [--no-preemph] [--cs8 RMS_LSB] [--threads N] [-v]
// --no-preemph: no TX pre-emphasis for the hb54 ×2 (default: on whenever the TX ×2 is hb54)
// --no-psnr:    skip the picture decode (default: decode every locked frame, PSNR vs the TX source picture,
//               one PPM per rate and CNR into <dir of this binary>/../build/hdz_loop_<rate>_<cnr>dB.ppm)
// --cs8 R:      quantise the 27 MS/s TX buffer to cs8 at R LSB RMS (clip +-127) before the ×2, as the board loop
// --rx K:       receiver: float (default, the reference Rx), fx (model/RxFx, VSPA numerics of TRACK; at 54 MS/s
//               it takes the ADC samples and runs the vendor decimator model), both (paired: same channel
//               realisation, table float | fx | delta MER, fx gate: delta MER <= 0.3 dB at 14 and 18 dB)
// --anchor:     fx receiver with the absolute timing anchor (RxFxConfig::anchor, default off)
// --level L,..: ADC level(s) in dBFS (complex RMS re 32767, signal + noise), quantised at the radio rate;
//               default: TX level (-18.1 dBFS)
// --seeds N:    --acq only: N channel realisations per point (paired between float and fx)
// --acq K:      acquisition: float (the receiver's own ACQ/SEARCH, probed), fx (model/hdz_acq_fx: AcqFx in front of
//               the --rx TRACK, 54 MS/s with decimator + AGC as on the VSPA), both (paired); prints lock %, time to
//               TRACK and to the first locked frame. --cfo and --sfo take lists here (e.g. --cfo -150e3,150e3)
// --host D,L:   with --acq fx: host-assisted acquisition (model acq_from_dump/acq_advance, the image's INJECT
//               path): a D ms ADC dump, TRACK entered L ms after its end; 54 MS/s only
// --dump-vectors DIR: fx receiver, one extra run (first rate, CNR and level) writing the per-symbol vectors of
//               into DIR (columns: model/hdz_rx_fx.cpp)
//
// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
#include "hdz_rx.h"
#include "hdz_rx_fx.h"
#include "hdz_acq_fx.h"
#include "hdz_tx.h"

#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>
#include <sys/stat.h>
#include <vector>

using namespace hdz;

int main(int argc, char **argv) {
	int frames = 16, threads = int(std::thread::hardware_concurrency());
	std::vector<double> rates = {0, 54e6, 30.72e6};
	double c0 = 8, c1 = 30, cs = 2, cfo = 50e3, sfo = 20;
	int mp_delay = 0;
	double mp_db = -10;
	bool verbose = false, kaiser54 = false, no_pe = false;
	int cs8 = 0;
	bool do_psnr = true;
	bool anchor = false;                      // --anchor: fx receiver with the absolute timing anchor
	int rxk = 0;                              // 0 float, 1 fx, 2 both
	std::vector<double> levels = {0};
	std::string dump;
	int dump_syms = 16;
	int acqk = -1, seeds = 1;                 // --acq: 0 float, 1 fx, 2 both; --seeds: runs per point
	std::vector<double> cfos, sfos;
	double host_dump = 0, host_lat = 0;       // --host: dump ms, latency ms
	auto lst = [](const std::string &v) {
		std::vector<double> r;
		for (size_t p = 0, q; p < v.size(); p = q + 1) {
			q = v.find(',', p);
			r.push_back(std::atof(v.substr(p, q - p).c_str()));
			if (q == std::string::npos) break;
		}
		return r;
	};
	for (int i = 1; i < argc; i++) {
		std::string a = argv[i];
		auto next = [&]() -> const char * {
			if (i + 1 >= argc) { std::fprintf(stderr, "missing value for %s\n", a.c_str()); std::exit(2); }
			return argv[++i];
		};
		if (a == "--frames") frames = std::atoi(next());
		else if (a == "--threads") threads = std::atoi(next());
		else if (a == "--cfo") cfos = lst(next()), cfo = cfos[0];
		else if (a == "--sfo") sfos = lst(next()), sfo = sfos[0];
		else if (a == "--seeds") seeds = std::max(1, std::atoi(next()));
		else if (a == "--host") { auto v = lst(next()); host_dump = v[0]; host_lat = v.size() > 1 ? v[1] : 0; }
		else if (a == "--acq") { std::string v = next(); acqk = v == "fx" ? 1 : v == "both" ? 2 : 0; }
		else if (a == "-v") verbose = true;
		else if (a == "--kaiser54") kaiser54 = true;
		else if (a == "--anchor") anchor = true;
		else if (a == "--no-preemph") no_pe = true;
		else if (a == "--no-psnr") do_psnr = false;
		else if (a == "--cs8") cs8 = std::atoi(next());
		else if (a == "--dump-vectors") dump = next();
		else if (a == "--dump-syms") dump_syms = std::atoi(next());   // vectors of the first N symbols (rec.bin: N records)
		else if (a == "--rx") {
			std::string v = next();
			rxk = v == "fx" ? 1 : v == "both" ? 2 : 0;
		} else if (a == "--level") {
			levels.clear();
			std::string v = next();
			size_t p = 0;
			while (p < v.size()) {
				size_t q = v.find(',', p);
				levels.push_back(std::atof(v.substr(p, q - p).c_str()));
				if (q == std::string::npos) break;
				p = q + 1;
			}
		}
		else if (a == "--mp") {
			const char *v = next();
			mp_delay = std::atoi(v);
			const char *c = std::strchr(v, ',');
			if (c) mp_db = std::atof(c + 1);
		} else if (a == "--cnr") {
			const char *v = next();
			if (std::strchr(v, ':')) std::sscanf(v, "%lf:%lf:%lf", &c0, &c1, &cs);
			else c0 = c1 = std::atof(v), cs = 1;
		} else if (a == "--rates") {
			rates.clear();
			std::string v = next();
			size_t p = 0;
			while (p < v.size()) {
				size_t q = v.find(',', p);
				double r = std::atof(v.substr(p, q - p).c_str());
				rates.push_back(r == 27 ? 0 : r * 1e6);
				if (q == std::string::npos) break;
				p = q + 1;
			}
		} else {
			std::fprintf(stderr, "usage: see the header of tools/hdz_loop.cpp\n");
			return 2;
		}
	}

	std::string bdir = argv[0];
	bdir = bdir.find('/') == std::string::npos ? std::string(".") : bdir.substr(0, bdir.rfind('/'));
	bdir += "/../build";
	if (do_psnr) mkdir(bdir.c_str(), 0775);
	struct Job { double rate, cnr, level; int kind; uint32_t seed; LoopResult r; double cfo = 0, sfo = 0; int acq = -1;
	             std::shared_ptr<AcqStats> as; };
	std::vector<Job> jobs;
	uint32_t pt = 0;
	for (double rt : rates)
		for (double lv : levels)
			for (double c = c0; c <= c1 + 1e-9; c += cs, pt++)
				for (int k = 0; k < 2; k++)
					if (acqk < 0 && (rxk == 2 || rxk == k)) jobs.push_back({rt, c, lv, k, 1000 + pt, {}, 0, 0, -1, nullptr});
	if (acqk >= 0) {
		if (cfos.empty()) cfos = {cfo};
		if (sfos.empty()) sfos = {sfo};
		for (double rt : rates)
			for (double lv : levels)
				for (double c = c0; c <= c1 + 1e-9; c += cs)
					for (double cf_ : cfos)
						for (double sf : sfos)
							for (int k = 0; k < 2; k++, pt++)
								for (int sd = 0; sd < seeds; sd++)
									if (acqk == 2 || acqk == k)
										jobs.push_back({rt, c, lv, rxk == 1, uint32_t(7000 + 1009 * (pt / 2) + sd), {}, cf_, sf, k,
										                std::make_shared<AcqStats>()});
	}
	auto fx_factory = [dump_syms, anchor](double fs, const std::string &dir) {
		return [fs, dir, dump_syms, anchor](const RxConfig &rc) -> std::unique_ptr<RxBase> {
			RxFxConfig fc;
			fc.anchor = anchor;
			fc.in_fs = std::fabs(fs - 54e6) < 1 ? 54e6 : FS;
			fc.dump_dir = dir;
			fc.dump_syms = dump_syms;
			return std::unique_ptr<RxBase>(new RxFx(rc, fc));
		};
	};
	std::atomic<size_t> next_job{0};
	auto worker = [&]() {
		for (size_t j; (j = next_job++) < jobs.size();) {
			LoopCfg lc;
			lc.frames = frames;
			lc.radio_fs = jobs[j].rate;
			lc.ch.cnr_db = jobs[j].cnr;
			lc.ch.cfo_hz = jobs[j].acq >= 0 ? jobs[j].cfo : cfo;
			lc.ch.sfo_ppm = jobs[j].acq >= 0 ? jobs[j].sfo : sfo;
			lc.ch.seed = jobs[j].seed;
			lc.rx_dbfs = jobs[j].level;
			if (jobs[j].kind == 1) lc.rx_factory = fx_factory(jobs[j].rate, "");
			if (jobs[j].acq >= 0) {
				const bool fxt = jobs[j].kind == 1, fxa = jobs[j].acq == 1;
				const double fs = jobs[j].rate;
				auto as = jobs[j].as;
				lc.rx_factory = [fxt, fxa, fs, as, host_dump, host_lat](const RxConfig &rc) -> std::unique_ptr<RxBase> {
					const double in = fxa || fxt ? (std::fabs(fs - 54e6) < 1 ? 54e6 : FS) : FS;
					if (fxa) {
						auto *r = new RxAcqFx(rc, fxt, in, as);
						if (host_dump > 0) r->host_assist(host_dump, host_lat);
						return std::unique_ptr<RxBase>(r);
					}
					return make_acq_probe(rc, fxt, in, as);
				};
			}
			lc.ch.mp_delay = mp_delay;
			lc.ch.mp_gain = cf(float(std::pow(10.0, mp_db / 20)), 0);
			lc.verbose = verbose && threads == 1;
			lc.kaiser54 = kaiser54;
			lc.tx_preemph = no_pe ? 0 : -1;
			lc.cs8_rms = cs8;
			lc.psnr = do_psnr;
			if (do_psnr) {
				char nm[96];
				std::snprintf(nm, sizeof nm, "/hdz_loop_%g_%gdB%s.ppm", jobs[j].rate ? jobs[j].rate / 1e6 : 27.0, jobs[j].cnr,
				              jobs[j].kind ? "_fx" : "");
				lc.ppm_path = bdir + nm;
			}
			jobs[j].r = loop_run(lc);
		}
	};
	{
		std::vector<std::thread> th;
		for (int t = 0; t < std::max(1, threads); t++) th.emplace_back(worker);
		for (auto &t : th) t.join();
	}

	if (!dump.empty()) {
		mkdir(dump.c_str(), 0775);
		LoopCfg lc;
		lc.frames = 4;
		lc.radio_fs = rates[0];
		lc.ch.cnr_db = c0;
		lc.ch.cfo_hz = cfo;
		lc.ch.sfo_ppm = sfo;
		lc.rx_dbfs = levels[0];
		lc.rx_factory = fx_factory(rates[0], dump);
		auto r = loop_run(lc);
		std::printf("vector dump: %s (rate %g, CNR %g dB, level %g dBFS): locked %d/%d, MER %.2f dB\n\n", dump.c_str(),
		            rates[0] ? rates[0] / 1e6 : 27.0, c0, levels[0], r.locked, r.expected, r.mer_db);
	}
	if (acqk >= 0) {
		std::printf("HDZ-B acquisition: %s ACQ/SEARCH -> %s TRACK, %d frames/point (frame 0 = acquisition)\n\n",
		            acqk == 2 ? "float | fx" : acqk ? "fx" : "float", rxk == 1 ? "fx" : "float", frames);
		std::printf("  rate  level  CNR   CFO kHz  SFO ppm | acq   runs  int CFO ok  lock %%   re-acq  TRACK at ms  1st lock ms  "
		            "f_err rms Hz\n");
		for (size_t i = 0; i < jobs.size(); i += size_t(seeds)) {
			const Job &j0 = jobs[i];
			int ok = 0, nl = 0;
			double lk = 0, th = 0, tl = 0, fe = 0, ra = 0;
			for (int sd = 0; sd < seeds; sd++) {
				const Job &j = jobs[i + size_t(sd)];
				const AcqStats &a = *j.as;
				const double e = a.handovers ? a.f_hz - j.cfo : 1e9;
				ok += std::fabs(e) < DF / 2;
				fe += a.handovers ? e * e : 0;
				lk += j.r.expected ? 100.0 * j.r.locked / j.r.expected : 0;
				th += a.t_first_handover;
				if (a.t_first_lock > 0) tl += a.t_first_lock, nl++;
				ra += a.handovers > 1 ? double(a.handovers - 1) : 0;
			}
			std::printf("  %5.2f %6.1f %4.0f  %7.1f  %6.1f  | %-5s %4d  %10d  %6.1f  %6.0f  %11.3f  %11.3f  %8.0f\n",
			            j0.rate ? j0.rate / 1e6 : 27.0, j0.level ? j0.level : -18.06, j0.cnr, j0.cfo / 1e3, j0.sfo,
			            j0.acq ? (host_dump > 0 ? "host" : "fx") : "float", seeds, ok, lk / seeds, ra, 1e3 * th / seeds, nl ? 1e3 * tl / nl : -1.0,
			            std::sqrt(fe / seeds));
		}
		return 0;
	}
	if (rxk == 2) {
		std::printf("HDZ-B loop, float reference vs VSPA-numerics model (paired channel realisations): %d frames/point, "
		            "CFO %+.0f Hz, SFO %+.1f ppm%s\n\n", frames, cfo, sfo,
		            mp_delay ? ", multipath" : "");
		std::printf("  rate  level  CNR  | float: lock%%  MER     CER       PSNR-Y | fx: lock%%  MER     CER       PSNR-Y "
		            "| dMER   ADC clip\n");
		bool g = true;
		for (size_t i = 0; i + 1 < jobs.size(); i += 2) {
			const Job &a = jobs[i], &b = jobs[i + 1];
			auto lk = [](const LoopResult &r) { return r.expected ? 100.0 * r.locked / r.expected : 0.0; };
			auto ce = [](const LoopResult &r) { return r.cells ? r.cell_err / r.cells : 1.0; };
			const double d = a.r.mer_db - b.r.mer_db;
			std::printf("  %5.2f %6.1f %4.0f |        %5.1f  %6.2f  %8.2e  %5.2f |     %5.1f  %6.2f  %8.2e  %5.2f | %5.2f  %.1e\n",
			            a.rate ? a.rate / 1e6 : 27.0, a.level ? a.level : -18.06, a.cnr, lk(a.r), a.r.mer_db, ce(a.r),
			            a.r.psnr_y, lk(b.r), b.r.mer_db, ce(b.r), b.r.psnr_y, d, b.r.adc_clip);
			if ((std::fabs(a.cnr - 14) < 1e-9 || std::fabs(a.cnr - 18) < 1e-9) && (d > 0.3 || lk(b.r) < 95)) g = false;
		}
		std::printf("\nFX GATE (fx loses <= 0.3 dB MER vs float and locks >= 95 %% at 14 and 18 dB): %s\n", g ? "PASS" : "FAIL");
		return g ? 0 : 1;
	}
	std::printf("HDZ-B loop: %d frames/point (frame 0 = acquisition), CFO %+.0f Hz, SFO %+.1f ppm, 54 MS/s taps: %s",
	            frames, cfo, sfo, kaiser54 ? "own Kaiser" : "hb54 (clock plan, 32 taps)");
	if (mp_delay) std::printf(", 2-tap multipath %d samples %.1f dB", mp_delay, mp_db);
	std::printf(", TX pre-emphasis %s", no_pe ? "off" : "on with hb54 ×2");
	if (cs8) {
		double clip = 0;
		for (const Job &j : jobs) clip = std::max(clip, j.r.cs8_clip);
		std::printf(", cs8 TX buffer at %d LSB RMS (%.2e of components clipped)", cs8, clip);
	}
	std::printf("\n\n  rate   CNR dB  lock %%   MER dB   cell err rate   info CRC ok   acq  miss  CFO est Hz  SFO est ppm%s\n",
	            do_psnr ? "   PSNR Y / Cb / Cr dB (vs source)   Y vs enc. recon" : "");
	bool gate = true;
	for (const Job &j : jobs) {
		const LoopResult &r = j.r;
		double lock = r.expected ? 100.0 * r.locked / r.expected : 0;
		double cer = r.cells ? r.cell_err / r.cells : 1;
		std::printf("  %5.2f  %5.1f  %6.1f  %7.2f   %12.3e   %5d/%-5d  %4llu  %4llu  %10.0f  %10.2f",
		            j.rate ? j.rate / 1e6 : 27.0, j.cnr, lock, r.mer_db, cer, r.rx_info_ok, r.rx_frames,
		            (unsigned long long)r.acquisitions, (unsigned long long)r.sync_miss, r.cfo_hz, r.sfo_ppm);
		if (do_psnr && r.locked) std::printf("   %5.2f / %5.2f / %5.2f        %5.2f", r.psnr_y, r.psnr_cb, r.psnr_cr, r.psnr_ch_y);
		std::printf("\n");
		if ((j.rate == 0 || std::fabs(j.rate - 54e6) < 1) && j.cnr >= 14 - 1e-9 && lock < 95) gate = false;
	}
	if (do_psnr)
		for (const Job &j : jobs)
			if (j.r.locked) {
				std::printf("\ncodec alone (encoder reconstruction vs source, same frames): PSNR %.2f / %.2f / %.2f dB; "
				            "PPMs in %s\n", j.r.psnr_codec_y, j.r.psnr_codec_cb, j.r.psnr_codec_cr, bdir.c_str());
				break;
			}
	if (rxk == 1) std::printf("\n(receiver: model/RxFx, VSPA numerics)\n");
	std::printf("\nGATE (SPEC §8: lock >= 95 %% at CNR >= 14 dB, 27 and 54 MS/s input; 30.72 is informative): %s\n",
	            gate ? "PASS" : "FAIL");

	// real-time factor of the RX alone (single thread, 20 dB, 27 MS/s and 54 with its ÷2)
	for (double rt : {0.0, 54e6}) {
		LoopCfg lc;
		lc.frames = 8;
		lc.radio_fs = rt;
		lc.ch.cnr_db = 20;
		lc.ch.cfo_hz = cfo;
		lc.ch.sfo_ppm = sfo;
		auto r = loop_run(lc);
		std::printf("x86 RX real-time factor @%s: RX %.2fx real time (%.1f ms per 1 s of signal)", rt ? "54" : "27",
		            r.signal_seconds / r.rx_seconds, 1e3 * r.rx_seconds / r.signal_seconds);
		if (rt) std::printf(", ÷2 54->27 (32 taps, scalar) %.2fx", r.signal_seconds / r.rs_seconds);
		std::printf("\n");
	}
	return gate ? 0 : 1;
}
