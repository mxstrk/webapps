// SPDX-License-Identifier: MPL-2.0
// fpvrxd: analog FPV (PAL, FM) receiver daemon for the RFNM Blue.
//
//   fpvrxd [--port 7696]              daemon, live RFNM RX (WITH_RFNM build; host build serves idle)
//   fpvrxd --loopback                 daemon fed by the synthetic test card at the live rate
//   fpvrxd --replay FILE [--serve]    cs16 file -> receiver -> JSON report (or daemon with --serve)
//   fpvrxd --records FILE [--serve]   VSPA line records -> line_decoder -> JSON report (or daemon)
//   fpvrxd --ring [PHYS]              daemon on the running VSPA image's record ring (host memory, root)
//   fpvrxd --vspa                     the same, and start/stop the image itself (vspa/board/tools/fpv_vspa.sh)
//   fpvrxd --gen FILE --seconds N     write the test card as cs16
//   fpvrxd --bench [--seconds N]      receiver-only throughput (realtime factor) + JPEG time
//   fpvrxd --selftest                 hardware-free end-to-end checks
//   fpvrxd --selfloop S --tx 1        board: TX test card on --tx-channel, RX on --rx-channel (default 1)
//   fpvrxd --selfloop S --tx 0        board: the same receiver run, no TX (RX-only survey)
//   fpvrxd --tx-only S --tx 1         board: TX the test card only, report the DAC placement
//   fpvrxd --probe                    board: print the device channel table
//
// Settings precedence: argv > FPV_* environment (appd: FPV_FC, FPV_FS, FPV_ANTENNA, FPV_GAIN,
// FPV_AGC) > defaults. A bad value warns and keeps the default.
#include "daemon.h"
#include "jpeg.h"
#include "line_source.h"
#include "pal.h"
extern "C" {
#include "../vspa/kernels/chroma/src/fpv_chroma.h"   // fpv_chroma_ref (--to-fmt2)
}

#include <sys/stat.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <cstring>
#include <string>
#include <vector>

using namespace fpvrx;

namespace {

void usage() {
	fprintf(stderr,
	        "usage: fpvrxd [mode] [options]\n"
	        "modes: (none) live RFNM daemon | --loopback | --replay FILE [--serve] [--loop] [--dump-jpeg DIR] [--max-frames N]\n"
	        "       --records FILE [--serve] [--loop] [--dump-jpeg DIR] [--max-frames N] [--psnr [--card-loop N]] [--vfs HZ (11.52e6)]\n"
	        "       [--px720] (format-2 records: 720-px frames instead of the native 600 x 576 4:2:2; --psnr implies it;\n"
	        "       the record format, 1 or 2, comes from the file)\n"
	        "       --records F1 --to-fmt2 OUT (format-1 records -> format 2 through the VSPA chroma kernel's bit-exact model)\n"
	        "       --ring [PHYS (0x9a400000)] [--ring-mem FILE] [--px720] (live: the VSPA image's record ring; a daemon, no radio access)\n"
	        "       --vspa [--vspa-autostart 0|1] [--vspa-script PATH] [--vspa-tx-card CS16 (bench: transmits)] [--vspa-seconds S]\n"
	        "       (--ring plus start/stop of the VSPA image, POST /rx/start and /rx/stop)\n"
	        "       --gen FILE --seconds N | --bench [--seconds N] | --selftest\n"
	        "board: --selfloop S [--tx 0|1] | --tx-only S --tx 1 | --probe\n"
	        "       --tx-channel N (0) --tx-power N (-100 = power_range.min) --tx-antenna NAME --tx-prebuf FRAMES (8, 0 = live)\n"
	        "       --strict-path --dump-jpeg DIR --capture-seconds S (1.6, decoded after the run) --dump-iq FILE; RX channel default 1\n"
	        "radio: --fs HZ (25e6) --fc HZ (2437e6) --antenna NAME --gain DB --agc 0|1 --rx-channel N\n"
	        "rx:    --nco HZ --polarity 0|1|-1 --colour 0|1 --pal-d 0|1 --rx-pipeline 0|1\n"
	        "card:  --dev-pp HZ (8e6) --offset HZ --cnr DB (40; >=200 = clean) --conj --amplitude A (0.5)\n"
	        "http:  --port N (7696) --mjpeg-port N (0 = off) --quality Q (75)\n"
	        "tx:    --tx 0|1 --tx-cap-dbm N (-20, clamped to %d) --boardconf PATH\n",
	        FPVRXD_TX_HARD_CAP_DBM);
}

bool parse_num(const char *s, double &out) {
	if(!s || !*s) return false;
	char *e = nullptr;
	double v = strtod(s, &e);
	if(*e || !std::isfinite(v)) return false;
	out = v;
	return true;
}

void env_overrides(app_config &c) {
	double v;
	const char *s;
	if((s = getenv("FPV_FS"))) {
		if(parse_num(s, v) && v >= 20e6 && v <= 61.44e6) c.fs_hz = v;
		else fprintf(stderr, "fpvrxd: warning: bad FPV_FS '%s', using %.0f\n", s, c.fs_hz);
	}
	if((s = getenv("FPV_FC"))) {
		if(parse_num(s, v) && v >= 30e6 && v <= 7.2e9) c.fc_hz = v;
		else fprintf(stderr, "fpvrxd: warning: bad FPV_FC '%s', using %.0f\n", s, c.fc_hz);
	}
	if((s = getenv("FPV_ANTENNA")) && *s) c.antenna = s;
	if((s = getenv("FPV_GAIN"))) {
		if(parse_num(s, v) && v >= -60 && v <= 80) c.gain_db = (int)v;
		else fprintf(stderr, "fpvrxd: warning: bad FPV_GAIN '%s', using %d\n", s, c.gain_db);
	}
	if((s = getenv("FPV_VSPA_ANTENNA")) && *s) c.vspa_antenna = s;
	if((s = getenv("FPV_VSPA_GAIN"))) {
		if(parse_num(s, v) && v >= -60 && v <= 80) c.vspa_gain_db = (int)v;
		else fprintf(stderr, "fpvrxd: warning: bad FPV_VSPA_GAIN '%s', using %d\n", s, c.vspa_gain_db);
	}
	if((s = getenv("FPV_AGC"))) {
		if(!strcmp(s, "0") || !strcmp(s, "1")) c.agc = s[0] == '1';
		else fprintf(stderr, "fpvrxd: warning: bad FPV_AGC '%s', using %d\n", s, (int)c.agc);
	}
}

// ---- --gen ---------------------------------------------------------------------------------------
int run_gen(const app_config &c) {
	FILE *f = fopen(c.gen_path.c_str(), "wb");
	if(!f) {
		perror(c.gen_path.c_str());
		return 1;
	}
	synth_config sc = c.synth;
	sc.fs_hz = c.fs_hz;
	card_stream cs(sc);
	const size_t B = 65536;
	std::vector<int16_t> iq(2 * B);
	uint64_t total = (uint64_t)(c.seconds * c.fs_hz);
	for(uint64_t done = 0; done < total;) {
		size_t n = (size_t)std::min<uint64_t>(B, total - done);
		cs.generate(iq.data(), n);
		if(fwrite(iq.data(), 4, n, f) != n) {
			perror("write");
			fclose(f);
			return 1;
		}
		done += n;
	}
	fclose(f);
	printf("{\"file\":\"%s\",\"samples\":%llu,\"seconds\":%.3f,\"fs_hz\":%.0f,\"dev_pp_hz\":%.0f,\"offset_hz\":%.0f,\"cnr_db\":%.1f,\"conj\":%s}\n",
	       c.gen_path.c_str(), (unsigned long long)total, total / c.fs_hz, c.fs_hz, sc.dev_pp_hz, sc.offset_hz, sc.cnr_db, sc.conj ? "true" : "false");
	return 0;
}

// ---- --replay (offline) and --bench ----------------------------------------------------------------
struct frame_meter {
	jpeg_encoder enc;
	int quality = 75;
	std::string dump_dir;
	uint64_t frames = 0, dumped = 0;
	int w = 0, h = 0;
	bool c422 = false;
	double jpeg_ms = 0;
	size_t jpeg_bytes = 0;
	std::vector<uint8_t> out;
	void on_frame(const frame_out &f) {
		frames++;
		w = f.w;
		h = f.h;
		c422 = f.c422;
		auto t0 = std::chrono::steady_clock::now();
		enc.encode(f.y.data(), f.cb.data(), f.cr.data(), f.w, f.h, quality, out, f.c422);
		jpeg_ms += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
		jpeg_bytes += out.size();
		if(!dump_dir.empty()) {
			char p[1024];
			snprintf(p, sizeof p, "%s/frame_%05llu.jpg", dump_dir.c_str(), (unsigned long long)f.seq);
			FILE *o = fopen(p, "wb");
			if(o) {
				fwrite(out.data(), 1, out.size(), o);
				fclose(o);
				dumped++;
			}
		}
	}
	std::string json() const {
		char b[256];
		snprintf(b, sizeof b, "\"frames\":%llu,\"frame\":\"%dx%d %s\",\"jpeg_ms_avg\":%.2f,\"jpeg_bytes_avg\":%.0f,\"jpeg_backend\":\"%s\",\"jpeg_quality\":%d,\"dumped\":%llu",
		         (unsigned long long)frames, w, h, c422 ? "4:2:2" : "4:4:4", frames ? jpeg_ms / frames : 0.0, frames ? (double)jpeg_bytes / frames : 0.0,
		         enc.backend_name(), quality, (unsigned long long)dumped);
		return b;
	}
};

int run_replay(const app_config &c) {
	replay_config rc;
	rc.path = c.replay_path;
	rc.fs_hz = c.fs_hz;
	std::unique_ptr<sample_source> src(make_replay_source(rc));
	rx_config rxc = c.rx;
	rxc.fs_hz = c.fs_hz;
	pal_receiver rx(rxc);
	frame_meter fm;
	fm.quality = c.quality;
	fm.dump_dir = c.dump_dir;
	if(!fm.dump_dir.empty()) mkdir(fm.dump_dir.c_str(), 0755);
	std::atomic<bool> stop{ false };
	rx.on_frame = [&](const frame_out &f) {
		fm.on_frame(f);
		if(c.max_frames > 0 && fm.frames >= (uint64_t)c.max_frames) stop = true;
	};
	double push_s = 0;
	auto t0 = std::chrono::steady_clock::now();
	bool ok = src->run(stop, [&](const source_block &b) {
		auto p0 = std::chrono::steady_clock::now();
		rx.push(b.iq, b.count);
		push_s += std::chrono::duration<double>(std::chrono::steady_clock::now() - p0).count();
	});
	double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
	if(!ok) return 2;
	const rx_stats &s = rx.stats();
	printf("{\"file\":\"%s\",\"fs_hz\":%.0f,\"signal_s\":%.3f,\"wall_s\":%.3f,\"rx_s\":%.3f,\"realtime_factor\":%.2f,%s,\"rx\":{%s}}\n", c.replay_path.c_str(),
	       c.fs_hz, s.samples / c.fs_hz, wall, push_s, push_s > 0 ? s.samples / c.fs_hz / push_s : 0.0, fm.json().c_str(), rx_stats_fields(s).c_str());
	return fm.frames > 0 && s.field_lock ? 0 : 1;
}

// --records FILE (offline): VSPA line records -> line_decoder -> frames. Times the host decode
// (record SM16 -> frame row, frame assembly) per frame, JPEG separately; --psnr scores the frames
// against the generated test card (records made by vspa/model g0).
// --records F1 --to-fmt2 OUT: every format-1 record through the bit-exact model of the VSPA chroma
// kernel, written as format-2 slots - what the RX-only image would have sent for the same lines. With
// one board only the TX test build (format 1) runs over the air; its records converted this way test
// the format-2 host path (card PSNR, A53 time) on board data. Record samples past the record end
// (r >= 752, the image reads them from its video ring) never reach a payload word; they are 0 here.
int convert_fmt2(const app_config &c) {
	FILE *in = fopen(c.records_path.c_str(), "rb"), *out = fopen(c.to_fmt2.c_str(), "wb");
	if(!in || !out) {
		fprintf(stderr, "fpvrxd: --to-fmt2: cannot open %s / %s\n", c.records_path.c_str(), c.to_fmt2.c_str());
		return 2;
	}
	std::vector<uint8_t> b(FPV_REC_BYTES);
	std::vector<uint16_t> x(FPV_CH_XN + 64, 0), slot(FPV_REC2_SLOT / 2);
	uint64_t n = 0, skipped = 0;
	while(fread(b.data(), 1, FPV_REC_BYTES, in) == FPV_REC_BYTES) {
		fpv_rec_hdr h;
		memcpy(&h, b.data(), sizeof h);
		if(fpv_rec_fmt(h.flags) != 1) {   // not a format-1 file (or a torn record): stop
			skipped++;
			break;
		}
		memcpy(x.data(), b.data() + sizeof h, 2 * FPV_REC_N);
		std::fill(slot.begin(), slot.end(), 0);
		fpv_chroma_ref(x.data(), fpv_rec2_blank(h.flags, h.blank_q4), slot.data() + 16);
		h.flags = (h.flags & ~FPV_RF_FMT_MASK) | (2u << FPV_RF_FMT_SHIFT);
		memcpy(slot.data(), &h, sizeof h);
		if(fwrite(slot.data(), 2, slot.size(), out) != slot.size()) {
			perror("write");
			return 2;
		}
		n++;
	}
	fclose(in);
	fclose(out);
	printf("{\"file\":\"%s\",\"to_fmt2\":\"%s\",\"records\":%llu,\"stopped_at_non_format1\":%s}\n", c.records_path.c_str(), c.to_fmt2.c_str(),
	       (unsigned long long)n, skipped ? "true" : "false");
	return n ? 0 : 1;
}

int run_records(const app_config &c) {
	if(!c.to_fmt2.empty()) return convert_fmt2(c);
	using clk = std::chrono::steady_clock;
	auto sec = [](clk::duration d) { return std::chrono::duration<double>(d).count(); };
	record_replay_config rc;
	rc.path = c.records_path;
	rc.vfs_hz = c.vfs_hz;
	rc.loop = c.loop;
	std::unique_ptr<line_source> src(make_record_replay_source(rc));
	line_decoder_config dc;
	dc.vfs_hz = c.vfs_hz;
	dc.in_per_video = (uint32_t)c.in_per_video;
	dc.unit_hz = c.vfs_hz / 32768;
	dc.colour = c.rx.colour;
	dc.pal_d = c.rx.pal_d;
	dc.native = !(c.px720 || c.card_psnr);   // card PSNR is scored on the 720 grid
	line_decoder dec(dc);
	frame_meter fm;
	fm.quality = c.quality;
	fm.dump_dir = c.dump_dir;
	if(!fm.dump_dir.empty()) mkdir(fm.dump_dir.c_str(), 0755);
	std::atomic<bool> stop{ false };
	std::vector<double> py, pcb, pcr;
	double cb_s = 0;   // time spent in on_frame (PSNR, JPEG): not host decode, subtracted
	dec.on_frame = [&](const frame_out &f) {
		auto a = clk::now();
		if(c.card_psnr) {
			double b = 0, r = 0;
			py.push_back(card_psnr(f, c.vfs_hz * c.in_per_video, &b, &r, c.card_loop));
			pcb.push_back(b);
			pcr.push_back(r);
		}
		fm.on_frame(f);
		if(c.max_frames > 0 && fm.frames >= (uint64_t)c.max_frames) stop = true;
		cb_s += sec(clk::now() - a);
	};
	// decode time per record; "steady" = the records from the end of the first frame to the end of
	// the last one (the first frame's records include the acquisition and are fewer than a frame)
	double dec_s = 0, steady_s = 0, pend_s = 0;
	uint64_t steady_recs = 0, pend_recs = 0, steady_frames = 0;
	bool ok = src->run(stop, [&](const fpv_rec_hdr &h, const uint16_t *s) {
		uint64_t fb = fm.frames;
		double cb0 = cb_s;
		auto p0 = clk::now();
		dec.push(h, s);
		double dt = sec(clk::now() - p0) - (cb_s - cb0);
		dec_s += dt;
		if(fb >= 1) {
			pend_s += dt;
			pend_recs++;
		}
		if(fm.frames > fb && fb >= 1) {
			steady_s += pend_s;
			steady_recs += pend_recs;
			steady_frames++;
			pend_s = 0;
			pend_recs = 0;
		}
	});
	if(!ok) return 2;
	const rx_stats &st = dec.stats();
	line_source_stats ss;
	src->stats(ss);
	const double ms_frame = steady_frames ? steady_s * 1e3 / steady_frames : 0.0;
	auto mean = [](const std::vector<double> &v) {   // first frame skipped, as G0
		double a = 0;
		for(size_t i = 1; i < v.size(); i++) a += v[i];
		return v.size() > 1 ? a / (v.size() - 1) : 0.0;
	};
	auto mn = [](const std::vector<double> &v) {
		double a = 1e9;
		for(size_t i = 1; i < v.size(); i++) a = std::min(a, v[i]);
		return v.size() > 1 ? a : 0.0;
	};
	std::string ps = "null";
	if(c.card_psnr) {
		char b[256];
		snprintf(b, sizeof b, "{\"frames\":%zu,\"mean_y\":%.2f,\"mean_cb\":%.2f,\"mean_cr\":%.2f,\"min_y\":%.2f,\"min_cb\":%.2f,\"min_cr\":%.2f}",
		         py.size() ? py.size() - 1 : 0, mean(py), mean(pcb), mean(pcr), mn(py), mn(pcb), mn(pcr));
		ps = b;
	}
	printf("{\"file\":\"%s\",\"vfs_hz\":%.0f,\"records\":%llu,\"bad\":%llu,\"seq_gaps\":%llu,\"signal_s\":%.3f,\"decode_s\":%.4f,"
	       "\"us_per_record\":%.2f,\"records_per_frame\":%.1f,\"ms_per_frame\":%.3f,\"cpu_share_25fps\":%.4f,\"card_psnr\":%s,%s,\"rx\":{%s}}\n",
	       c.records_path.c_str(), c.vfs_hz, (unsigned long long)ss.records, (unsigned long long)dec.bad(), (unsigned long long)dec.seq_gaps(),
	       st.samples / (c.vfs_hz * c.in_per_video), dec_s, steady_recs ? steady_s * 1e6 / steady_recs : 0.0,
	       steady_frames ? (double)steady_recs / steady_frames : 0.0, ms_frame, ms_frame * 25e-3, ps.c_str(),
	       fm.json().c_str(), rx_stats_fields(st).c_str());
	return fm.frames > 0 && st.field_lock ? 0 : 1;
}

int run_bench(const app_config &c) {
	synth_config sc = c.synth;
	sc.fs_hz = c.fs_hz;
	card_stream cs(sc);
	size_t total = (size_t)(c.seconds * c.fs_hz);
	std::vector<int16_t> buf(2 * total);
	cs.generate(buf.data(), total);
	rx_config rxc = c.rx;
	rxc.fs_hz = c.fs_hz;
	pal_receiver rx(rxc);
	std::vector<frame_out> frames;
	rx.on_frame = [&](const frame_out &f) { frames.push_back(f); };   // encode outside the timed loop
	const size_t B = 65536;
	auto t0 = std::chrono::steady_clock::now();
	for(size_t i = 0; i < total; i += B) rx.push(buf.data() + 2 * i, std::min(B, total - i));
	double rx_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
	frame_meter fm;
	fm.quality = c.quality;
	for(const auto &f : frames) fm.on_frame(f);
	jpeg_encoder own(jpeg_encoder::OWN);
	double own_ms = 0;
	for(const auto &f : frames) {
		auto a = std::chrono::steady_clock::now();
		own.encode(f.y.data(), f.cb.data(), f.cr.data(), f.w, f.h, c.quality, fm.out);
		own_ms += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - a).count();
	}
	printf("{\"fs_hz\":%.0f,\"signal_s\":%.3f,\"rx_s\":%.3f,\"msps\":%.2f,\"realtime_factor\":%.2f,%s,\"jpeg_own_ms_avg\":%.2f,\"rx\":{%s}}\n", c.fs_hz,
	       total / c.fs_hz, rx_s, total / rx_s / 1e6, total / c.fs_hz / rx_s, fm.json().c_str(), frames.empty() ? 0.0 : own_ms / frames.size(),
	       rx_stats_fields(rx.stats()).c_str());
	return frames.empty() ? 1 : 0;
}

} // namespace

int main(int argc, char **argv) {
	app_config c;
	env_overrides(c);
	std::string mode = "rfnm";
	bool rx_channel_set = false;
	for(int i = 1; i < argc; i++) {
		std::string a = argv[i];
		auto val = [&]() -> const char * {
			if(i + 1 >= argc) {
				fprintf(stderr, "fpvrxd: %s needs a value\n", a.c_str());
				exit(2);
			}
			return argv[++i];
		};
		auto dnum = [&](double lo, double hi) -> double {
			const char *s = val();
			double v;
			if(!parse_num(s, v) || v < lo || v > hi) {
				fprintf(stderr, "fpvrxd: bad value for %s: '%s' (%g..%g)\n", a.c_str(), s, lo, hi);
				exit(2);
			}
			return v;
		};
		if(a == "--selftest") mode = "selftest";
		else if(a == "--loopback") mode = "loopback";
		else if(a == "--gen") { mode = "gen"; c.gen_path = val(); }
		else if(a == "--replay") { if(mode != "selfloop") mode = "replay"; c.replay_path = val(); }
		else if(a == "--records") { mode = "records"; c.records_path = val(); }
		else if(a == "--ring") {
			mode = "ring";
			if(i + 1 < argc && argv[i + 1][0] != '-') {
				char *e = nullptr;
				c.ring_phys = strtoull(argv[++i], &e, 0);
				if(*e || (c.ring_phys & 0xFFF)) {
					fprintf(stderr, "fpvrxd: bad --ring address '%s' (4 KB aligned)\n", argv[i]);
					return 2;
				}
			}
		}
		else if(a == "--vspa") { mode = "ring"; c.vspa = true; }
		else if(a == "--vspa-script") c.vspa_script = val();
		else if(a == "--vspa-autostart") c.vspa_autostart = dnum(0, 1) != 0;
		else if(a == "--vspa-tx-card") c.vspa_tx_card = val();
		else if(a == "--vspa-seconds") c.vspa_seconds = dnum(0, 86400);
		else if(a == "--ring-mem") c.ring_mem = val();
		else if(a == "--vfs") c.vfs_hz = dnum(1e6, 61.44e6);
		else if(a == "--psnr") c.card_psnr = true;
		else if(a == "--card-loop") c.card_loop = (int)dnum(0, 1000);
		else if(a == "--px720") c.px720 = true;
		else if(a == "--to-fmt2") c.to_fmt2 = val();
		else if(a == "--bench") mode = "bench";
		else if(a == "--serve") c.serve = true;
		else if(a == "--loop") c.loop = true;
		else if(a == "--seconds") c.seconds = dnum(0.001, 3600);
		else if(a == "--dump-jpeg") c.dump_dir = val();
		else if(a == "--max-frames") c.max_frames = (int)dnum(0, 1e9);
		else if(a == "--fs") c.fs_hz = dnum(1e6, 122.88e6);
		else if(a == "--fc") c.fc_hz = dnum(0, 7.2e9);
		else if(a == "--antenna") c.antenna = val();
		else if(a == "--gain") c.gain_db = (int)dnum(-60, 80);
		else if(a == "--agc") c.agc = dnum(0, 1) != 0;
		else if(a == "--rx-channel") { c.rx_channel = (int)dnum(0, 7); rx_channel_set = true; }
		else if(a == "--selfloop") { mode = "selfloop"; c.run_seconds = dnum(0.5, 600); }   // + --replay FILE = offline
		else if(a == "--tx-only") { mode = "tx-only"; c.run_seconds = dnum(0.5, 600); }
		else if(a == "--probe") mode = "probe";
		else if(a == "--tx-channel") c.tx_channel = (int)dnum(0, 7);
		else if(a == "--tx-power") c.tx_power_dbm = (int)dnum(-128, 127);
		else if(a == "--tx-antenna") c.tx_antenna = val();
		else if(a == "--tx-prebuf") {
			c.tx_prebuf_frames = (int)dnum(0, 64);
			if(c.tx_prebuf_frames % 4) {
				fprintf(stderr, "fpvrxd: --tx-prebuf must be a multiple of 4 (the PAL 8-field sequence)\n");
				return 2;
			}
		}
		else if(a == "--strict-path") c.strict_path = true;
		else if(a == "--dump-iq") c.dump_iq = val();
		else if(a == "--capture-seconds") c.capture_seconds = dnum(0, 8);
		else if(a == "--nco") c.rx.nco_hz = dnum(-61.44e6, 61.44e6);
		else if(a == "--polarity") c.rx.polarity = (int)dnum(-1, 1);
		else if(a == "--colour") c.rx.colour = dnum(0, 1) != 0;
		else if(a == "--pal-d") c.rx.pal_d = dnum(0, 1) != 0;
		else if(a == "--rx-pipeline") c.rx.pipeline = dnum(0, 1) != 0;
		else if(a == "--dev-pp") c.synth.dev_pp_hz = dnum(1e5, 30e6);
		else if(a == "--offset") c.synth.offset_hz = dnum(-61.44e6, 61.44e6);
		else if(a == "--cnr") c.synth.cnr_db = dnum(-20, 1000);
		else if(a == "--amplitude") c.synth.amplitude = (float)dnum(0.01, 1.0);
		else if(a == "--conj") c.synth.conj = true;
		else if(a == "--port") c.port = (int)dnum(1, 65535);
		else if(a == "--mjpeg-port") c.mjpeg_port = (int)dnum(0, 65535);
		else if(a == "--quality") c.quality = (int)dnum(1, 100);
		else if(a == "--tx") c.tx_enabled = dnum(0, 1) != 0;
		else if(a == "--tx-cap-dbm") c.tx_cap_dbm = (int)dnum(-100, 100);
		else if(a == "--boardconf") c.boardconf = val();
		else if(a == "-h" || a == "--help") { usage(); return 0; }
		else {
			fprintf(stderr, "fpvrxd: unknown option %s\n", a.c_str());
			usage();
			return 2;
		}
	}
	if(c.tx_cap_dbm > FPVRXD_TX_HARD_CAP_DBM) {
		fprintf(stderr, "fpvrxd: --tx-cap-dbm %d clamped to the hard cap %d\n", c.tx_cap_dbm, FPVRXD_TX_HARD_CAP_DBM);
		c.tx_cap_dbm = FPVRXD_TX_HARD_CAP_DBM;
	}
	if(c.vspa && c.vspa_script.empty()) {
		char p[4096];
		const ssize_t n = readlink("/proc/self/exe", p, sizeof p);
		const std::string exe = n > 0 ? std::string(p, (size_t)n) : std::string();
		c.vspa_script = exe.substr(0, exe.rfind('/') + 1) + "vspa/fpv_vspa.sh";
	}
	// FPV_TEST_CARD=on (appd config key): the bench test with the card that is installed next to the script
	const char *tc = getenv("FPV_TEST_CARD");
	if(c.vspa && c.vspa_tx_card.empty() && tc && !strcmp(tc, "on")) c.vspa_tx_card = c.vspa_script.substr(0, c.vspa_script.rfind('/') + 1) + "card2304.cs16";
	if(!c.vspa_tx_card.empty() && c.vspa_seconds == 0) c.vspa_seconds = 60;   // never transmit open-ended
	c.rx.fs_hz = c.fs_hz;
	if(mode == "selfloop" && !rx_channel_set) c.rx_channel = 1;   // the second radio card
	if(mode == "selftest") return run_selftest(c);
	if(mode == "selfloop") return run_selfloop(c);
	if(mode == "tx-only") return run_tx_only(c);
	if(mode == "probe") return run_probe(c);
	if(mode == "gen") return run_gen(c);
	if(mode == "bench") return run_bench(c);
	if(mode == "replay") return c.serve ? run_daemon(c, "replay") : run_replay(c);
	if(mode == "records") return c.serve ? run_daemon(c, "records") : run_records(c);
	return run_daemon(c, mode);
}
