// SPDX-License-Identifier: MPL-2.0
// hdzd: selftest of the host record consumer (src/hdz_records, src/hdz_frame_rx) against the fx model.
//
//   hdz_rec_test [--cnr 30,18,14] [--frames 10] [--rate 54] [--gap-cnr 18] [--tmp DIR] [--save-recs FILE] [--neg]
//   hdz_rec_test --decode-random N [--ref-decode]   decode N random frames only (worst-case cost counting)
//   hdz_rec_test --unit      parts 1 and 1b only (LUT, fast decoder; quick, e.g. under qemu-aarch64)
//   hdz_rec_test --bench FILE [--reps N] [--no-decode | --ref-decode]   replay a saved record file, CPU per frame
//                (no model; --ref-decode: hdz_pic_decode instead of hdz_pic_decode_fast)
//
// 1. LUT: random 1024-bin decisions -> model pack_record -> RecordUnpacker == input; per-phase data cells ==
//    model record_nib.
// 2. Per CNR: tools/hdz_loop's loop (TX -> hb54 x2 -> channel, CFO +50 kHz, SFO +20 ppm -> RxFx at 54 MS/s) with
//    the model dumping every record (rec.bin). The records are replayed through HdzFrameRx; checked: every record's
//    data-cell nibbles == model record_nib, and frame for frame (count, sync score, info, CRC, 334 800 nibbles,
//    decoded picture) == the model's own FrameLayer output; PSNR vs the test card equal.
// 3. Gaps (records of --gap-cnr): drops in the picture, sync and info parts of frames, a bad-magic record and one
//    gap > max_gap. Frames with gaps must be flagged (erased_syms > 0, good() false), concealed units must keep the
//    previous frame's pixels, untouched units/frames must equal the clean run, a resync must follow the big gap.
// --neg flips one decision bit of one record (only for HdzFrameRx): the test must FAIL.
//
// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
#include "hdz_frame_rx.h"
#include "hdz_pic.h"
#include "hdz_records.h"
#include "hdz_rx.h"
#include "hdz_rx_fx.h"
#include "hdz_testcard.h"
#include "hdz_tx.h"
#include "hdz_vspa.h"

#include <chrono>
#include <climits>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <memory>
#include <random>
#include <string>
#include <sys/stat.h>
#include <unistd.h>
#include <vector>

using namespace hdz;

namespace {

bool g_ok = true;
void check(bool c, const char *what) {
	if (!c) {
		std::printf("  FAIL: %s\n", what);
		g_ok = false;
	}
}

struct ModelFrame {
	bool info_ok;
	InfoBlock info;
	float sync;
	std::vector<uint8_t> nib;
};

// passes the fx model through, copying every frame its FrameLayer emits
class Tap : public RxBase {
public:
	Tap(std::unique_ptr<RxFx> in, std::vector<ModelFrame> *out) : in_(std::move(in)), out_(out) {
		in_->on_frame = [this](const RxFrame &f) {
			out_->push_back({f.info_ok, f.info, f.sync_score, f.nibbles});
			if (on_frame) on_frame(f);
		};
	}
	void push(const int16_t *iq, size_t n) override { in_->push(iq, n); }
	void push(const cf *x, size_t n) override { in_->push(x, n); }
	const RxStats &stats() const override { return in_->stats(); }
	double input_fs() const override { return in_->input_fs(); }
private:
	std::unique_ptr<RxFx> in_;
	std::vector<ModelFrame> *out_;
};

struct MyFrame {
	HdzFrameResult r;
	std::vector<uint8_t> nib, bad;
	hdz_frame pic;
};

std::vector<MyFrame> run_rx(const std::vector<uint32_t> &recs, HdzFrameRx &rx, bool keep = true) {
	std::vector<MyFrame> out;
	rx.on_frame = [&](const HdzFrameResult &r) {
		MyFrame m;
		m.r = r;
		if (keep) {
			m.nib = rx.nibbles();
			m.bad = rx.unit_bad();
			m.pic = rx.picture();
		}
		out.push_back(std::move(m));
	};
	for (size_t i = 0; i + HDZ_REC_WORDS <= recs.size(); i += HDZ_REC_WORDS) rx.push(recs.data() + i);
	return out;
}

double mse8(const std::vector<uint8_t> &a, const std::vector<uint8_t> &b) {
	double s = 0;
	for (size_t i = 0; i < a.size(); i++) {
		const double d = double(a[i]) - double(b[i]);
		s += d * d;
	}
	return s / double(a.size());
}
double psnr_of(double m) { return m <= 0 ? 99.0 : 10.0 * std::log10(255.0 * 255.0 / m); }

bool read_file(const std::string &p, std::vector<uint32_t> &w) {
	FILE *f = std::fopen(p.c_str(), "rb");
	if (!f) return false;
	std::fseek(f, 0, SEEK_END);
	const long n = std::ftell(f);
	std::fseek(f, 0, SEEK_SET);
	w.resize(size_t(n) / 4);
	const size_t got = std::fread(w.data(), 4, w.size(), f);
	std::fclose(f);
	w.resize(got - got % HDZ_REC_WORDS);
	return true;
}

// unit u's pixels equal in a and b?
bool unit_eq(const hdz_frame &a, const hdz_frame &b, int u) {
	const int ux = u % UNITS_X, uy = u / UNITS_X;
	for (int y = 0; y < 8; y++)
		for (int x = 0; x < 16; x++) {
			const size_t i = size_t(uy * 8 + y) * PIC_W + ux * 16 + x;
			if (a.y[i] != b.y[i]) return false;
		}
	for (int y = 0; y < 4; y++)
		for (int x = 0; x < 8; x++) {
			const size_t i = size_t(uy * 4 + y) * (PIC_W / 2) + ux * 8 + x;
			if (a.cb[i] != b.cb[i] || a.cr[i] != b.cr[i]) return false;
		}
	return true;
}

void rm_dump(const std::string &dir) {
	const char *nm[18] = {"meta.txt", "dec_in.bin", "dec_out.bin", "mix_out.bin", "fft_out.bin", "pilots.bin",
	                      "hq.bin", "q.bin", "c.bin", "gpcn.bin", "w.bin", "h.bin", "ginv.bin", "z.bin",
	                      "rec.bin", "R.bin", "H.bin", "s3.bin"};
	for (const char *n : nm) unlink((dir + "/" + n).c_str());
	rmdir(dir.c_str());
}

void print_cost(const HdzFrameRxStats &s, const char *tag) {
	const double f = double(std::max<uint64_t>(s.frames, 1));
	std::printf("  %s: %llu records, %llu frames | per record: extract %.2f us, frame layer %.2f us | per frame: "
	            "extract %.3f ms, frame layer %.3f ms, picture decode %.3f ms, total %.3f ms\n",
	            tag, (unsigned long long)s.records, (unsigned long long)s.frames, 1e6 * s.t_extract / double(s.records),
	            1e6 * s.t_frame / double(s.records), 1e3 * s.t_extract / f, 1e3 * s.t_frame / f, 1e3 * s.t_decode / f,
	            1e3 * (s.t_extract + s.t_frame + s.t_decode) / f);
}

int bench(const std::string &path, int reps, bool decode, bool fast) {
	std::vector<uint32_t> recs;
	if (!read_file(path, recs)) { std::perror(path.c_str()); return 2; }
	HdzFrameRxStats tot;
	double wall = 0;
	for (int k = 0; k < reps; k++) {
		HdzFrameRxConfig c;
		c.decode = decode;
		c.fast_decode = fast;
		HdzFrameRx rx(c);
		const auto t0 = std::chrono::steady_clock::now();
		run_rx(recs, rx, false);
		wall += std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
		const auto &s = rx.stats();
		tot.records += s.records, tot.frames += s.frames, tot.t_extract += s.t_extract, tot.t_frame += s.t_frame;
		tot.t_decode += s.t_decode;
	}
	print_cost(tot, "bench");
	std::printf("  wall per frame %.3f ms (%d reps, %llu frames) -> %.1f %% of one core at 60 fps\n",
	            1e3 * wall / double(tot.frames), reps, (unsigned long long)tot.frames,
	            100.0 * 60 * wall / double(tot.frames));
	return 0;
}

}  // namespace

int main(int argc, char **argv) {
	std::vector<double> cnrs = {30, 18, 14};
	int frames = 10;
	double rate = 54e6, gap_cnr = 18;
	std::string tmp = "/tmp", save, bench_file;
	bool neg = false, decode = true, fast = true, unit_only = false;
	int reps = 5, decode_random = 0;
	for (int i = 1; i < argc; i++) {
		std::string a = argv[i];
		auto next = [&]() -> const char * {
			if (i + 1 >= argc) { std::fprintf(stderr, "missing value for %s\n", a.c_str()); std::exit(2); }
			return argv[++i];
		};
		if (a == "--cnr") {
			cnrs.clear();
			std::string v = next();
			for (size_t p = 0; p < v.size();) {
				size_t q = v.find(',', p);
				cnrs.push_back(std::atof(v.substr(p, q - p).c_str()));
				if (q == std::string::npos) break;
				p = q + 1;
			}
		} else if (a == "--frames") frames = std::atoi(next());
		else if (a == "--rate") { const double r = std::atof(next()); rate = r == 27 ? 0 : r * 1e6; }
		else if (a == "--gap-cnr") gap_cnr = std::atof(next());
		else if (a == "--tmp") tmp = next();
		else if (a == "--save-recs") save = next();
		else if (a == "--bench") bench_file = next();
		else if (a == "--reps") reps = std::atoi(next());
		else if (a == "--no-decode") decode = false;
		else if (a == "--ref-decode") fast = false;
		else if (a == "--neg") neg = true;
		else if (a == "--unit") unit_only = true;
		else if (a == "--decode-random") decode_random = std::atoi(next());
		else { std::fprintf(stderr, "usage: see the header of tools/hdz_rec_test.cpp\n"); return 2; }
	}
	if (!bench_file.empty()) return bench(bench_file, reps, decode, fast);
	if (decode_random > 0) {             // worst-case decode cost: every coefficient random (instruction counting)
		std::mt19937 rng(3);
		std::vector<uint8_t> nib(PIC_NIBBLES);
		for (auto &x : nib) x = uint8_t(rng() & 15);
		hdz_frame f;
		for (int t = 0; t < decode_random; t++) (fast ? hdz_pic_decode_fast : hdz_pic_decode)(nib.data(), nullptr, f);
		std::printf("decoded %d random frames (%s), y[0] = %d\n", decode_random, fast ? "fast" : "ref", f.y[0]);
		return 0;
	}

	// ---- 1. LUT vs the model's pack_record / record_nib ----
	{
		RecordUnpacker up;
		std::mt19937 rng(7);
		uint8_t nib[N], back[N], cells[MAX_DATA], scr[N];
		uint32_t w[128];
		long bad = 0, badc = 0;
		for (int t = 0; t < 2000; t++) {
			for (int i = 0; i < N; i++) nib[i] = uint8_t(rng() & 15);
			vspa::pack_record(nib, w);
			up.unpack_all(w, back);
			for (int i = 0; i < N; i++) bad += back[i] != nib[i];
			const int p = t & 3, nd = up.data_cells(w, p, cells, scr);
			const auto &dp = up.data_pos(p);
			for (int i = 0; i < nd; i++) badc += cells[i] != vspa::record_nib(w, dp[i]);
			check(nd == (p == 3 ? 823 : 822), "data cell count");
		}
		std::printf("1. LUT: 2000 random records, %ld bin mismatches, %ld data-cell mismatches vs record_nib\n", bad, badc);
		check(bad == 0 && badc == 0, "LUT extraction");
	}

	// ---- 1b. fast picture decoder vs hdz_pic_decode: random streams (every coefficient random), concealment ----
	{
		std::mt19937 rng(11);
		std::vector<uint8_t> nib(PIC_NIBBLES), bad(UNITS);
		hdz_frame a, b;
		long diff = 0;
		double ta = 0, tb = 0;
		for (int t = 0; t < 12; t++) {
			for (auto &x : nib) x = uint8_t(rng() & 15);
			for (auto &x : bad) x = uint8_t((rng() & 15) == 0);
			const uint8_t *ub = t % 3 == 2 ? bad.data() : nullptr;
			const auto t0 = std::chrono::steady_clock::now();
			hdz_pic_decode(nib.data(), ub, a);
			const auto t1 = std::chrono::steady_clock::now();
			hdz_pic_decode_fast(nib.data(), ub, b);
			const auto t2 = std::chrono::steady_clock::now();
			ta += std::chrono::duration<double>(t1 - t0).count();
			tb += std::chrono::duration<double>(t2 - t1).count();
			diff += a.y != b.y || a.cb != b.cb || a.cr != b.cr;
		}
		std::printf("1b. fast decoder: 12 random frames (4 with concealment), %ld differ from hdz_pic_decode; x86 %.2f ms vs "
		            "%.2f ms per frame (worst case: random coefficients)\n", diff, 1e3 * tb / 12, 1e3 * ta / 12);
		check(diff == 0, "hdz_pic_decode_fast == hdz_pic_decode");
	}

	if (unit_only) cnrs.clear();

	// ---- 2. model loop per CNR ----
	std::vector<uint32_t> gap_recs;
	std::vector<MyFrame> gap_clean;
	std::printf("\n2. fx model loop (%g MS/s, CFO +50 kHz, SFO +20 ppm, %d TX frames) -> rec.bin -> HdzFrameRx\n",
	            rate ? rate / 1e6 : 27.0, frames);
	std::printf("   CNR | records  nib.err | model frames/info ok | host frames/info ok | identical | PSNR-Y model  host "
	            "| info CER\n");
	for (double cnr : cnrs) {
		char dn[64];
		std::snprintf(dn, sizeof dn, "/hdz_rec_test_%d_%g", int(getpid()), cnr);
		const std::string dir = tmp + dn;
		mkdir(dir.c_str(), 0775);
		std::vector<ModelFrame> mf;
		LoopCfg lc;
		lc.frames = frames;
		lc.radio_fs = rate;
		lc.ch.cnr_db = cnr;
		lc.ch.cfo_hz = 50e3;
		lc.ch.sfo_ppm = 20;
		lc.ch.seed = 1000 + uint32_t(cnr);
		lc.rx_factory = [&](const RxConfig &rc) -> std::unique_ptr<RxBase> {
			RxFxConfig fc;
			fc.in_fs = std::fabs(rate - 54e6) < 1 ? 54e6 : FS;
			fc.dump_dir = dir;
			fc.dump_syms = INT_MAX;
			return std::unique_ptr<RxBase>(new Tap(std::unique_ptr<RxFx>(new RxFx(rc, fc)), &mf));
		};
		loop_run(lc);
		std::vector<uint32_t> recs;
		const bool got = read_file(dir + "/rec.bin", recs);
		rm_dump(dir);
		check(got && !recs.empty(), "rec.bin from the model");
		if (!got) continue;
		const size_t nrec = recs.size() / HDZ_REC_WORDS;
		if (!save.empty() && std::fabs(cnr - gap_cnr) < 1e-9) {
			FILE *f = std::fopen(save.c_str(), "wb");
			if (f) { std::fwrite(recs.data(), 4, recs.size(), f); std::fclose(f); }
		}

		// per-record extraction vs the model's own record_nib
		RecordUnpacker up;
		long nerr = 0;
		uint8_t cells[MAX_DATA], scr[N];
		for (size_t k = 0; k < nrec; k++) {
			const uint32_t *r = recs.data() + k * HDZ_REC_WORDS;
			RecHeader h;
			check(rec_header(r, h), "record magic");
			const int nd = up.data_cells(r + 4, h.phase, cells, scr);
			const auto &dp = up.data_pos(h.phase);
			for (int i = 0; i < nd; i++) nerr += cells[i] != vspa::record_nib(r + 4, dp[i]);
		}
		std::vector<uint32_t> feed = recs;
		if (neg && nrec > 600) feed[600 * HDZ_REC_WORDS + 4 + 17] ^= 1u << 5;

		HdzFrameRx rx;
		auto my = run_rx(feed, rx);
		bool same = my.size() == mf.size();
		int m_ok = 0, h_ok = 0;
		for (const auto &m : mf) m_ok += m.info_ok;
		for (const auto &m : my) h_ok += m.r.info_ok;
		double pm = 0, ph = 0, cer_n = 0, cer_e = 0;
		int np = 0;
		for (size_t i = 0; i < std::min(my.size(), mf.size()); i++) {
			const ModelFrame &a = mf[i];
			const MyFrame &b = my[i];
			same = same && a.info_ok == b.r.info_ok && a.sync == b.r.sync_score && a.nib == b.nib;
			if (a.info_ok)
				same = same && a.info.frame_counter == b.r.info.frame_counter && a.info.L == b.r.info.L;
			cer_n += b.r.info_cells;
			cer_e += b.r.info_cell_err;
			if (!a.info_ok || a.info.frame_counter == 0) continue;
			hdz_frame src, md;
			hdz_testcard(a.info.frame_counter, src);
			hdz_pic_decode(a.nib.data(), nullptr, md);                 // the model's own decode
			same = same && md.y == b.pic.y && md.cb == b.pic.cb && md.cr == b.pic.cr;
			pm += mse8(md.y, src.y);
			ph += mse8(b.pic.y, src.y);
			np++;
		}
		std::printf("  %4.0f | %7zu  %7ld | %6zu / %-6d        | %6zu / %-6d       | %-9s | %6.2f   %6.2f | %.2e\n", cnr,
		            nrec, nerr, mf.size(), m_ok, my.size(), h_ok, same ? "yes" : "NO", np ? psnr_of(pm / np) : 0.0,
		            np ? psnr_of(ph / np) : 0.0, cer_n ? cer_e / cer_n : 0.0);
		check(nerr == 0, "record extraction vs record_nib");
		check(same, "host frames == model frames");
		check(m_ok >= frames - 2, "model locked (frames - 1 expected, first may be partial)");
		check(rx.stats().bad_magic == 0 && rx.stats().seq_gaps == 0 && rx.stats().resyncs == 0, "clean stream: no gaps");
		print_cost(rx.stats(), "x86 cost");
		if (std::fabs(cnr - gap_cnr) < 1e-9) { gap_recs = recs; gap_clean = std::move(my); }
	}

	// ---- 3. gaps ----
	if (!gap_recs.empty()) {
		std::printf("\n3. record gaps on the %g dB stream\n", gap_cnr);
		std::vector<size_t> fi;   // clean frames with info ok
		for (size_t i = 0; i < gap_clean.size(); i++)
			if (gap_clean[i].r.info_ok) fi.push_back(i);
		if (fi.size() < 5) { check(false, "need >= 5 clean frames for the gap test (use --frames >= 10)"); }
		else {
			const auto s0 = [&](size_t k) { return gap_clean[fi[k]].r.seq0; };
			std::map<uint32_t, int> drop;   // seq -> 1 drop, 2 bad magic
			for (uint32_t d = 100; d < 103; d++) drop[s0(1) + d] = 1;   // frame fi[1]: 3 picture symbols
			drop[s0(2) + 5] = 1;                                        // fi[2]: sync symbol 5
			drop[s0(3) + 13] = 1;                                       // fi[3]: info symbol 13
			drop[s0(4) + 200] = 2;                                      // fi[4]: bad magic in the picture
			const uint32_t big0 = s0(4) + 430, big1 = big0 + 600;       // > max_gap, after fi[4]: resync
			std::vector<uint32_t> g;
			int nbig = 0;
			for (size_t k = 0; k + HDZ_REC_WORDS <= gap_recs.size(); k += HDZ_REC_WORDS) {
				const uint32_t seq = gap_recs[k + 1];
				if (seq - big0 < big1 - big0) { nbig++; continue; }
				auto it = drop.find(seq);
				if (it != drop.end() && it->second == 1) continue;
				g.insert(g.end(), gap_recs.begin() + long(k), gap_recs.begin() + long(k + HDZ_REC_WORDS));
				if (it != drop.end()) g[g.size() - HDZ_REC_WORDS] ^= 0xFFu;
			}
			HdzFrameRx rx;
			auto my = run_rx(g, rx);
			const auto &st = rx.stats();
			std::printf("  stats: records %llu, bad magic %llu, gaps %llu (lost %llu), resyncs %llu, frames %llu (ok %llu, "
			            "bad %llu, damaged %llu), incomplete %llu, sync miss %llu\n",
			            (unsigned long long)st.records, (unsigned long long)st.bad_magic, (unsigned long long)st.seq_gaps,
			            (unsigned long long)st.records_lost, (unsigned long long)st.resyncs,
			            (unsigned long long)st.frames, (unsigned long long)st.frames_ok, (unsigned long long)st.frames_bad,
			            (unsigned long long)st.frames_damaged, (unsigned long long)st.frames_incomplete,
			            (unsigned long long)st.sync_miss);
			// map by seq0
			std::map<uint32_t, const MyFrame *> bys;
			for (const auto &m : my) bys[m.r.seq0] = &m;
			const char *what[5] = {"untouched", "3 picture symbols dropped", "sync symbol 5 dropped",
			                       "info symbol 13 dropped", "bad-magic record in the picture"};
			for (size_t k = 0; k < 5; k++) {
				const MyFrame &c = gap_clean[fi[k]];
				auto it = bys.find(c.r.seq0);
				if (it == bys.end()) {
					std::printf("  frame seq0 %u (%s): NOT emitted\n", c.r.seq0, what[k]);
					check(k == 3, "frame emitted");   // only a lost info symbol may cost the frame
					continue;
				}
				const MyFrame &m = *it->second;
				int diff_good = 0, conceal_ok = 0;
				const MyFrame *prev = nullptr;   // previous emitted frame in the gap run
				for (const auto &x : my)
					if (&x == &m) break;
					else prev = &x;
				for (int u = 0; u < UNITS; u++) {
					if (!m.bad[u]) diff_good += !unit_eq(m.pic, c.pic, u);
					else conceal_ok += prev && unit_eq(m.pic, prev->pic, u);
				}
				std::printf("  frame seq0 %u (%s): info %s, erased %d, good %d, bad units %d (concealed from prev %d), "
				            "units differing from clean %d\n",
				            c.r.seq0, what[k], m.r.info_ok ? "ok" : "FAIL", m.r.erased_syms, int(m.r.good()),
				            m.r.bad_units, conceal_ok, diff_good);
				check(diff_good == 0, "unflagged units equal the clean decode");
				if (k == 0) check(m.r.good() && m.r.erased_syms == 0, "untouched frame good");
				else check(!m.r.good() && m.r.erased_syms > 0, "frame with a gap flagged bad");
				if (k == 1 || k == 4) check(m.r.bad_units > 0 && conceal_ok == m.r.bad_units, "lost units concealed");
				if (k == 2 || k == 3) check(m.r.bad_units == 0, "no picture units lost");
			}
			check(st.bad_magic == 1, "bad magic counted");
			check(st.resyncs >= 1, "resync after the big gap");
			// a frame after the big gap must be found again (if the clean run had one starting after it)
			bool clean_after = false, found_after = false;
			for (const auto &c : gap_clean) clean_after = clean_after || (c.r.info_ok && int32_t(c.r.seq0 - big1) > 0);
			for (const auto &m : my) found_after = found_after || (m.r.good() && int32_t(m.r.seq0 - big1) > 0);
			std::printf("  big gap: %d records dropped (seq %u..%u), frame after it: clean run %s, gap run %s\n", nbig, big0,
			            big1 - 1, clean_after ? "yes" : "no", found_after ? "found" : "none");
			check(!clean_after || found_after, "re-lock after the big gap");
		}
	}

	// ---- 4. IMAGE header + ring (vspa/image/include/hdz_rec.h) ----
	if (!gap_recs.empty() && !gap_clean.empty()) {
		std::printf("\n4. IMAGE record header + HdzRingReader (the %g dB records re-headed, seq = ring index, 3 undecided first)\n",
		            gap_cnr);
		const size_t nrec = gap_recs.size() / HDZ_REC_WORDS;
		std::vector<uint32_t> img;
		for (int k = 0; k < 3; k++) {             // undecided records ahead of the first decided one
			std::vector<uint32_t> r(HDZ_REC_WORDS, 0);
			const int p = int((gap_recs[2] & 3) + 4 - 3 + k) & 3;
			r[0] = 0x485A0000u | uint32_t(p) << 8 | 1u;
			img.insert(img.end(), r.begin(), r.end());
		}
		for (size_t k = 0; k < nrec; k++) {
			const uint32_t *m = gap_recs.data() + k * HDZ_REC_WORDS;
			img.insert(img.end(), m, m + HDZ_REC_WORDS);
			uint32_t *r = img.data() + img.size() - HDZ_REC_WORDS;
			r[0] = 0x485A0000u | (m[2] & 3) << 8 | 2u | 1u;
			r[2] = (m[2] >> 16) | (m[3] & 0xFFFFu) << 16;
			r[3] = 0x12345678u;
		}
		for (size_t k = 0; k < img.size() / HDZ_REC_WORDS; k++) img[k * HDZ_REC_WORDS + 1] = uint32_t(k);
		// run through a simulated ring: 'slots' slots, the reader polls every 'every' records
		auto ring_run = [&](uint32_t slots, size_t every, HdzRingReader &rd) {
			std::vector<uint8_t> mem(HDZ_RING_SLOT_OFF + size_t(slots) * HDZ_REC_STRIDE, 0);
			HdzRingHead hd{};
			hd.magic = HDZ_RING_MAGIC, hd.version = 1, hd.slot_bytes = HDZ_REC_BYTES, hd.slot_stride = HDZ_REC_STRIDE;
			hd.slots = slots;
			HdzFrameRx rx;
			std::vector<MyFrame> out;
			rx.on_frame = [&](const HdzFrameResult &r) { out.push_back({r, rx.nibbles(), rx.unit_bad(), rx.picture()}); };
			const size_t n = img.size() / HDZ_REC_WORDS;
			for (size_t q = 0; q < n; q++) {
				std::memcpy(mem.data() + HDZ_RING_SLOT_OFF + (q & (slots - 1)) * HDZ_REC_STRIDE, &img[q * HDZ_REC_WORDS],
				            HDZ_REC_BYTES);
				hd.prod = uint32_t(q + 1);
				std::memcpy(mem.data(), &hd, sizeof hd);
				if ((q + 1) % every == 0 || q + 1 == n)
					rd.poll(mem.data(), [&](const uint32_t *rec) { rx.push(rec); });
			}
			std::printf("  ring %u slots, poll every %zu: records %llu (undecided %llu), lapped %llu, torn %llu, gaps %llu "
			            "(lost %llu), frames %llu (ok %llu, damaged %llu)\n", slots, every,
			            (unsigned long long)rx.stats().records, (unsigned long long)rx.stats().undecided,
			            (unsigned long long)rd.lapped, (unsigned long long)rd.torn, (unsigned long long)rx.stats().seq_gaps,
			            (unsigned long long)rx.stats().records_lost, (unsigned long long)rx.stats().frames,
			            (unsigned long long)rx.stats().frames_ok, (unsigned long long)rx.stats().frames_damaged);
			check(rx.stats().bad_magic == 0, "IMAGE header accepted");
			return out;
		};
		{
			HdzRingReader rd;
			auto out = ring_run(64, 40, rd);
			bool same = out.size() == gap_clean.size();
			for (size_t i = 0; same && i < out.size(); i++)
				same = out[i].r.info_ok == gap_clean[i].r.info_ok && out[i].nib == gap_clean[i].nib &&
				       out[i].pic.y == gap_clean[i].pic.y && out[i].r.seq0 == gap_clean[i].r.seq0 - gap_recs[1] + 3;
			std::printf("  no lapping: frames identical to the clean MODEL-header run: %s\n", same ? "yes" : "NO");
			check(same && rd.lapped == 0 && rd.torn == 0, "IMAGE ring, no lapping: identical frames");
		}
		{
			HdzRingReader rd;
			auto out = ring_run(64, 1000, rd);   // reader too slow: lapped every poll (936 records lost per 1000)
			int good = 0, flagged = 0;
			for (const auto &m : out) good += m.r.good(), flagged += !m.r.good();
			check(rd.lapped > 0, "lapping detected");
			std::printf("  lapped run: %d good / %d flagged frames, no crash\n", good, flagged);
		}
	}

	std::printf("\nRESULT: %s%s\n", g_ok ? "PASS" : "FAIL", neg ? " (--neg: FAIL expected)" : "");
	return g_ok ? 0 : 1;
}
