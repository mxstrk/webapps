// SPDX-License-Identifier: MPL-2.0
// hdz_rxrec: the A53 side of the HDZ-B receiver as one small program, for the board proof before the
// the app (daemon/hdzd.py reads its status lines and latest.jpg).
//
//   VSPA records (SPEC §9, 528 B) -> HdzFrameRx (cell extraction, frame sync, info, descramble, picture)
//   -> every Nth frame a JPEG (src/jpeg.cpp) and/or PPM, one JSON line of stats at the end.
//
// Sources:
//   --rec FILE [--stride 528|576]   back-to-back records (the fx model's rec.bin: 528; a raw dump of the
//                                    image's host ring slots: 576)
//   --ring [PHYS]                   live: the image's host record ring through /dev/mem (default PHYS 0x9a400000 =
//                                    iqflood + 0x4000000, hdz_img.py RING), followed with HdzRingReader until
//                                    --seconds S or SIGINT/SIGTERM. Frame sync + info run on every frame; the picture is
//                                    decoded only for every --decode-every N-th frame (default 6 = 10 fps of 60) so one
//                                    A53 core keeps up. One status line per second on stderr; with --out, every
//                                    --latest-every N frames (default 30 = 2/s) the decoded picture replaces
//                                    DIR/latest.jpg (write + rename). A53 JPEG ~0.2 s, so keep it rare.
//
// --psnr scores each good frame against hdz_testcard(info.frame_counter), the bench TX's content.
#include "hdz_frame_rx.h"
#include "hdz_testcard.h"
#include "jpeg.h"

#include <chrono>
#include <csignal>
#include <fcntl.h>
#include <sys/mman.h>
#include <unistd.h>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <unordered_map>
#include <vector>

using namespace hdz;

static void usage() {
	fprintf(stderr,
	        "usage: hdz_rxrec --rec FILE [--stride 528|576] [--jpeg-every N] [--out DIR] [--ppm] [--psnr]\n"
	        "                 [--max-frames N] [--quality Q]\n"
	        "       hdz_rxrec --ring [PHYS] [--seconds S] [--decode-every N] [--jpeg-every N] [--out DIR] [--psnr]\n"
	        "                 [--quiet] [--hdr FILE] [--mem FILE (test: ring image file instead of /dev/mem)]\n");
	exit(2);
}

// 4:2:0 -> 4:4:4 by pixel replication (the JPEG encoder averages 2x2 again, so this is exact for its 4:2:0)
static void up444(const hdz_frame &f, std::vector<uint8_t> &cb, std::vector<uint8_t> &cr) {
	const int w = f.w, h = f.h, cw = w / 2;
	cb.resize((size_t)w * h); cr.resize((size_t)w * h);
	for (int y = 0; y < h; y++)
		for (int x = 0; x < w; x++) {
			const size_t s = (size_t)(y / 2) * cw + x / 2, d = (size_t)y * w + x;
			cb[d] = f.cb[s]; cr[d] = f.cr[s];
		}
}

static bool write_ppm(const std::string &path, const hdz_frame &f) {
	FILE *o = fopen(path.c_str(), "wb");
	if (!o) return false;
	fprintf(o, "P6\n%d %d\n255\n", f.w, f.h);
	std::vector<uint8_t> row((size_t)f.w * 3);
	for (int y = 0; y < f.h; y++) {
		for (int x = 0; x < f.w; x++) {
			const double Y = f.y[(size_t)y * f.w + x], U = f.cb[(size_t)(y / 2) * (f.w / 2) + x / 2] - 128.0,
			             V = f.cr[(size_t)(y / 2) * (f.w / 2) + x / 2] - 128.0;   // BT.601 full range (SPEC §6)
			const double rgb[3] = {Y + 1.402 * V, Y - 0.344136 * U - 0.714136 * V, Y + 1.772 * U};
			for (int c = 0; c < 3; c++) row[(size_t)x * 3 + c] = (uint8_t)std::lround(std::min(255.0, std::max(0.0, rgb[c])));
		}
		fwrite(row.data(), 1, row.size(), o);
	}
	fclose(o);
	return true;
}

static double psnr_plane(const std::vector<uint8_t> &a, const std::vector<uint8_t> &b) {
	double e = 0;
	for (size_t i = 0; i < a.size(); i++) { const double d = (double)a[i] - b[i]; e += d * d; }
	e /= (double)a.size();
	return e > 0 ? 10 * std::log10(255.0 * 255.0 / e) : 99.0;
}

static volatile sig_atomic_t g_stop = 0;
static void on_sig(int) { g_stop = 1; }

int main(int argc, char **argv) {
	std::string rec_path, out_dir = ".";
	int stride = 528, jpeg_every = 0, max_frames = 0, quality = 80, decode_every = 6, latest_every = 30;
	bool ppm = false, psnr = false, ring = false, quiet = false;
	unsigned long long ring_phys = 0x9a400000ull;
	std::string mem_path = "/dev/mem"; std::string hdr_path;
	double seconds = 0;
	for (int i = 1; i < argc; i++) {
		const std::string a = argv[i];
		auto val = [&]() -> const char * { if (i + 1 >= argc) usage(); return argv[++i]; };
		if (a == "--rec") rec_path = val();
		else if (a == "--stride") stride = atoi(val());
		else if (a == "--jpeg-every") jpeg_every = atoi(val());
		else if (a == "--out") out_dir = val();
		else if (a == "--ppm") ppm = true;
		else if (a == "--psnr") psnr = true;
		else if (a == "--max-frames") max_frames = atoi(val());
		else if (a == "--quality") quality = atoi(val());
		else if (a == "--ring") {
			ring = true;
			if (i + 1 < argc && argv[i + 1][0] != '-') ring_phys = strtoull(argv[++i], nullptr, 0);
		}
		else if (a == "--seconds") seconds = atof(val());
		else if (a == "--decode-every") decode_every = atoi(val());
		else if (a == "--latest-every") latest_every = atoi(val());
		else if (a == "--quiet") quiet = true;
		else if (a == "--hdr") hdr_path = val();      // --ring: header words 1..3 of every record (seq, phase/lock, timing)
		else if (a == "--mem") mem_path = val();      // test: a file holding head + slots, PHYS = offset in it
		else usage();
	}
	if (ring == !rec_path.empty() || (!ring && stride != 528 && stride != 576) || decode_every < 1) usage();
	FILE *in = nullptr;
	if (!ring) {
		in = fopen(rec_path.c_str(), "rb");
		if (!in) { perror(rec_path.c_str()); return 1; }
	}

	HdzFrameRx rx;
	if (ring) rx.set_decode(true);              // frame 0 is decoded; then every decode_every-th
	hdz::jpeg_encoder jpg;
	std::vector<uint8_t> jbuf, cb444, cr444;
	hdz_frame ref;
	std::unordered_map<uint32_t, std::vector<uint8_t>> ref_cache;
	uint64_t emitted = 0, scored = 0, jpegs = 0;
	double psnr_sum = 0, psnr_min = 1e9, enc_s = 0;
	bool stop = false;
	uint64_t decoded = 0;
	rx.on_frame = [&](const HdzFrameResult &r) {
		emitted++;
		const hdz_frame &f = rx.picture();
		const bool have_pic = !ring || (emitted - 1) % (uint64_t)decode_every == 0;
		if (ring) rx.set_decode(emitted % (uint64_t)decode_every == 0);   // for the next frame
		if (have_pic) decoded++;
		if (ring && have_pic && !out_dir.empty() && out_dir != "." && latest_every > 0 &&
		    (emitted - 1) % (uint64_t)latest_every < (uint64_t)decode_every) {
			up444(f, cb444, cr444);
			auto t0 = std::chrono::steady_clock::now();
			if (jpg.encode(f.y.data(), cb444.data(), cr444.data(), f.w, f.h, quality, jbuf)) {
				const std::string tmp = out_dir + "/.latest.jpg", fin = out_dir + "/latest.jpg";
				if (FILE *o = fopen(tmp.c_str(), "wb")) { fwrite(jbuf.data(), 1, jbuf.size(), o); fclose(o); rename(tmp.c_str(), fin.c_str()); }
			}
			enc_s += std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
		}
		if (psnr && have_pic && r.good()) {
			// hdz_testcard costs ~66 ms on the A53; the bench loop repeats its frame counters, so cache the Y planes
			auto it = ref_cache.find(r.info.frame_counter);
			if (it == ref_cache.end()) {
				if (ref_cache.size() >= 64) ref_cache.clear();
				hdz_testcard(r.info.frame_counter, ref);
				it = ref_cache.emplace(r.info.frame_counter, ref.y).first;
			}
			const double p = psnr_plane(f.y, it->second);
			psnr_sum += p; psnr_min = std::min(psnr_min, p); scored++;
		}
		const bool snap = have_pic && jpeg_every > 0 && (emitted - 1) % (uint64_t)jpeg_every == 0;
		if (snap) {
			char name[256];
			auto t0 = std::chrono::steady_clock::now();
			up444(f, cb444, cr444);
			if (jpg.encode(f.y.data(), cb444.data(), cr444.data(), f.w, f.h, quality, jbuf)) {
				snprintf(name, sizeof name, "%s/hdz_%06llu.jpg", out_dir.c_str(), (unsigned long long)emitted - 1);
				if (FILE *o = fopen(name, "wb")) { fwrite(jbuf.data(), 1, jbuf.size(), o); fclose(o); jpegs++; }
			}
			enc_s += std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
			if (ppm) {
				snprintf(name, sizeof name, "%s/hdz_%06llu.ppm", out_dir.c_str(), (unsigned long long)emitted - 1);
				write_ppm(name, f);
			}
		}
		if (!quiet) fprintf(stderr, "frame %llu seq0 %u fc %u sync %.2f info %s erased %d bad_units %d\n",
		        (unsigned long long)r.index, r.seq0, (unsigned)r.info.frame_counter, r.sync_score,
		        r.info_ok ? "ok" : "FAIL", r.erased_syms, r.bad_units);
		if (max_frames > 0 && emitted >= (uint64_t)max_frames) stop = true;
	};

	std::vector<uint32_t> buf((size_t)stride / 4);
	uint64_t nrec = 0;
	auto t0 = std::chrono::steady_clock::now();
	HdzRingReader rr;
	double cpu_s = 0;
	uint32_t last_prod = 0;
	std::vector<uint32_t> hdr;
	if (!hdr_path.empty()) hdr.reserve((size_t)(3 * 25600 * (seconds > 0 ? seconds + 1 : 60)));
	if (!ring) {
		while (!stop && fread(buf.data(), 1, (size_t)stride, in) == (size_t)stride) {
			rx.push(buf.data());
			nrec++;
		}
		fclose(in);
	} else {
		const size_t map_len = HDZ_RING_SLOT_OFF + (size_t)8192 * HDZ_REC_STRIDE;
		const int fd = open(mem_path.c_str(), O_RDONLY | O_SYNC);
		if (fd < 0) { perror(mem_path.c_str()); return 1; }
		void *m = mmap(nullptr, map_len, PROT_READ, MAP_SHARED, fd, (off_t)ring_phys);
		if (m == MAP_FAILED) { perror("mmap ring"); return 1; }
		const volatile uint8_t *base = static_cast<const volatile uint8_t *>(m);
		const volatile HdzRingHead *h = reinterpret_cast<const volatile HdzRingHead *>(base);
		signal(SIGINT, on_sig); signal(SIGTERM, on_sig);
		// start at the producer (no backlog of an older run); wait up to 5 s for the ring head
		for (int i = 0; i < 5000 && h->magic != HDZ_RING_MAGIC && !g_stop; i++) usleep(1000);
		if (h->magic != HDZ_RING_MAGIC) { fprintf(stderr, "hdz_rxrec: no ring magic at %#llx\n", ring_phys); return 1; }
		if (h->slots > 8192 || (h->slot_stride && h->slot_stride != HDZ_REC_STRIDE)) {
			fprintf(stderr, "hdz_rxrec: ring has %u slots x %u B, mapped 8192 x %u\n", (unsigned)h->slots,
			        (unsigned)h->slot_stride, (unsigned)HDZ_REC_STRIDE);
			return 1;
		}
		rr.reset(h->prod);
		last_prod = h->prod;
		auto tick = t0;
		uint64_t n_tick = 0, ok_tick = 0;
		clock_t c0 = clock();
		while (!stop && !g_stop) {
			const size_t n = rr.poll(base, [&](const uint32_t *rec) {
				if (!hdr_path.empty()) hdr.insert(hdr.end(), rec + 1, rec + 4);
				rx.push(rec);
			});
			nrec += n;
			if (n == 0) usleep(500);
			const auto now = std::chrono::steady_clock::now();
			const double el = std::chrono::duration<double>(now - t0).count();
			if (std::chrono::duration<double>(now - tick).count() >= 1.0) {
				const HdzFrameRxStats &s = rx.stats();
				const double dt = std::chrono::duration<double>(now - tick).count();
				fprintf(stderr, "[ring %.0fs] rec/s %.0f frames ok/s %.1f | total frames %llu ok %llu bad %llu lock %s | "
				        "lapped %llu torn %llu restarts %llu | prod %u state %u rx_ovr %u sym_lost %u | cpu %.2f\n",
				        el, (nrec - n_tick) / dt, (s.frames_ok - ok_tick) / dt, (unsigned long long)s.frames,
				        (unsigned long long)s.frames_ok, (unsigned long long)s.frames_bad, s.frame_lock ? "yes" : "no",
				        (unsigned long long)rr.lapped, (unsigned long long)rr.torn, (unsigned long long)rr.restarts,
				        (unsigned)h->prod, (unsigned)h->state, (unsigned)h->rx_ovr, (unsigned)h->sym_lost,
				        double(clock() - c0) / CLOCKS_PER_SEC / el);
				tick = now; n_tick = nrec; ok_tick = s.frames_ok;
			}
			if (seconds > 0 && el >= seconds) break;
		}
		cpu_s = double(clock() - c0) / CLOCKS_PER_SEC;
		if (!hdr_path.empty()) {
			FILE *o = fopen(hdr_path.c_str(), "wb");
			if (!o) perror(hdr_path.c_str());
			else { fwrite(hdr.data(), 4, hdr.size(), o); fclose(o); }
		}
		last_prod = h->prod;
		munmap(m, map_len);
		close(fd);
	}
	const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();

	const HdzFrameRxStats &s = rx.stats();
	const double signal_s = ring ? wall : nrec / 25568.18;
	printf("{\"records\":%llu,\"bad_magic\":%llu,\"undecided\":%llu,\"seq_gaps\":%llu,\"records_lost\":%llu,"
	       "\"resyncs\":%llu,\"frames\":%llu,\"frames_ok\":%llu,\"frames_bad\":%llu,\"frames_damaged\":%llu,"
	       "\"sync_miss\":%llu,\"frame_lock\":%s,\"jpegs\":%llu,\"jpeg_ms\":%.2f,\"signal_s\":%.3f,\"wall_s\":%.3f,"
	       "\"cpu_share\":%.3f,\"psnr_y_mean\":%.2f,\"psnr_y_min\":%.2f,\"psnr_frames\":%llu,\"decoded\":%llu,"
	       "\"ring\":%s,\"lapped\":%llu,\"torn\":%llu,\"prod_end\":%u,\"t_extract\":%.3f,\"t_frame\":%.3f,\"t_decode\":%.3f}\n",
	       (unsigned long long)s.records, (unsigned long long)s.bad_magic, (unsigned long long)s.undecided,
	       (unsigned long long)s.seq_gaps, (unsigned long long)s.records_lost, (unsigned long long)s.resyncs,
	       (unsigned long long)s.frames, (unsigned long long)s.frames_ok, (unsigned long long)s.frames_bad,
	       (unsigned long long)s.frames_damaged, (unsigned long long)s.sync_miss, s.frame_lock ? "true" : "false",
	       (unsigned long long)jpegs, jpegs ? 1e3 * enc_s / jpegs : 0.0, signal_s, wall,
	       ring ? (wall > 0 ? cpu_s / wall : 0.0) : (signal_s > 0 ? (wall - enc_s) / signal_s : 0.0),
	       scored ? psnr_sum / scored : 0.0, scored ? psnr_min : 0.0, (unsigned long long)scored,
	       (unsigned long long)decoded, ring ? "true" : "false", (unsigned long long)rr.lapped,
	       (unsigned long long)rr.torn, last_prod, s.t_extract, s.t_frame, s.t_decode);
	return s.frames_ok > 0 ? 0 : 1;
}
