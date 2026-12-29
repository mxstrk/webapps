// SPDX-License-Identifier: MPL-2.0
// fpvrxd --selftest: hardware-free. JPEG encoder/decoder, then the full chain
// test card -> composite -> FM -> AWGN -> pal_receiver -> JPEG for several rates, CNRs and
// both spectrum polarities. Exit 0 and "SELFTEST OK" when every case passes.
#include "daemon.h"
#include "jpeg.h"
#include "line_source.h"
#include "pal.h"
#include "rfnm_json.h"
#include "ring_source.h"
extern "C" {
#include "../vspa/kernels/chroma/src/fpv_chroma.h"   // fpv_chroma_ref: the bit-exact model of the VSPA kernel
}

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

namespace fpvrx {

namespace {

int g_fail = 0;
void check(bool ok, const char *what, const char *detail = "") {
	printf("  [%s] %s %s\n", ok ? "PASS" : "FAIL", what, detail);
	if(!ok) g_fail++;
}

void test_jpeg() {
	printf("== jpeg ==\n");
	yuv_image img;
	make_test_pattern(img, 7);
	std::vector<uint8_t> Y, Cb, Cr;
	yuv_to_ycc8(img, Y, Cb, Cr);
	const int W = img.w, H = img.h;
	char d[200];
	for(int be = 0; be < 2; be++) {
		jpeg_encoder enc(be == 0 ? jpeg_encoder::OWN : jpeg_encoder::TURBO);
		if(be == 1 && !enc.turbo_available()) {
			printf("  [SKIP] turbo: libturbojpeg.so.0 not loadable\n");
			continue;
		}
		std::vector<uint8_t> out;
		auto t0 = std::chrono::steady_clock::now();
		const int reps = 10;
		bool ok = true;
		for(int i = 0; i < reps; i++) ok = ok && enc.encode(Y.data(), Cb.data(), Cr.data(), W, H, 85, out);
		double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count() / reps;
		jpeg_image dec;
		std::string e;
		bool dok = ok && jpeg_decode(out.data(), out.size(), dec, &e);
		double py = dok ? psnr_u8(Y, dec.y, W, H, 0, 0, W, H) : 0;
		double pcb = dok ? psnr_u8(Cb, dec.cb, W, H, 0, 0, W, H) : 0;
		double pcr = dok ? psnr_u8(Cr, dec.cr, W, H, 0, 0, W, H) : 0;
		snprintf(d, sizeof d, "(%s: %zu bytes, %.2f ms, decode %s, Y %.1f Cb %.1f Cr %.1f dB, %dx%d %d:%d)", enc.backend_name(), out.size(), ms,
		         dok ? "ok" : e.c_str(), py, pcb, pcr, dec.w, dec.h, dec.hs[0], dec.vs[0]);
		check(dok && dec.w == W && dec.h == H && dec.ncomp == 3 && dec.hs[0] == 2 && dec.vs[0] == 2 && py >= 40 && pcb >= 33 && pcr >= 33,
		      be == 0 ? "own encoder 4:2:0 round trip" : "turbo encoder 4:2:0 round trip (own decoder)", d);
		if(be == 0) {
			std::vector<uint8_t> cut(out.begin(), out.begin() + out.size() / 2);
			jpeg_image x;
			check(!jpeg_decode(cut.data(), cut.size(), x, &e), "truncated stream rejected", e.c_str());
			// odd size + extreme quality
			std::vector<uint8_t> o2;
			std::vector<uint8_t> y2(37 * 21), c2(37 * 21);
			for(size_t i = 0; i < y2.size(); i++) { y2[i] = (uint8_t)(i * 37); c2[i] = (uint8_t)(255 - i); }
			bool k = enc.encode(y2.data(), c2.data(), y2.data(), 37, 21, 100, o2) && jpeg_decode(o2.data(), o2.size(), x, &e);
			snprintf(d, sizeof d, "(37x21 q100: %s, Y %.1f dB)", k ? "ok" : e.c_str(), k ? psnr_u8(y2, x.y, 37, 21, 0, 0, 37, 21) : 0.0);
			check(k && x.w == 37 && x.h == 21, "odd size, quality 100", d);
			k = enc.encode(Y.data(), Cb.data(), Cr.data(), W, H, 1, o2) && jpeg_decode(o2.data(), o2.size(), x, &e);
			check(k, "quality 1 decodes");
		}
	}
}

struct rx_case {
	double fs, cnr;
	bool conj;
	double min_y;
	int expect_pol;
};

void test_rx(const rx_case &c) {
	printf("== rx fs %.2f MS/s, CNR %.0f dB, %s ==\n", c.fs / 1e6, c.cnr, c.conj ? "inverted spectrum (conj)" : "normal spectrum");
	synth_config sc;
	sc.fs_hz = c.fs;
	sc.cnr_db = c.cnr;
	sc.conj = c.conj;
	card_stream cs(sc);
	rx_config rc;
	rc.fs_hz = c.fs;
	pal_receiver rx(rc);
	yuv_image ref;
	std::vector<uint8_t> RY, RCb, RCr;
	std::vector<double> py, pc;
	frame_out last;
	rx.on_frame = [&](const frame_out &f) {
		int fn = (int)(f.sample_index / (c.fs * 0.04)) - 1;
		double best = 0, bc = 0;
		for(int dd = -1; dd <= 1; dd++) {
			make_test_pattern(ref, fn + dd);
			yuv_to_ycc8(ref, RY, RCb, RCr);
			double p = psnr_u8(RY, f.y, 720, 576, 16, 0, 704, 576);
			if(p > best) {
				best = p;
				bc = std::min(psnr_u8(RCb, f.cb, 720, 576, 16, 0, 704, 384), psnr_u8(RCr, f.cr, 720, 576, 16, 0, 704, 384));
			}
		}
		py.push_back(best);
		pc.push_back(bc);
		last = f;
	};
	const size_t B = 65536;
	std::vector<int16_t> iq(2 * B);
	size_t total = (size_t)(8 * 0.04 * c.fs);
	double push_s = 0;
	for(size_t done = 0; done < total; done += B) {
		cs.generate(iq.data(), B);
		auto t0 = std::chrono::steady_clock::now();
		rx.push(iq.data(), B);
		push_s += std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
	}
	const rx_stats &s = rx.stats();
	double ymin = 1e9, cmin = 1e9;
	for(size_t i = 2; i < py.size(); i++) {   // the first two frames may be partial (acquisition)
		ymin = std::min(ymin, py[i]);
		cmin = std::min(cmin, pc[i]);
	}
	char d[256];
	snprintf(d, sizeof d, "(%zu frames, pol %d, field_lock %d, colour %d, missed %llu, rt x%.1f)", py.size(), s.polarity, (int)s.field_lock, (int)s.colour,
	         (unsigned long long)s.lines_missed, (total / c.fs) / push_s);
	check(py.size() >= 5 && s.line_lock && s.field_lock && s.colour, "line + field + colour lock", d);
	check(s.polarity == c.expect_pol, "polarity detected", d);
	snprintf(d, sizeof d, "(min Y %.1f dB >= %.0f, min chroma %.1f dB)", ymin, c.min_y, cmin);
	check(py.size() >= 3 && ymin >= c.min_y, "Y PSNR", d);
	// decoded frame -> JPEG -> own decoder
	jpeg_encoder enc(jpeg_encoder::OWN);
	std::vector<uint8_t> j;
	jpeg_image dec;
	std::string e;
	bool ok = !last.y.empty() && enc.encode(last.y.data(), last.cb.data(), last.cr.data(), last.w, last.h, 75, j) && jpeg_decode(j.data(), j.size(), dec, &e);
	snprintf(d, sizeof d, "(%zu bytes, Y vs frame %.1f dB)", j.size(), ok ? psnr_u8(last.y, dec.y, last.w, last.h, 0, 0, last.w, last.h) : 0.0);
	check(ok && dec.w == 720 && dec.h == 576, "received frame -> JPEG decodable", d);
}

// VSPA path, host half: ideal records from the test card (exact headers, no VSPA chain) ->
// line_decoder -> frames. Both polarities, -0 words, and lost records (incl. line 623).
void test_records(int pol, bool lossy) {
	printf("== records (VSPA host path), polarity %+d%s ==\n", pol, lossy ? ", lost records" : "");
	line_decoder dec;
	std::vector<double> py, pc;
	dec.on_frame = [&](const frame_out &f) {
		double cb = 0, cr = 0;
		py.push_back(card_psnr(f, 11.52e6 * 8, &cb, &cr));
		pc.push_back(std::min(cb, cr));
	};
	uint64_t n = 0, dropped = 0;
	synth_records(8, 11.52e6, 8e6, pol, [&](const fpv_rec_hdr &h, const uint16_t *s) {
		n++;
		if(lossy && (n % 37 == 0 || (h.line == pal_timing::f2_last && (h.flags >> FPV_RF_FRAME_SHIFT) == 4))) {
			dropped++;
			return;
		}
		uint16_t w[FPV_REC_N];
		for(int k = 0; k < FPV_REC_N; k++) w[k] = s[k] == 0 ? 0x8000 : s[k];   // -0 must read as 0
		dec.push(h, w);
	});
	double ymin = 1e9, cmin = 1e9;
	for(size_t i = 1; i < py.size(); i++) {
		ymin = std::min(ymin, py[i]);
		cmin = std::min(cmin, pc[i]);
	}
	const rx_stats &st = dec.stats();
	char d[256];
	snprintf(d, sizeof d, "(%zu frames of 8, %llu records, %llu dropped, missed %llu, pol %d, colour %d)", py.size(),
	         (unsigned long long)dec.records(), (unsigned long long)dropped, (unsigned long long)st.lines_missed, st.polarity, (int)st.colour);
	check(py.size() >= (lossy ? 6u : 7u) && st.field_lock && st.colour && st.polarity == pol && st.lines_missed == dropped, "records -> frames", d);
	snprintf(d, sizeof d, "(min Y %.1f dB >= 30, min chroma %.1f dB >= 28; depth %.2f MHz, line %.3f us)", ymin, cmin, st.depth_mhz, st.line_us);
	check(py.size() >= 2 && ymin >= 30 && cmin >= 28 && std::fabs(st.depth_mhz - 8 * 0.3) < 0.01 && std::fabs(st.line_us - 64) < 1e-3,
	      "record decode PSNR + header stats", d);
}

// Format 2 (stage 6): the same ideal records through the bit-exact model of the VSPA chroma kernel
// (vspa/kernels/chroma/src/fpv_chroma_ref.c), as the RX-only image sends them, into line_decoder:
// the 720 grid scored against the card, the native 600 x 576 4:2:2 grid against the 720 decode
// (linear resample of its luma) and through the JPEG encoder.
void test_records2(int pol, bool lossy) {
	printf("== records format 2 (VSPA chroma kernel model), polarity %+d%s ==\n", pol, lossy ? ", lost records" : "");
	line_decoder_config c720, cn;
	c720.native = false;
	line_decoder d720(c720), dn(cn);
	std::vector<double> py, pc, pn;
	frame_out last720, lastn;
	d720.on_frame = [&](const frame_out &f) {
		double cb = 0, cr = 0;
		py.push_back(card_psnr(f, 11.52e6 * 8, &cb, &cr));
		pc.push_back(std::min(cb, cr));
		last720 = f;
	};
	dn.on_frame = [&](const frame_out &f) {
		lastn = f;
		if(last720.y.empty() || f.w != native_width) return;
		// native luma resampled to the 720 grid: pixel k is at native position (k / 13.5 - 0.625) * 11.52
		double se = 0;
		int n = 0;
		for(int r = 0; r < pal_timing::height; r++)
			for(int k = 40; k < 680; k++) {
				const double q = (k / 13.5 - 0.625) * 11.52;
				const int i = (int)q;
				const double fq = q - i, v = (1 - fq) * f.y[(size_t)r * f.w + i] + fq * f.y[(size_t)r * f.w + i + 1];
				const double e = v - last720.y[(size_t)r * 720 + k];
				se += e * e;
				n++;
			}
		pn.push_back(10 * std::log10(255.0 * 255.0 / std::max(1e-9, se / n)));
	};
	std::vector<uint16_t> x(FPV_CH_XN + 64), slot(FPV_REC2_SLOT / 2);
	uint64_t n = 0, dropped = 0;
	synth_records(8, 11.52e6, 8e6, pol, [&](const fpv_rec_hdr &h, const uint16_t *s) {
		n++;
		if(lossy && n % 37 == 0) {
			dropped++;
			return;
		}
		for(int k = 0; k < FPV_REC_N; k++) x[k] = s[k] == 0 ? 0x8000 : s[k];
		for(int k = FPV_REC_N; k < FPV_CH_XN; k++) x[k] = 0;
		std::fill(slot.begin(), slot.end(), 0);
		fpv_chroma_ref(x.data(), fpv_rec2_blank(h.flags, h.blank_q4), slot.data() + 16);
		fpv_rec_hdr h2 = h;
		h2.flags = (h.flags & ~FPV_RF_FMT_MASK) | (2u << FPV_RF_FMT_SHIFT);
		d720.push(h2, slot.data() + 16);
		dn.push(h2, slot.data() + 16);
	});
	double ymin = 1e9, cmin = 1e9, nmin = 1e9;
	for(size_t i = 1; i < py.size(); i++) {
		ymin = std::min(ymin, py[i]);
		cmin = std::min(cmin, pc[i]);
	}
	for(size_t i = 1; i < pn.size(); i++) nmin = std::min(nmin, pn[i]);
	const rx_stats &st = d720.stats();
	char d[256];
	snprintf(d, sizeof d, "(%zu frames of 8, %llu records, %llu dropped, missed %llu, pol %d, colour %d; min Y %.1f dB >= 30, min chroma %.1f dB >= 28)",
	         py.size(), (unsigned long long)d720.records(), (unsigned long long)dropped, (unsigned long long)st.lines_missed, st.polarity, (int)st.colour,
	         ymin, cmin);
	check(py.size() >= (lossy ? 6u : 7u) && st.field_lock && st.colour && st.polarity == pol && st.lines_missed == dropped && ymin >= 30 && cmin >= 28,
	      "format 2 -> 720 frames, card PSNR", d);
	std::vector<uint8_t> j;
	jpeg_encoder enc;
	jpeg_image dec;
	std::string e;
	const bool jok = !lastn.y.empty() && enc.encode(lastn.y.data(), lastn.cb.data(), lastn.cr.data(), lastn.w, lastn.h, 75, j, lastn.c422) &&
	                 jpeg_decode(j.data(), j.size(), dec, &e) && dec.w == native_width && dec.h == 576;
	snprintf(d, sizeof d, "(%zu frames %dx%d %s, luma vs the 720 decode min %.1f dB >= 38, JPEG %zu B %s)", pn.size(), lastn.w, lastn.h,
	         lastn.c422 ? "4:2:2" : "4:4:4", nmin, j.size(), e.c_str());
	check(pn.size() >= 6 && lastn.w == native_width && lastn.c422 && dn.stats().colour && nmin >= 38 && jok, "format 2 -> native 600 x 576 frames + JPEG", d);
}

// The live ring reader against a ring in plain memory, written the way the image does it (slot by seq,
// prod = written, lost = dropped): attach, wrap, image losses, lapping, a restart, foreign geometry.
void test_ring(uint32_t fmt) {
	printf("== record ring reader, format %u ==\n", fmt);
	const uint32_t slots = 64, sb = fmt == 2 ? FPV_REC2_SLOT : FPV_REC_BYTES, len = fmt == 2 ? FPV_REC2_LEN : FPV_REC_BYTES;
	const size_t bytes = FPV_RING_SLOT_OFF + (size_t)slots * sb;
	std::vector<uint64_t> mem(bytes / 8, 0);
	uint8_t *b = reinterpret_cast<uint8_t *>(mem.data());
	fpv_ring_head hd;
	uint32_t seq = 0;
	auto start = [&] {
		memset(b, 0, FPV_RING_SLOT_OFF);
		for(uint32_t q = 0; q < slots; q++) memset(b + FPV_RING_SLOT_OFF + (size_t)q * sb, 0xFF, 4);
		memset(&hd, 0, sizeof hd);
		hd.magic = FPV_RING_MAGIC;
		hd.version = fmt;
		hd.slot_bytes = sb;
		hd.slots = slots;
		seq = 0;
		memcpy(b, &hd, sizeof hd);
	};
	auto put = [&](bool lose) {
		if(lose) {
			hd.lost++;
		} else {
			fpv_rec_hdr h;
			memset(&h, 0, sizeof h);
			h.seq = seq;
			h.flags = fmt == 2 ? 2u << FPV_RF_FMT_SHIFT : 0;
			uint8_t *s = b + FPV_RING_SLOT_OFF + (size_t)(seq & (slots - 1)) * sb;
			memset(s, (int)(seq & 0xFF), sb);
			memcpy(s, &h, sizeof h);
			hd.prod++;
		}
		seq++;
		memcpy(b, &hd, sizeof hd);
	};
	ring_reader rd;
	std::vector<uint32_t> got;
	bool payload = true;
	auto poll = [&] {
		size_t n = 0;
		return rd.poll(b, bytes, n, [&](const fpv_rec_hdr &h, const uint16_t *p) {
			got.push_back(h.seq);
			const uint8_t *q = reinterpret_cast<const uint8_t *>(p);
			for(size_t i = 0; i < len - sizeof h; i++) payload = payload && q[i] == (h.seq & 0xFF);
		});
	};
	char d[200];
	check(poll() == ring_reader::NO_RING && got.empty(), "no magic: no ring");
	start();
	for(int k = 0; k < 500; k++) {   // several wraps, irregular polls
		put(false);
		if(k % 7 == 0) poll();
	}
	poll();
	bool order = got.size() == 500;
	for(size_t i = 0; order && i < got.size(); i++) order = got[i] == i;
	check(order && payload && !rd.lapped && !rd.image_lost, "stream from its first record, wraps, payload intact");
	got.clear();
	for(int k = 0; k < 300; k++) {   // the image drops single records and pairs
		put(k % 10 == 3 || k % 50 == 4);
		if(k % 5 == 0) poll();
	}
	poll();
	snprintf(d, sizeof d, "(%zu delivered, %llu lost, %llu lapped)", got.size(), (unsigned long long)rd.image_lost, (unsigned long long)rd.lapped);
	check(got.size() == 264 && rd.image_lost == 36 && !rd.lapped && got.back() == seq - 1, "records dropped by the image are counted, not waited for", d);
	got.clear();
	for(int k = 0; k < 1000; k++) put(false);
	poll();
	order = !got.empty() && got.back() == seq - 1;
	for(size_t i = 1; order && i < got.size(); i++) order = got[i] == got[i - 1] + 1;
	snprintf(d, sizeof d, "(%zu delivered, %llu lapped)", got.size(), (unsigned long long)rd.lapped);
	check(order && got.size() + rd.lapped == 1000 && got.size() <= slots, "lapped reader resumes inside the ring", d);
	got.clear();
	start();
	for(int k = 0; k < 20; k++) put(false);
	poll();
	check(got.size() == 20 && got[0] == 0 && rd.restarts == 1, "restarted stream read from its first record");
	ring_reader late;
	size_t n = 0;
	auto none = [](const fpv_rec_hdr &, const uint16_t *) {};
	const bool a0 = late.poll(b, bytes, n, none) == ring_reader::OK && n == 0;
	put(false);
	check(a0 && late.poll(b, bytes, n, none) == ring_reader::OK && n == 1, "late reader skips the backlog");
	hd.slots = 4096;                 // does not fit the mapping
	memcpy(b, &hd, sizeof hd);
	const bool g0 = poll() == ring_reader::BAD_RING;
	hd.slots = slots;
	hd.version = 3;
	memcpy(b, &hd, sizeof hd);
	check(g0 && poll() == ring_reader::BAD_RING, "unknown or oversized geometry refused");
}

void test_json() {
	printf("== status json ==\n");
	rx_stats s;
	s.snr_db = NAN;
	rfnm::jv v;
	bool ok = rfnm::jparse("{" + rx_stats_fields(s) + "}", v) && v.get("field_lock") && v.get("edge_jitter_ns");
	check(ok, "rx_stats_fields is valid JSON (NaN -> null)");
}

} // namespace

int run_selftest(const app_config &) {
	g_fail = 0;
	test_jpeg();
	test_json();
	test_ring(1);
	test_ring(2);
	test_records(1, false);
	test_records(-1, true);
	test_records2(1, false);
	test_records2(-1, true);
	test_rx({ 25e6, 40, false, 30, 1 });
	test_rx({ 30.72e6, 40, true, 30, -1 });
	test_rx({ 25e6, 40, true, 30, -1 });
	test_rx({ 50e6, 40, false, 30, 1 });
	test_rx({ 25e6, 16, false, 27, 1 });
	if(g_fail) {
		printf("SELFTEST FAILED: %d check(s)\n", g_fail);
		return 1;
	}
	printf("SELFTEST OK\n");
	return 0;
}

} // namespace fpvrx
