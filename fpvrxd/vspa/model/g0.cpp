// SPDX-License-Identifier: MPL-2.0
// g0: the fixed-point VSPA chain model vs the float receiver on the
// generated test card.
//
//   card -> composite -> FM (8 MHz p-p) at 92.16 MS/s -> AWGN (CNR in the 92.16 MHz band) -> DC offset
//        -> 12-bit ADC (left-justified) ->
//        (a) model: SM16 -> fpv_dsp (DEC/DC/DISC/VID, AU arithmetic) -> fpv_sync (integer, VCPU code)
//            -> line records -> line_consumer (rx.cpp colour decode) -> frames
//        (b) float receiver src/rx.cpp on the same int16 samples at 92.16 MS/s
//        (c) float receiver at 23.04 MS/s on a card generated natively at 23.04 MS/s, CNR + 6.02 dB
//            (same noise density as (a)/(b) after the /4)
//   Y/Cb/Cr PSNR per frame vs the generated card (as tools/loop_test.cpp), mean and min per path.
//
//   g0 [frames=8] [cnr_db=30] [dc_i=300] [dc_q=-200] [conj=0] [vec_dir=]
//   vec_dir: also write the ISS vectors (input words per segment, records).
#include "../../src/pal.h"
#include "../../src/rx.h"
#include "consumer.h"
extern "C" {
#include "../common/fpv_sync.h"
#include "fpv_dsp.h"
}

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <string>
#include <vector>

using namespace fpvrx;

namespace {

struct score {
	const char *name;
	std::vector<double> y, cb, cr;
	void add(const frame_out &f, double fs) {
		int fn = (int)(f.sample_index / (fs * 0.04)) - 1;
		yuv_image ref;
		std::vector<uint8_t> RY, RCb, RCr;
		double best = 0, bc = 0, bcr = 0;
		for(int d = -1; d <= 1; d++) {
			make_test_pattern(ref, fn + d);
			yuv_to_ycc8(ref, RY, RCb, RCr);
			double p = psnr_u8(RY, f.y, 720, 576, 16, 0, 704, 576);
			if(p > best) {
				best = p;
				bc = psnr_u8(RCb, f.cb, 720, 576, 16, 0, 704, 384);
				bcr = psnr_u8(RCr, f.cr, 720, 576, 16, 0, 704, 384);
			}
		}
		y.push_back(best);
		cb.push_back(bc);
		cr.push_back(bcr);
	}
	static double mean(const std::vector<double> &v, size_t skip) {
		double a = 0;
		size_t n = 0;
		for(size_t i = skip; i < v.size(); i++) { a += v[i]; n++; }
		return n ? a / n : 0;
	}
	static double mn(const std::vector<double> &v, size_t skip) {
		double a = 1e9;
		for(size_t i = skip; i < v.size(); i++) a = std::min(a, v[i]);
		return v.size() > skip ? a : 0;
	}
	void print(size_t skip) const {
		printf("  %-34s frames %2zu | mean Y %5.2f Cb %5.2f Cr %5.2f | min Y %5.2f Cb %5.2f Cr %5.2f dB\n", name, y.size(),
		       mean(y, skip), mean(cb, skip), mean(cr, skip), mn(y, skip), mn(cb, skip), mn(cr, skip));
	}
};

struct model_ctx {
	line_consumer *cons;
	FILE *rec;
	uint64_t nrec;
	uint32_t first_s0;   // video sample index (11.52 MS/s) of the first record's 0H, minus FPV_REC_PRE
	int first_line;
};

void emit(const fpv_rec_hdr *h, const uint16_t *ring, void *vctx) {
	model_ctx *c = (model_ctx *)vctx;
	uint16_t s[FPV_REC_N];   // the record payload as on the wire: SM16 (fpv_rec.h)
	for(int k = 0; k < FPV_REC_N; k++) s[k] = ring[(h->s0 + (uint32_t)k) & (FPV_RING - 1)];
	if(!c->nrec) {
		c->first_s0 = h->s0 + FPV_REC_PRE;
		c->first_line = h->line;
	}
	c->cons->push(*h, s);
	if(c->rec) {
		fwrite(h, sizeof(*h), 1, c->rec);
		fwrite(s, sizeof(s), 1, c->rec);
	}
	c->nrec++;
}

inline uint32_t sm16(int v) {
	if(v < -32767) v = -32767;
	if(v > 32767) v = 32767;
	return v < 0 ? (uint32_t)(0x8000 | -v) : (uint32_t)v;
}

} // namespace

int main(int argc, char **argv) {
	const int frames = argc > 1 ? atoi(argv[1]) : 8;
	const double cnr = argc > 2 ? atof(argv[2]) : 30;
	const int dci = argc > 3 ? atoi(argv[3]) : 300, dcq = argc > 4 ? atoi(argv[4]) : -200;
	const int conj = argc > 5 ? atoi(argv[5]) : 0;
	const std::string vec = argc > 6 ? argv[6] : "";
	const double fs = 92.16e6;
	const size_t B = 512 * 128;   // 128 segments per block

	// (a) model + (b) float at 92.16
	composite_gen gen(fs);
	fm_modulator mod(fs, 8e6, 0.0, 0.5f);
	rx_config rc;
	rc.fs_hz = fs;
	pal_receiver rxf(rc);
	score sa{"model (VSPA chain, fixed point)"}, sb{"float rx.cpp @ 92.16 MS/s, same IQ"}, sc{"float rx.cpp @ 23.04 MS/s, native"};
	rxf.on_frame = [&](const frame_out &f) { sb.add(f, fs); };
	line_consumer cons;
	cons.on_frame = [&](const frame_out &f) { sa.add(f, fs); };
	static fpv_dsp dsp;
	static fpv_sync syn;
	fpv_dsp_init(&dsp);
	fpv_sync_init(&syn, 0);
	model_ctx mc{&cons, nullptr, 0, 0, 0};
	FILE *fin = nullptr, *fvid = nullptr;
	if(!vec.empty()) {
		fvid = fopen((vec + "/video_sm16.bin").c_str(), "wb");
		mc.rec = fopen((vec + "/records.bin").c_str(), "wb");
		fin = fopen((vec + "/input_sm16.bin").c_str(), "wb");
	}
	std::mt19937 rng(1);
	const double sig_p = 2 * std::pow(0.5 * 32767, 2) / 2;
	std::normal_distribution<float> nd(0.f, (float)std::sqrt(sig_p / std::pow(10, cnr / 10)));
	std::vector<float> comp(B);
	std::vector<int16_t> iq(2 * B);
	std::vector<uint32_t> w(B);
	std::vector<uint16_t> vid(64);
	const size_t total = (size_t)(frames * 0.04 * fs);
	for(size_t done = 0; done < total; done += B) {
		gen.generate(comp.data(), B);
		mod.run(comp.data(), iq.data(), B);
		for(size_t i = 0; i < 2 * B; i++) {
			float v = iq[i] + nd(rng) + (i & 1 ? dcq : dci);
			int q = (int)std::max(-32768.f, std::min(32767.f, v));
			iq[i] = (int16_t)(q & ~0xF);   // 12-bit ADC, left-justified
		}
		if(conj) for(size_t i = 0; i < B; i++) iq[2 * i + 1] = (int16_t)-iq[2 * i + 1];
		rxf.push(iq.data(), B);
		for(size_t i = 0; i < B; i++) w[i] = sm16(iq[2 * i]) | (sm16(iq[2 * i + 1]) << 16);
		if(fin) fwrite(w.data(), 4, B, fin);
		for(size_t s = 0; s < B / 512; s++) {
			fpv_dsp_segment(&dsp, &w[s * 512], vid.data());
			if(fvid) fwrite(vid.data(), 2, 64, fvid);
			fpv_sync_push(&syn, vid.data(), emit, &mc);
		}
	}
	if(mc.rec) fclose(mc.rec);
	if(fin) fclose(fin);
	if(fvid) fclose(fvid);

	// (c) float at 23.04 native, same noise density
	{
		const double f2 = 23.04e6;
		composite_gen g2(f2);
		fm_modulator m2(f2, 8e6, 0.0, 0.5f);
		rx_config r2;
		r2.fs_hz = f2;
		pal_receiver rx2(r2);
		rx2.on_frame = [&](const frame_out &f) { sc.add(f, f2); };
		std::mt19937 rng2(2);
		std::normal_distribution<float> n2(0.f, (float)std::sqrt(sig_p / std::pow(10, (cnr + 6.0206) / 10)));
		const size_t B2 = B / 4, tot2 = (size_t)(frames * 0.04 * f2);
		for(size_t done = 0; done < tot2; done += B2) {
			g2.generate(comp.data(), B2);
			m2.run(comp.data(), iq.data(), B2);
			for(size_t i = 0; i < 2 * B2; i++) {
				float v = iq[i] + n2(rng2) + (i & 1 ? dcq : dci);
				int q = (int)std::max(-32768.f, std::min(32767.f, v));
				iq[i] = (int16_t)(q & ~0xF);
			}
			if(conj) for(size_t i = 0; i < B2; i++) iq[2 * i + 1] = (int16_t)-iq[2 * i + 1];
			rx2.push(iq.data(), B2);
		}
	}
	printf("G0: %d frames, CNR %.1f dB (92.16 MHz band), DC %+d/%+d LSB, conj %d; PSNR vs the generated card, first frame skipped\n",
	       frames, cnr, dci, dcq, conj);
	sa.print(1);
	sb.print(1);
	sc.print(1);
	printf("  model sync: pol %d lines %u hit %u missed %u relocks %u vsyncs %u field_resyncs %u frames %u records %llu seq_gaps %llu\n",
	       syn.pol, syn.lines, syn.hits, syn.missed, syn.relocks, syn.vsyncs, syn.field_resyncs, syn.frames,
	       (unsigned long long)mc.nrec, (unsigned long long)cons.seq_gaps);
	const rx_stats &st = rxf.stats();
	printf("  float sync: pol %d lines %llu hit %llu missed %llu relocks %llu vsyncs %llu field_resyncs %llu\n", st.polarity,
	       (unsigned long long)st.lines, (unsigned long long)st.lines_hit, (unsigned long long)st.lines_missed,
	       (unsigned long long)st.relocks, (unsigned long long)st.vsyncs, (unsigned long long)st.field_resyncs);
	const double dy = score::mean(sb.y, 1) - score::mean(sa.y, 1);
	const double dcb = score::mean(sb.cb, 1) - score::mean(sa.cb, 1), dcr = score::mean(sb.cr, 1) - score::mean(sa.cr, 1);
	printf("  model acquisition: 1 %% / 99 %% points of S7 = %d / %d\n", (int)syn.acq_lo, (int)syn.acq_hi);
	if(mc.nrec)
		printf("  model time-to-lock: first record at video sample %u = %.1f ms = %.0f lines (PAL line %d)\n", mc.first_s0,
		       mc.first_s0 / 11.52e3, mc.first_s0 / 737.28, mc.first_line);
	else
		printf("  model time-to-lock: no record\n");
	if(sb.y.size() <= 1) {   // no reference: the float path made no scored frame, so the comparison says nothing
		printf("G0 NO-REF: float 0 frames (float(92.16) made %zu frames, model %zu); not a PASS\n", sb.y.size(), sa.y.size());
		return 2;
	}
	const bool pass = sa.y.size() + 1 >= sb.y.size() && sa.y.size() > 1 && dy <= 1.0 && dcb <= 1.0 && dcr <= 1.0;
	printf("G0 %s: float(92.16) - model = Y %+.2f Cb %+.2f Cr %+.2f dB (gate: each <= 1.0 dB, frame count within 1)\n",
	       pass ? "PASS" : "FAIL", dy, dcb, dcr);
	return pass ? 0 : 1;
}
