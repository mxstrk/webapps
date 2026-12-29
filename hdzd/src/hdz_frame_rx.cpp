// SPDX-License-Identifier: MPL-2.0
// hdzd: record-driven frame receiver (hdz_frame_rx.h).
// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
#include "hdz_frame_rx.h"

#include "hdz_pic_tables.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <utility>
#if defined(__aarch64__)
#include <arm_neon.h>
#endif

namespace hdz {

namespace {
using clk = std::chrono::steady_clock;
inline double secs(clk::time_point a, clk::time_point b) { return std::chrono::duration<double>(b - a).count(); }
}  // namespace

HdzFrameRx::HdzFrameRx(const HdzFrameRxConfig &cfg) : cfg_(cfg) {
	for (auto &r : ring_) r.nib.resize(MAX_DATA);
	votes_.resize(2 * INFO_CODED_CELLS);
	pic_nib_.assign(PIC_NIBBLES, 0);
	unit_bad_.assign(UNITS, 0);
	frame_tables();   // build the shared tables now, not inside the first frame
}

void HdzFrameRx::reset() {
	resync();
	have_last_ = false;
}

void HdzFrameRx::resync() {
	if (fr_active_) st_.frames_incomplete++;
	fr_active_ = framed_ = false;
	st_.frame_lock = false;
	for (auto &r : ring_) r.ok = false;
}

bool HdzFrameRx::push(const uint32_t *rec) {
	const auto t0 = cfg_.timing ? clk::now() : clk::time_point();
	RecHeader h;
	if (!rec_header(rec, h)) {
		st_.bad_magic++;
		return false;
	}
	st_.records++;
	if (have_last_) {
		const uint32_t d = h.seq - last_seq_;
		if (d == 0 || d > cfg_.max_gap || ((last_p_ + int(d & 3)) & 3) != h.phase) {
			if (d != 0 && d <= cfg_.max_gap) st_.phase_errors++;
			st_.resyncs++;
			resync();
		} else if (d > 1) {
			st_.seq_gaps++;
			st_.records_lost += d - 1;
			for (uint32_t i = 1; i < d; i++) symbol(r_++, (last_p_ + int(i & 3)) & 3, last_seq_ + i, nullptr);
		}
	}
	have_last_ = true;
	last_seq_ = h.seq;
	last_p_ = h.phase;
	last_hdr_ = h;
	if (!h.decided) {                 // IMAGE: loops still settling, payload not valid -> erasure
		st_.undecided++;
		symbol(r_++, h.phase, h.seq, nullptr);
		return true;
	}
	uint8_t *dst = ring_[r_ % SYNC_SYMS].nib.data();      // gather straight into the ring slot
	up_.data_cells(rec + HDZ_REC_HDR_WORDS, h.phase, dst, scratch_);
	if (cfg_.timing) st_.t_extract += secs(t0, clk::now());
	symbol(r_++, h.phase, h.seq, dst);
	return true;
}

float HdzFrameRx::sync_score(uint64_t s) const {
	const FrameTables &T = frame_tables();
	const int p0 = ring_[s % SYNC_SYMS].p;
	long match = 0, tot = 0;
	for (int j = 0; j < SYNC_SYMS; j++) {
		const RingSym &r = ring_[(s + j) % SYNC_SYMS];
		const auto &ref = T.sync[p0][j];
		const uint8_t *m = r.nib.data();
		const size_t n = ref.size();
		for (size_t c = 0; c < n; c++) match += axis_m_from_nibble(m[c]) == ref[c];
		tot += long(n);
	}
	return float(match) / float(tot);
}

void HdzFrameRx::frame_start(uint64_t s, float score) {
	if (fr_active_) st_.frames_incomplete++;      // previous frame did not complete (FrameLayer: frames_bad)
	fr_active_ = framed_ = true;
	fr_start_ = s;
	fr_L_ = 0;
	fr_miss_ = 0;
	std::fill(votes_.begin(), votes_.end(), 0.f);
	info_ctr_ = 0;
	pcell_ = 0;
	fr_ = HdzFrameResult();
	fr_.index = st_.frames;
	fr_.seq0 = ring_[s % SYNC_SYMS].seq;
	fr_.sync_score = score;
	for (const auto &r : ring_) fr_.erased_syms += r.erased;   // the 13 sync symbols
	std::fill(unit_bad_.begin(), unit_bad_.end(), 0);
	st_.frame_lock = true;
}

// info CRC passed: compare the decided cells of symbols 13/14 with the re-encoded block
void HdzFrameRx::info_check() {
	const auto cells = info_cells(fr_.info);
	int k = 0;
	for (int j = 13; j <= 14; j++) {
		const RingSym &r = ring_[(fr_start_ + j) % SYNC_SYMS];
		if (r.erased) { k += r.nd; continue; }
		for (int c = 0; c < r.nd; c++, k++) fr_.info_cell_err += axis_m_from_nibble(r.nib[c]) != cells[k % INFO_CODED_CELLS];
		fr_.info_cells += r.nd;
	}
}

void HdzFrameRx::frame_emit() {
	fr_active_ = false;
	if (cfg_.decode) {
		const auto t0 = cfg_.timing ? clk::now() : clk::time_point();
		(cfg_.fast_decode ? hdz_pic_decode_fast : hdz_pic_decode)(pic_nib_.data(), fr_.bad_units ? unit_bad_.data() : nullptr, pic_);
		if (cfg_.timing) {
			const double d = secs(t0, clk::now());
			st_.t_decode += d;
			excl_ += d;
		}
	}
	st_.frames++;
	if (fr_.good()) st_.frames_ok++;
	else st_.frames_bad++;
	if (fr_.erased_syms) st_.frames_damaged++;
	if (on_frame) {
		const auto t0 = cfg_.timing ? clk::now() : clk::time_point();
		on_frame(fr_);
		if (cfg_.timing) excl_ += secs(t0, clk::now());
	}
}

void HdzFrameRx::symbol(uint64_t r, int p, uint32_t seq, const uint8_t *nib) {
	const auto t0 = cfg_.timing ? clk::now() : clk::time_point();
	const FrameTables &T = frame_tables();
	const int nd = up_.ndata(p);
	RingSym &rs = ring_[r % SYNC_SYMS];
	if (!nib) std::memset(rs.nib.data(), 0, size_t(nd));        // nibble 0 -> axis 255: no match, no vote
	else if (nib != rs.nib.data()) std::memcpy(rs.nib.data(), nib, size_t(nd));
	rs.p = p;
	rs.nd = nd;
	rs.seq = seq;
	rs.ok = true;
	rs.erased = !nib;

	// H2/H3: fill the current frame
	if (fr_active_ && r > fr_start_) {
		const uint64_t j = r - fr_start_;
		if (j == 13 || j == 14) {
			fr_.erased_syms += rs.erased;
			for (int c = 0; c < nd; c++, info_ctr_++) {
				const uint8_t m = axis_m_from_nibble(rs.nib[c]);
				if (m == 255) continue;
				int q1, q0;
				axis_bits_from_m(m, q1, q0);
				const int k = info_ctr_ % INFO_CODED_CELLS;
				votes_[2 * k] += q1 ? 1.f : -1.f;
				votes_[2 * k + 1] += q0 ? 1.f : -1.f;
			}
			if (j == 14) {
				auto bits = viterbi_decode(votes_, INFO_CODED_CELLS);
				std::array<uint8_t, 12> by{};
				for (int i = 0; i < INFO_BITS; i++) by[i / 8] |= uint8_t(bits[i] << (7 - i % 8));
				fr_.info_ok = info_unpack(by, fr_.info);
				if (fr_.info_ok) {
					fr_L_ = fr_.info.L;
					info_check();
				}
			}
		} else if (j >= PIC_FIRST) {
			const size_t n = std::min(size_t(nd), size_t(PIC_NIBBLES) - pcell_);
			uint8_t *o = pic_nib_.data() + pcell_;
			const uint8_t *s = T.scr.data() + pcell_;
			if (nib) {
				for (size_t c = 0; c < n; c++) o[c] = nib[c] ^ s[c];
			} else if (n) {
				fr_.erased_syms++;
				std::memset(o, 0, n);
				for (size_t u = pcell_ / CELLS_PER_UNIT; u <= (pcell_ + n - 1) / CELLS_PER_UNIT; u++)
					if (!unit_bad_[u]) { unit_bad_[u] = 1; fr_.bad_units++; }
			}
			pcell_ += n;
			if (pcell_ == size_t(PIC_NIBBLES)) frame_emit();
		}
	}

	// H1: frame sync on the candidate s = r - 12 (FrameLayer::push)
	bool all = true;
	for (const auto &x : ring_) all = all && x.ok;
	if (all) {
		const uint64_t s = r - (SYNC_SYMS - 1);
		if (framed_) {
			const uint64_t lo = fr_start_ + (fr_L_ ? fr_L_ : 426), hi = fr_start_ + (fr_L_ ? fr_L_ : 427);
			if (s >= lo && s <= hi) {
				const float sc = sync_score(s);
				if (sc >= cfg_.sync_thr_track) frame_start(s, sc);
				else if (s == hi) {                  // missed: flywheel once, then free search
					st_.sync_miss++;
					st_.frame_lock = false;
					if (++fr_miss_ >= 2) framed_ = false;
					else { fr_start_ = lo; fr_L_ = 0; }
				}
			}
		} else {
			// free search: cheap pre-check of the last sync symbol (p(s) = p(r) since 12 = 0 mod 4)
			const auto &ref = T.sync[p][SYNC_SYMS - 1];
			long m = 0;
			for (int c = 0; c < nd; c++) m += axis_m_from_nibble(rs.nib[c]) == ref[c];
			if (m >= nd / 2) {
				const float sc = sync_score(s);
				if (sc >= cfg_.sync_thr_search) frame_start(s, sc);
			}
		}
	}
	if (cfg_.timing) st_.t_frame += secs(t0, clk::now()) - excl_;
	excl_ = 0;
}

// ---------------------------------------------------------------------------------------------------------------
// hdz_pic_decode_fast: the integer decoder of src/hdz_pic.cpp restructured for SIMD, bit-exact by construction (same
// products, same two rounding shifts, same clamps):
//   pass 1  tmp[v][x] = (256 + sum_f c_f m8t[u_f][x]) >> 9, c_f = clamp(value * step, +-2048)
//           fully unrolled at compile time from the constexpr tables of hdz_pic_tables.h: every field's word, shift,
//           width, step, row and column are constants (a few instructions per field); the clamp is emitted only for
//           fields whose range can reach it (none in table v1)
//   pass 2  out[y][x] = clip8(((1 << 14) + (128 << 15) + sum_v m[y][v] tmp[v][x]) >> 15)
//           row-outer: 2R accumulators, one multiply-by-lane per (row, output row, half); clip8 = saturating narrows
// A row v whose coefficients are all zero has tmp = 256 >> 9 = 0 and is skipped in pass 2 (exact, data dependent).
// aarch64: NEON intrinsics in pass 2; elsewhere the same arithmetic with GCC vector extensions.
namespace {
typedef int32_t v4 __attribute__((vector_size(16)));

struct FTabs {
	v4 m8t[8][2];                      // m8t[v] = column v of m8 (x = 0..7), 4 + 4 lanes
	v4 m4t[4];                         // m4t[v] = column v of m4 (y = 0..3)
	int32_t m8[8][8], m4[4][4];
	FTabs() {
		const double PI = 3.14159265358979323846;
		for (int x = 0; x < 8; x++)
			for (int k = 0; k < 8; k++) {
				const double a = k ? std::sqrt(2.0 / 8) : std::sqrt(1.0 / 8);
				m8[x][k] = int32_t(std::lround(a * std::cos((2 * x + 1) * k * PI / 16) * 4096));
			}
		for (int x = 0; x < 4; x++)
			for (int k = 0; k < 4; k++) {
				const double a = k ? std::sqrt(2.0 / 4) : std::sqrt(1.0 / 4);
				m4[x][k] = int32_t(std::lround(a * std::cos((2 * x + 1) * k * PI / 8) * 4096));
			}
		for (int v = 0; v < 8; v++)
			for (int x = 0; x < 8; x++) m8t[v][x >> 2][x & 3] = m8[x][v];
		for (int v = 0; v < 4; v++)
			for (int y = 0; y < 4; y++) m4t[v][y] = m4[y][v];
	}
};
const FTabs &ftabs() { static const FTabs t; return t; }

// the unit's 248 bits, MSB first, as 4 x 64-bit words (+ 1 zero word)
inline void funit(const uint8_t *nib, uint64_t *w) {
#if defined(__aarch64__)
	// words 0..2: 16 nibbles each -> 8 bytes (even << 4 | odd) -> byte-reversed = MSB first
	const uint8x16_t lo4 = vdupq_n_u8(15);
	for (int i = 0; i < 3; i++) {
		const uint8x16_t x = vandq_u8(vld1q_u8(nib + 16 * i), lo4);
		const uint8x16_t b = vorrq_u8(vshlq_n_u8(vuzp1q_u8(x, x), 4), vuzp2q_u8(x, x));
		w[i] = vget_lane_u64(vreinterpret_u64_u8(vrev64_u8(vget_low_u8(b))), 0);
	}
	{                                       // word 3: the last 14 nibbles (no read past the unit)
		uint64_t v = 0;
		for (int j = 0; j < CELLS_PER_UNIT - 48; j++) v = (v << 4) | (nib[48 + j] & 15u);
		w[3] = v << (4 * (64 - CELLS_PER_UNIT));
	}
#else
	for (int i = 0; i < 4; i++) {
		uint64_t v = 0;
		const int n = i < 3 ? 16 : CELLS_PER_UNIT - 48;
		for (int j = 0; j < n; j++) v = (v << 4) | (nib[i * 16 + j] & 15u);
		w[i] = v << (4 * (16 - n));
	}
#endif
	w[4] = 0;
}

struct LumaTab {
	static constexpr int ROWS = 8, N = 64;
	static constexpr const uint8_t *ZZ = tables::ZZ_LUMA, *B = tables::B_LUMA;
	static constexpr const uint16_t *Q = tables::Q_LUMA;
};
struct ChromaTab {
	static constexpr int ROWS = 4, N = 32;
	static constexpr const uint8_t *ZZ = tables::ZZ_CHROMA, *B = tables::B_CHROMA;
	static constexpr const uint16_t *Q = tables::Q_CHROMA;
};
template <class Tb> constexpr int field_off(int k) {   // bit offset of zigzag position k inside its block
	int o = 0;
	for (int i = 0; i < k; i++) o += Tb::B[i];
	return o;
}

template <class Tb, int BASE, int K>
inline void ffield(const FTabs &T, const uint64_t *w, v4 (&acc)[Tb::ROWS][2], int32_t (&any)[Tb::ROWS]) {
	constexpr int n = Tb::B[K];
	if constexpr (n != 0) {
		constexpr int P = BASE + field_off<Tb>(K), wi = P >> 6, sh = P & 63;
		constexpr int row = Tb::ZZ[K] >> 3, col = Tb::ZZ[K] & 7;
		constexpr int32_t q = Tb::Q[K];
		uint64_t v = w[wi] << sh;
		if constexpr (sh + n > 64) v |= w[wi + 1] >> (64 - sh);
		int32_t c = int32_t(int64_t(v) >> (64 - n)) * q;
		if constexpr (-(1 << (n - 1)) * q < -2048 || ((1 << (n - 1)) - 1) * q > 2047)
			c = c < -2048 ? -2048 : (c > 2047 ? 2047 : c);
		any[row] |= c;
		acc[row][0] += c * T.m8t[col][0];
		acc[row][1] += c * T.m8t[col][1];
	}
}
template <class Tb, int BASE, size_t... K>
inline void fpass1_all(const FTabs &T, const uint64_t *w, v4 (&acc)[Tb::ROWS][2], int32_t (&any)[Tb::ROWS],
                       std::index_sequence<K...>) {
	(ffield<Tb, BASE, int(K)>(T, w, acc, any), ...);
}
// pass 1 for one block: tmp rows (already >> 9) of the non-zero rows, their indices in rows[]; returns their count
template <class Tb, int BASE>
inline int fpass1(const FTabs &T, const uint64_t *w, v4 (*tmp)[2], int *rows) {
	v4 acc[Tb::ROWS][2];
	int32_t any[Tb::ROWS];
	for (int v = 0; v < Tb::ROWS; v++) acc[v][0] = acc[v][1] = v4{256, 256, 256, 256}, any[v] = 0;
	fpass1_all<Tb, BASE>(T, w, acc, any, std::make_index_sequence<Tb::N>());
	int nr = 0;
	for (int v = 0; v < Tb::ROWS; v++)
		if (any[v]) {
			tmp[nr][0] = acc[v][0] >> 9;
			tmp[nr][1] = acc[v][1] >> 9;
			rows[nr++] = v;
		}
	return nr;
}

constexpr int32_t BIAS = (1 << 14) + (128 << 15);

#if defined(__aarch64__)
inline int32x4_t nv(v4 x) { return int32x4_t(x); }
inline void fout(int32x4_t s0, int32x4_t s1, uint8_t *o) {
	const uint16x8_t h = vcombine_u16(vqshrun_n_s32(s0, 15), vqshrun_n_s32(s1, 15));   // >> 15, < 0 -> 0
	vst1_u8(o, vqmovn_u16(h));                                                          // > 255 -> 255
}
#define FMLA(y, c, l) s[y][0] = vmlaq_laneq_s32(s[y][0], t0, c, l), s[y][1] = vmlaq_laneq_s32(s[y][1], t1, c, l)
template <int BASE>
void fluma(const FTabs &T, const uint64_t *w, uint8_t *px, int stride) {
	v4 tmp[8][2];
	int rows[8];
	const int nr = fpass1<LumaTab, BASE>(T, w, tmp, rows);
	int32x4_t s[8][2];
	for (int y = 0; y < 8; y++) s[y][0] = s[y][1] = vdupq_n_s32(BIAS);
	for (int k = 0; k < nr; k++) {
		const int32x4_t t0 = nv(tmp[k][0]), t1 = nv(tmp[k][1]);
		const int32x4_t c0 = nv(T.m8t[rows[k]][0]), c1 = nv(T.m8t[rows[k]][1]);   // m[y][v], y = 0..3 | 4..7
		FMLA(0, c0, 0); FMLA(1, c0, 1); FMLA(2, c0, 2); FMLA(3, c0, 3);
		FMLA(4, c1, 0); FMLA(5, c1, 1); FMLA(6, c1, 2); FMLA(7, c1, 3);
	}
	for (int y = 0; y < 8; y++) fout(s[y][0], s[y][1], px + y * stride);
}
template <int BASE>
void fchroma(const FTabs &T, const uint64_t *w, uint8_t *px, int stride) {
	v4 tmp[4][2];
	int rows[4];
	const int nr = fpass1<ChromaTab, BASE>(T, w, tmp, rows);
	int32x4_t s[4][2];
	for (int y = 0; y < 4; y++) s[y][0] = s[y][1] = vdupq_n_s32(BIAS);
	for (int k = 0; k < nr; k++) {
		const int32x4_t t0 = nv(tmp[k][0]), t1 = nv(tmp[k][1]), c = nv(T.m4t[rows[k]]);
		FMLA(0, c, 0); FMLA(1, c, 1); FMLA(2, c, 2); FMLA(3, c, 3);
	}
	for (int y = 0; y < 4; y++) fout(s[y][0], s[y][1], px + y * stride);
}
#undef FMLA
#else
inline void fout(v4 s0, v4 s1, uint8_t *o) {
	const v4 zero = {0, 0, 0, 0}, top = {255, 255, 255, 255};
	s0 >>= 15;
	s1 >>= 15;
	s0 = s0 < zero ? zero : s0;
	s0 = s0 > top ? top : s0;
	s1 = s1 < zero ? zero : s1;
	s1 = s1 > top ? top : s1;
	for (int x = 0; x < 4; x++) o[x] = uint8_t(s0[x]), o[4 + x] = uint8_t(s1[x]);
}
template <class Tb, int BASE>
void fgen(const FTabs &T, const uint64_t *w, uint8_t *px, int stride) {
	constexpr int R = Tb::ROWS;
	v4 tmp[R][2];
	int rows[R];
	const int nr = fpass1<Tb, BASE>(T, w, tmp, rows);
	const v4 bias = {BIAS, BIAS, BIAS, BIAS};
	v4 s[R][2];
	for (int y = 0; y < R; y++) s[y][0] = s[y][1] = bias;
	for (int k = 0; k < nr; k++)
		for (int y = 0; y < R; y++) {
			const int32_t m = R == 8 ? T.m8[y][rows[k]] : T.m4[y][rows[k] & 3];
			s[y][0] += m * tmp[k][0];
			s[y][1] += m * tmp[k][1];
		}
	for (int y = 0; y < R; y++) fout(s[y][0], s[y][1], px + y * stride);
}
template <int BASE> inline void fluma(const FTabs &T, const uint64_t *w, uint8_t *px, int stride) {
	fgen<LumaTab, BASE>(T, w, px, stride);
}
template <int BASE> inline void fchroma(const FTabs &T, const uint64_t *w, uint8_t *px, int stride) {
	fgen<ChromaTab, BASE>(T, w, px, stride);
}
#endif
static_assert(2 * tables::LUMA_BITS + 2 * tables::CHROMA_BITS == CELLS_PER_UNIT * 4, "unit size");
static_assert(field_off<LumaTab>(64) == tables::LUMA_BITS && field_off<ChromaTab>(32) == tables::CHROMA_BITS, "tables");
}  // namespace

void hdz_pic_decode_fast(const uint8_t *nibbles, const uint8_t *unit_bad, hdz_frame &out) {
	if (!out.valid()) {
		out.w = PIC_W;
		out.h = PIC_H;
		out.alloc(128);
	}
	const FTabs &T = ftabs();
	constexpr int LB = tables::LUMA_BITS, CB = tables::CHROMA_BITS;
	const int cw = out.w / 2;
	uint64_t w[5];
	for (int u = 0; u < UNITS; u++) {
		if (unit_bad && unit_bad[u]) continue;
		const int uy = u / UNITS_X, ux = u % UNITS_X;
		funit(nibbles + size_t(u) * CELLS_PER_UNIT, w);
		uint8_t *y0 = &out.y[size_t(uy * 8) * out.w + ux * 16];
		fluma<0>(T, w, y0, out.w);
		fluma<LB>(T, w, y0 + 8, out.w);
		const size_t co = size_t(uy * 4) * cw + ux * 8;
		fchroma<2 * LB>(T, w, &out.cb[co], cw);
		fchroma<2 * LB + CB>(T, w, &out.cr[co], cw);
	}
}

}  // namespace hdz
