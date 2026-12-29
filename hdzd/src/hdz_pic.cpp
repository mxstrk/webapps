// SPDX-License-Identifier: MPL-2.0
// hdzd: HDZ-B picture codec, mode B720 (see hdz_pic.h, SPEC.md §6, docs/CODEC.md).
//
// Encoder: float separable DCT (host / TX side only). Decoder: table-driven bit reader and a fixed-point
// separable IDCT that only visits the rows/columns the allocation table can make non-zero (A53 side).
#include "hdz_pic.h"

#include "hdz_pic_tables.h"

#include <cmath>
#include <cstring>

namespace hdz {

namespace {

static_assert(2 * tables::LUMA_BITS + 2 * tables::CHROMA_BITS == CELLS_PER_UNIT * 4, "unit size");
static_assert(tables::LUMA_BITS % 4 == 0 && tables::CHROMA_BITS % 4 == 0, "blocks are cell-aligned");

constexpr double PI = 3.14159265358979323846;

// One allocated position of a block type, in stream order.
struct field {
	uint8_t nat;    // natural index v*8+u
	uint8_t bits;   // width b[k] > 0
	int32_t step;   // q[k]
};

struct block_type {
	int rows;              // 8 (luma) or 4 (chroma); width is always 8
	int nfields = 0;
	field f[64];
	int used_rows = 0;     // rows v < used_rows can be non-zero
	int used_cols[8] = {}; // in row v, columns u < used_cols[v] can be non-zero
	int max_cols = 0;
};

// IDCT basis scaled by 2^12: M_N[x][k] = a_k cos((2x+1) k pi / 2N), a_0 = sqrt(1/N), a_k = sqrt(2/N)
struct idct_tab {
	int32_t m8[8][8], m4[4][4];
	int32_t m8t[8][8];           // m8t[k][x] = m8[x][k]
	double d8[8][8], d4[4][4];   // forward DCT-II, orthonormal: d_N[k][x] = a_k cos(...)
	idct_tab() {
		for (int x = 0; x < 8; x++)
			for (int k = 0; k < 8; k++) {
				const double a = k ? std::sqrt(2.0 / 8) : std::sqrt(1.0 / 8);
				const double v = a * std::cos((2 * x + 1) * k * PI / 16);
				m8[x][k] = m8t[k][x] = int32_t(std::lround(v * 4096));
				d8[k][x] = v;
			}
		for (int x = 0; x < 4; x++)
			for (int k = 0; k < 4; k++) {
				const double a = k ? std::sqrt(2.0 / 4) : std::sqrt(1.0 / 4);
				const double v = a * std::cos((2 * x + 1) * k * PI / 8);
				m4[x][k] = int32_t(std::lround(v * 4096));
				d4[k][x] = v;
			}
	}
};

const idct_tab& T() { static const idct_tab t; return t; }

block_type make_type(int rows, const uint8_t* zz, const uint8_t* b, const uint16_t* q, int n) {
	block_type t;
	t.rows = rows;
	for (int k = 0; k < n; k++) {
		if (!b[k]) continue;
		t.f[t.nfields++] = field{zz[k], b[k], int32_t(q[k])};
		const int v = zz[k] / 8, u = zz[k] % 8;
		if (v + 1 > t.used_rows) t.used_rows = v + 1;
		if (u + 1 > t.used_cols[v]) t.used_cols[v] = u + 1;
		if (u + 1 > t.max_cols) t.max_cols = u + 1;
	}
	return t;
}

const block_type& luma() {
	static const block_type t = make_type(8, tables::ZZ_LUMA, tables::B_LUMA, tables::Q_LUMA, 64);
	return t;
}
const block_type& chroma() {
	static const block_type t = make_type(4, tables::ZZ_CHROMA, tables::B_CHROMA, tables::Q_CHROMA, 32);
	return t;
}

// ---- encoder ----

struct bit_writer {
	uint8_t* nib;
	size_t pos = 0;   // stream bit index
	void put(uint32_t v, int n) {   // MSB first
		for (int i = n - 1; i >= 0; i--, pos++)
			if ((v >> i) & 1u) nib[pos >> 2] |= uint8_t(8u >> (pos & 3));
	}
};

// pixels: rows x 8, stride in bytes
void encode_block(const block_type& t, const uint8_t* px, int stride, bit_writer& bw) {
	const idct_tab& tb = T();
	const int R = t.rows;
	double x[8][8], h[8][8];
	for (int v = 0; v < R; v++)
		for (int u = 0; u < 8; u++) x[v][u] = double(px[v * stride + u]) - 128.0;
	for (int v = 0; v < R; v++)   // horizontal
		for (int k = 0; k < 8; k++) {
			double s = 0;
			for (int u = 0; u < 8; u++) s += tb.d8[k][u] * x[v][u];
			h[v][k] = s;
		}
	for (int i = 0; i < t.nfields; i++) {
		const field& f = t.f[i];
		const int kv = f.nat / 8, ku = f.nat % 8;
		double c = 0;
		for (int v = 0; v < R; v++) c += (R == 8 ? tb.d8[kv][v] : tb.d4[kv][v]) * h[v][ku];
		const int32_t lo = -(1 << (f.bits - 1)), hi = (1 << (f.bits - 1)) - 1;
		int32_t qv = int32_t(std::floor(c / f.step + 0.5));
		qv = qv < lo ? lo : (qv > hi ? hi : qv);
		bw.put(uint32_t(qv) & ((1u << f.bits) - 1u), f.bits);
	}
}

// ---- decoder ----

// One unit's 248 bits, big-endian in 64-bit words (plus a zero word so a field may straddle any boundary).
struct bit_reader {
	uint64_t w[5];
	unsigned pos = 0;
	explicit bit_reader(const uint8_t* nib) {   // nib: the unit's 62 cells
		for (int i = 0; i < 4; i++) {
			uint64_t v = 0;
			const int n = i < 3 ? 16 : CELLS_PER_UNIT - 48;
			for (int j = 0; j < n; j++) v = (v << 4) | (nib[i * 16 + j] & 15u);
			w[i] = v << (4 * (16 - n));
		}
		w[4] = 0;
	}
	int32_t get_signed(int n) {
		const unsigned i = pos >> 6, off = pos & 63;
		const uint64_t v = (w[i] << off) | (off ? w[i + 1] >> (64 - off) : 0);
		pos += unsigned(n);
		return int32_t(int64_t(v) >> (64 - n));   // arithmetic shift = sign extension
	}
};

inline uint8_t clip8(int32_t v) { return uint8_t(v < 0 ? 0 : (v > 255 ? 255 : v)); }

// Fixed-point IDCT, laid out for auto-vectorisation (8 lanes along x; NEON: 2 x int32x4 per row).
// Row pass is sparse: each decoded coefficient F[v][u] adds F * M8[.][u] to row v of tmp (only the positions the
// table sends are visited). Column pass is dense over the rows that can be non-zero.
// Scales: M = 2^12; tmp = 2^12 * F, >> 9 after the row pass (|tmp| < 2^16); column pass to 2^15, >> 15.
void decode_block(const block_type& t, bit_reader& br, uint8_t* px, int stride) {
	const idct_tab& tb = T();
	const int nv = t.used_rows;
	int32_t tmp[8][8];
	for (int v = 0; v < nv; v++)
		for (int x = 0; x < 8; x++) tmp[v][x] = 256;   // rounding for the >> 9
	for (int i = 0; i < t.nfields; i++) {
		const field& f = t.f[i];
		int32_t c = br.get_signed(f.bits) * f.step;
		c = c < -2048 ? -2048 : (c > 2047 ? 2047 : c);   // legal coefficients are within +-1024
		int32_t* r = tmp[f.nat >> 3];
		const int32_t* m = tb.m8t[f.nat & 7];
		for (int x = 0; x < 8; x++) r[x] += c * m[x];
	}
	for (int v = 0; v < nv; v++)
		for (int x = 0; x < 8; x++) tmp[v][x] >>= 9;
	const int R = t.rows;
	for (int y = 0; y < R; y++) {
		const int32_t* m = R == 8 ? tb.m8[y] : tb.m4[y];
		int32_t s[8];
		for (int x = 0; x < 8; x++) s[x] = (1 << 14) + (128 << 15);
		for (int v = 0; v < nv; v++)
			for (int x = 0; x < 8; x++) s[x] += m[v] * tmp[v][x];
		uint8_t* o = px + y * stride;
		for (int x = 0; x < 8; x++) o[x] = clip8(s[x] >> 15);
	}
}

} // namespace

int hdz_pic_table_version() { return tables::VERSION; }

void hdz_pic_encode(const hdz_frame& in, std::vector<uint8_t>& nibbles) {
	nibbles.assign(PIC_CELLS, 0);
	bit_writer bw{nibbles.data()};
	const block_type &L = luma(), &C = chroma();
	const int cw = in.w / 2;
	for (int uy = 0; uy < UNITS_Y; uy++)
		for (int ux = 0; ux < UNITS_X; ux++) {
			const uint8_t* y0 = &in.y[size_t(uy * 8) * in.w + ux * 16];
			encode_block(L, y0, in.w, bw);
			encode_block(L, y0 + 8, in.w, bw);
			const size_t co = size_t(uy * 4) * cw + ux * 8;
			encode_block(C, &in.cb[co], cw, bw);
			encode_block(C, &in.cr[co], cw, bw);
		}
}

void hdz_pic_decode(const uint8_t* nibbles, const uint8_t* unit_bad, hdz_frame& out) {
	if (!out.valid()) {
		out.w = PIC_W; out.h = PIC_H;
		out.alloc(128);
	}
	const block_type &L = luma(), &C = chroma();
	const int cw = out.w / 2;
	for (int u = 0; u < UNITS; u++) {
		if (unit_bad && unit_bad[u]) continue;
		const int uy = u / UNITS_X, ux = u % UNITS_X;
		bit_reader br(nibbles + size_t(u) * CELLS_PER_UNIT);
		uint8_t* y0 = &out.y[size_t(uy * 8) * out.w + ux * 16];
		decode_block(L, br, y0, out.w);
		decode_block(L, br, y0 + 8, out.w);
		const size_t co = size_t(uy * 4) * cw + ux * 8;
		decode_block(C, br, &out.cb[co], cw);
		decode_block(C, br, &out.cr[co], cw);
	}
}

} // namespace hdz
