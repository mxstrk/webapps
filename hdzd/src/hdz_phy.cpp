// SPDX-License-Identifier: MPL-2.0
// hdzd: HDZ-B physical layer building blocks (see hdz_phy.h)
// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
#include "hdz_phy.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>

namespace hdz {

// ---------------------------------------------------------------------------------------------
std::vector<uint8_t> prbs11(int n) {          // x^11 + x^2 + 1, all ones; SPEC §3 reference code
	uint32_t r = 0x7FF;                        // bit i = r[i] of the Python list
	std::vector<uint8_t> out(n);
	for (int k = 0; k < n; k++) {
		int b = ((r >> 10) ^ (r >> 1)) & 1;
		out[k] = (r >> 10) & 1;
		r = ((r << 1) | b) & 0x7FF;
	}
	return out;
}

std::vector<uint8_t> prbs15(int n) {          // x^15 + x^14 + 1, init 100101010000000
	const char *init = "100101010000000";
	uint32_t r = 0;
	for (int i = 0; i < 15; i++) r |= uint32_t(init[i] - '0') << i;
	std::vector<uint8_t> out(n);
	for (int k = 0; k < n; k++) {
		int b = ((r >> 13) ^ (r >> 14)) & 1;
		out[k] = b;
		r = ((r << 1) | b) & 0x7FFF;
	}
	return out;
}

// ---------------------------------------------------------------------------------------------
static bool in_active(int K) { return K >= -KMAX && K <= KMAX && !(K >= NULL_LO && K <= NULL_HI); }
static bool in_comb(int K) { return in_active(K) && (((K % 8) + 8) % 8) == 4; }
static bool in_res(int K) { return K >= -11 && K <= -9; }

static Layout build_layout() {
	Layout L;
	for (int K = -KMAX; K <= KMAX; K++)
		if (in_active(K)) L.active.push_back(K);
	for (int K : L.active)
		if (in_comb(K)) L.comb.push_back(K);
	// continual pilots: closest free carrier of A \ C \ R to t = -440 + 880 i / 23, ties lower K
	std::vector<int> taken;
	for (int i = 0; i < NCPIL; i++) {
		double t = -440.0 + 880.0 * i / 23.0;
		int best = 0;
		double bd = 1e9;
		for (int K : L.active) {
			if (in_comb(K) || in_res(K) || std::find(taken.begin(), taken.end(), K) != taken.end()) continue;
			double d = std::fabs(K - t);
			if (d < bd) { bd = d; best = K; }    // ascending K: strict < keeps the lower K on a tie
		}
		taken.push_back(best);
		L.cpil[i] = best;
	}
	std::sort(L.cpil.begin(), L.cpil.end());
	for (int p = 0; p < 4; p++) {
		for (int K : L.comb)
			if (((K + KMAX) / 8) % 4 == p) L.spil[p].push_back(K);
		for (int K = KMAX; K >= -KMAX; K--) {
			if (!in_active(K) || in_res(K)) continue;
			if (std::find(L.cpil.begin(), L.cpil.end(), K) != L.cpil.end()) continue;
			if (in_comb(K) && ((K + KMAX) / 8) % 4 == p) continue;
			L.data[p].push_back(K);
		}
	}
	L.w = prbs11(2 * KMAX + 1);
	return L;
}

const Layout &layout() {
	static const Layout L = build_layout();
	return L;
}

CellKind Layout::kind(int K, int p) const {
	if (!in_active(K)) return CK_NONE;
	if (in_res(K)) return CK_RES;
	if (std::find(cpil.begin(), cpil.end(), K) != cpil.end()) return CK_CPIL;
	if (in_comb(K) && ((K + KMAX) / 8) % 4 == p) return CK_SPIL;
	return CK_DATA;
}

// ---------------------------------------------------------------------------------------------
cf axis_map(uint8_t m) {
	switch (m & 3) {
	case 0: return cf(AXIS_AMP, 0);
	case 1: return cf(0, AXIS_AMP);
	case 2: return cf(-AXIS_AMP, 0);
	default: return cf(0, -AXIS_AMP);
	}
}

uint8_t axis_m_from_bits(int q1, int q0) {
	static const uint8_t t[4] = {0, 1, 3, 2};
	return t[(q1 << 1) | q0];
}

void axis_bits_from_m(uint8_t m, int &q1, int &q0) {
	static const uint8_t t[4] = {0, 1, 3, 2};   // inverse of the Gray table is itself
	int v = t[m & 3];
	q1 = v >> 1;
	q0 = v & 1;
}

// ---------------------------------------------------------------------------------------------
uint16_t crc16_ccitt_false(const uint8_t *d, size_t n) {
	uint16_t c = 0xFFFF;
	for (size_t i = 0; i < n; i++) {
		c ^= uint16_t(d[i]) << 8;
		for (int k = 0; k < 8; k++) c = (c & 0x8000) ? uint16_t((c << 1) ^ 0x1021) : uint16_t(c << 1);
	}
	return c;
}

std::array<uint8_t, 12> info_pack(const InfoBlock &b) {
	std::array<uint8_t, 12> by{};
	by[0] = 0xB5;
	by[1] = b.mode;
	by[2] = b.frame_counter >> 8;
	by[3] = b.frame_counter & 0xFF;
	by[4] = b.L >> 8;
	by[5] = b.L & 0xFF;
	by[6] = b.first_pic;
	by[7] = b.units_x;
	by[8] = b.units_y;
	by[9] = b.cells_per_unit;
	uint16_t c = crc16_ccitt_false(by.data(), 10);
	by[10] = c >> 8;
	by[11] = c & 0xFF;
	return by;
}

bool info_unpack(const std::array<uint8_t, 12> &by, InfoBlock &b) {
	if (by[0] != 0xB5) return false;
	uint16_t c = crc16_ccitt_false(by.data(), 10);
	if (by[10] != (c >> 8) || by[11] != (c & 0xFF)) return false;
	b.mode = by[1];
	b.frame_counter = uint16_t(by[2] << 8 | by[3]);
	b.L = uint16_t(by[4] << 8 | by[5]);
	b.first_pic = by[6];
	b.units_x = by[7];
	b.units_y = by[8];
	b.cells_per_unit = by[9];
	return true;
}

static inline int parity(unsigned v) { return __builtin_parity(v); }
constexpr unsigned G0 = 0133, G1 = 0171;

std::vector<uint8_t> conv_encode(const std::vector<uint8_t> &bits) {
	std::vector<uint8_t> out;
	out.reserve(bits.size() * 2);
	unsigned s = 0;                                  // 6 previous inputs, bit 5 = most recent
	for (uint8_t b : bits) {
		unsigned reg = (unsigned(b & 1) << 6) | s;   // bit 6 = current input (octal MSB)
		out.push_back(uint8_t(parity(reg & G0)));
		out.push_back(uint8_t(parity(reg & G1)));
		s = reg >> 1;
	}
	return out;
}

std::vector<uint8_t> viterbi_decode(const std::vector<float> &soft, int nbits) {
	constexpr int NS = 64;
	std::vector<float> pm(NS, -1e30f), npm(NS);
	pm[0] = 0;
	std::vector<uint8_t> dec(size_t(nbits) * NS);    // survivor: the input bit of the best predecessor
	std::vector<uint8_t> pred(size_t(nbits) * NS);
	for (int t = 0; t < nbits; t++) {
		float s0 = soft[2 * t], s1 = soft[2 * t + 1];
		std::fill(npm.begin(), npm.end(), -1e30f);
		for (int s = 0; s < NS; s++) {
			if (pm[s] < -1e29f) continue;
			for (int b = 0; b < 2; b++) {
				unsigned reg = (unsigned(b) << 6) | unsigned(s);
				int o0 = parity(reg & G0), o1 = parity(reg & G1);
				float m = pm[s] + (o0 ? s0 : -s0) + (o1 ? s1 : -s1);
				int ns = int(reg >> 1);
				if (m > npm[ns]) {
					npm[ns] = m;
					dec[size_t(t) * NS + ns] = uint8_t(b);
					pred[size_t(t) * NS + ns] = uint8_t(s);
				}
			}
		}
		pm.swap(npm);
	}
	std::vector<uint8_t> out(nbits);
	int s = 0;                                        // terminated by the 6 zero tail bits
	for (int t = nbits - 1; t >= 0; t--) {
		out[t] = dec[size_t(t) * NS + s];
		s = pred[size_t(t) * NS + s];
	}
	return out;
}

std::array<uint8_t, INFO_CODED_CELLS> info_cells(const InfoBlock &b) {
	auto by = info_pack(b);
	std::vector<uint8_t> bits;
	for (uint8_t v : by)
		for (int k = 7; k >= 0; k--) bits.push_back((v >> k) & 1);
	for (int k = 0; k < 6; k++) bits.push_back(0);
	auto coded = conv_encode(bits);                  // 204 bits
	std::array<uint8_t, INFO_CODED_CELLS> cells{};
	for (int m = 0; m < INFO_CODED_CELLS; m++) cells[m] = axis_m_from_bits(coded[2 * m], coded[2 * m + 1]);
	return cells;
}

// ---------------------------------------------------------------------------------------------
static FrameTables build_frame_tables() {
	const Layout &L = layout();
	FrameTables T;
	for (int p0 = 0; p0 < 4; p0++) {
		auto v = prbs15(2 * SYNC_SYMS * MAX_DATA);
		size_t k = 0;
		for (int j = 0; j < SYNC_SYMS; j++) {
			const auto &d = L.data[(p0 + j) & 3];
			T.sync[p0][j].resize(d.size());
			for (size_t c = 0; c < d.size(); c++, k += 2) T.sync[p0][j][c] = axis_m_from_bits(v[k], v[k + 1]);
		}
	}
	const int ncell = (427 - PIC_FIRST) * MAX_DATA;
	auto s = prbs15(4 * ncell);
	T.scr.resize(ncell);
	for (int c = 0; c < ncell; c++)
		T.scr[c] = uint8_t(s[4 * c] << 3 | s[4 * c + 1] << 2 | s[4 * c + 2] << 1 | s[4 * c + 3]);
	return T;
}

const FrameTables &frame_tables() {
	static const FrameTables T = build_frame_tables();
	return T;
}

// ---------------------------------------------------------------------------------------------
// Radix-2 decimation in time, 10 stages. Per-stage twiddles stored contiguously so the inner
// butterfly loop runs on unit stride (vectorises from stage 3 on).
Fft::Fft() : rev_(N) {
	for (int i = 0; i < N; i++) {
		int r = 0;
		for (int b = 0; b < 10; b++) r |= ((i >> b) & 1) << (9 - b);
		rev_[i] = r;
	}
	for (int half = 1; half < N; half <<= 1)
		for (int j = 0; j < half; j++) {
			double a = -M_PI * j / half;
			tw_.push_back(cf(float(std::cos(a)), float(std::sin(a))));
		}
}

void Fft::run(cf *a, bool inv) const {
	const cf *tw = tw_.data();
	// first two stages fused (radix-4 butterflies with trivial twiddles)
	for (int i = 0; i < N; i += 4) {
		cf x0 = a[i], x1 = a[i + 1], x2 = a[i + 2], x3 = a[i + 3];
		cf s0 = x0 + x1, d0 = x0 - x1, s1 = x2 + x3, d1 = x2 - x3;
		cf d1r = inv ? cf(-d1.imag(), d1.real()) : cf(d1.imag(), -d1.real());   // * (-j) fwd, (+j) inv
		a[i] = s0 + s1;
		a[i + 2] = s0 - s1;
		a[i + 1] = d0 + d1r;
		a[i + 3] = d0 - d1r;
	}
	tw += 3;   // skip the half = 1 and half = 2 tables
	for (int half = 4; half < N; half <<= 1) {
		for (int i = 0; i < N; i += 2 * half) {
			cf *p = a + i, *q = a + i + half;
			for (int j = 0; j < half; j++) {
				cf w = inv ? std::conj(tw[j]) : tw[j];
				cf t = q[j] * w;
				q[j] = p[j] - t;
				p[j] = p[j] + t;
			}
		}
		tw += half;
	}
}

void Fft::forward(const cf *in, cf *out) const {
	for (int i = 0; i < N; i++) out[rev_[i]] = in[i];
	run(out, false);
}

void Fft::inverse(const cf *in, cf *out) const {
	for (int i = 0; i < N; i++) out[rev_[i]] = in[i];
	run(out, true);
}

}  // namespace hdz
