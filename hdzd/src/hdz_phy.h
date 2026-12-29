// SPDX-License-Identifier: MPL-2.0
// hdzd: HDZ-B physical layer building blocks (SPEC.md §1-§5): numerology, carrier sets,
// PRBS-11/-15, cell mappings, info block (CRC-16, K=7 convolutional code, Viterbi), 1024-pt FFT.
//
// Everything here is generated from the formulas of hdz/SPEC.md; no tables are copied from
// anywhere. This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
#pragma once

#include <array>
#include <cmath>
#include <complex>
#include <cstdint>
#include <vector>

namespace hdz {

using cf = std::complex<float>;

// |z|^2. NOT std::norm: libstdc++ computes that as abs(z)^2 via hypot (about 20 ns per call).
inline float norm2(cf z) { return z.real() * z.real() + z.imag() * z.imag(); }

// --- §1 numerology ---------------------------------------------------------------------
constexpr double FS = 27e6;           // OFDM clock
constexpr int N = 1024;               // FFT size
constexpr int NCP = 32;               // cyclic prefix
constexpr int NSYM = N + NCP;         // 1056 samples per symbol
constexpr double DF = FS / N;         // carrier spacing 26 367 Hz
constexpr int KMAX = 444;             // carriers -444 ... +444
constexpr int NULL_LO = -8, NULL_HI = 3;
constexpr int NACT = 877;
constexpr int NCOMB = 112;            // comb index c = (K+444)/8 = 0..111 (c = 55 is K = -4, in the null)
constexpr int NCPIL = 24;             // continual pilots
constexpr int FFT_OFFSET = 24;        // FFT window starts at n = 24 of the 1056-sample symbol (§8.1)

// --- §5/§6 frame and picture --------------------------------------------------------------
constexpr int SYNC_SYMS = 13;
constexpr int INFO_SYMS = 2;
constexpr int PIC_FIRST = SYNC_SYMS + INFO_SYMS;   // 15
constexpr int PIC_NIBBLES = 60 * 90 * 62;            // 334 800 nibbles per frame (B720)
constexpr int INFO_BITS = 96;
constexpr int INFO_CODED_CELLS = 102;              // (96 + 6 tail) * 2 / 2
constexpr int MAX_DATA = 823;
inline int frame_len(uint64_t frame_counter) { return frame_counter % 7 == 6 ? 427 : 426; }

inline int kbin(int K) { return K & (N - 1); }      // unshifted FFT bin of carrier K

// --- §2 carrier sets -----------------------------------------------------------------------
enum CellKind : uint8_t { CK_NONE = 0, CK_DATA, CK_SPIL, CK_CPIL, CK_RES };

struct Layout {
	std::vector<int> active;              // A, K ascending (877)
	std::vector<int> comb;                // C, K ascending (111)
	std::array<int, NCPIL> cpil;          // P, K ascending
	std::array<int, 3> res{{-11, -10, -9}};
	std::array<std::vector<int>, 4> spil; // S_p, K ascending
	std::array<std::vector<int>, 4> data; // D_p, K DESCENDING (cell order)
	std::vector<uint8_t> w;               // PRBS-11 per carrier, w[K+444]
	CellKind kind(int K, int p) const;
	float pilot_sign(int K) const { return w[K + KMAX] ? -1.f : 1.f; }
};
const Layout &layout();                   // built once on first use

// --- §3 sequences --------------------------------------------------------------------------
std::vector<uint8_t> prbs11(int n);
std::vector<uint8_t> prbs15(int n);

// --- §4 cell values ------------------------------------------------------------------------
constexpr float PILOT_AMP = 4.f / 3.f;
constexpr float QAM_LVL = 0.31622776601683794f;   // 1/sqrt(10)
constexpr float AXIS_AMP = 1.1401754250991380f;   // sqrt(1.3)
// nibble convention (ours): nibble bit 3 = b0 (I sign), bit 2 = b1 (Q sign),
// bit 1 = b2 (I outer), bit 0 = b3 (Q outer); b0 is the first bit of the stream.
inline cf qam16_map(uint8_t nib) {
	const float i = ((nib >> 1) & 1 ? 3.f : 1.f) * QAM_LVL, q = (nib & 1 ? 3.f : 1.f) * QAM_LVL;
	return cf((nib >> 3) & 1 ? -i : i, (nib >> 2) & 1 ? -q : q);
}
inline uint8_t qam16_decide(cf x) {               // hard decision on an equalised cell
	const float th = 2.f * QAM_LVL;
	return uint8_t((x.real() < 0) << 3 | (x.imag() < 0) << 2 | (std::fabs(x.real()) > th) << 1 |
	               (std::fabs(x.imag()) > th));
}
cf axis_map(uint8_t m);                   // m = 0..3 -> a * j^m
uint8_t axis_m_from_bits(int q1, int q0); // 00->0, 01->1, 10->3, 11->2
void axis_bits_from_m(uint8_t m, int &q1, int &q0);
// axis-QPSK point from a 16QAM nibble decision (§4 note); 255 if ambiguous (both or no outer flag)
inline uint8_t axis_m_from_nibble(uint8_t nib) {
	static constexpr uint8_t t[16] = {255, 1, 0, 255, 255, 3, 0, 255, 255, 1, 2, 255, 255, 3, 2, 255};
	return t[nib & 15];
}

// --- §5.2 info block -------------------------------------------------------------------------
uint16_t crc16_ccitt_false(const uint8_t *d, size_t n);
struct InfoBlock {
	uint8_t mode = 1;
	uint16_t frame_counter = 0;
	uint16_t L = 426;
	uint8_t first_pic = PIC_FIRST, units_x = 60, units_y = 90, cells_per_unit = 62;
};
std::array<uint8_t, 12> info_pack(const InfoBlock &b);             // incl. magic and CRC
bool info_unpack(const std::array<uint8_t, 12> &by, InfoBlock &b);  // false on magic/CRC error
// K = 7, g0 = 133, g1 = 171 (octal), MSB of the octal generator taps the current input bit
std::vector<uint8_t> conv_encode(const std::vector<uint8_t> &bits);  // appends nothing: caller adds tail
// soft[i] > 0 means coded bit i is more likely 1. Zero-terminated trellis. Returns nbits decoded bits.
std::vector<uint8_t> viterbi_decode(const std::vector<float> &soft, int nbits);
// the 102 coded axis-QPSK cells (m values) of one info block
std::array<uint8_t, INFO_CODED_CELLS> info_cells(const InfoBlock &b);

// --- §5 frame tables, shared by TX and RX --------------------------------------------------
struct FrameTables {
	// sync[p0][j]: axis-QPSK m of the data cells of sync symbol j (K-descending) when frame
	// symbol 0 has pilot phase p0 (the cell count per symbol depends on the phase)
	std::array<std::array<std::vector<uint8_t>, SYNC_SYMS>, 4> sync;
	// picture scrambler as nibbles (same convention as the picture nibbles), fresh PRBS-15 per
	// frame starting at picture cell 0; long enough for a 427-symbol frame
	std::vector<uint8_t> scr;
};
const FrameTables &frame_tables();

// --- 1024-point complex FFT, radix-2 DIT (first two stages fused), out of place ----------
class Fft {
public:
	Fft();
	void forward(const cf *in, cf *out) const;   // X[k] = sum x[n] e^{-j2pi kn/N}
	void inverse(const cf *in, cf *out) const;   // x[n] = sum X[k] e^{+j2pi kn/N}  (no 1/N)
private:
	std::vector<int> rev_;
	std::vector<cf> tw_;
	void run(cf *a, bool inv) const;
};

}  // namespace hdz
