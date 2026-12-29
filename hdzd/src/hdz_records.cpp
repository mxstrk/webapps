// SPDX-License-Identifier: MPL-2.0
// hdzd: record v1 cell extraction (hdz_records.h).
// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
#include "hdz_records.h"

#include <cstring>

namespace hdz {

bool rec_header(const uint32_t *r, RecHeader &h) {
	h = RecHeader();
	h.seq = r[1];
	if ((r[0] >> 16) == HDZ_REC_MAGIC_HI && (r[0] & 1u)) {
		h.format = RecHeader::IMAGE;
		h.phase = int((r[0] >> 8) & 3);
		h.decided = (r[0] >> 1) & 1u;
		h.cpe_q15 = int16_t(uint16_t(r[2]));
		h.timing = int16_t(uint16_t(r[2] >> 16));
		h.f_q32 = r[3];
		return true;
	}
	if (r[0] == HDZ_REC_MAGIC) {
		h.format = RecHeader::MODEL;
		h.phase = int(r[2] & 3);
		h.flags = uint8_t(r[2] >> 8);
		h.cpe_q15 = int16_t(uint16_t(r[2] >> 16));
		h.timing = int16_t(uint16_t(r[3]));
		return true;
	}
	return false;
}

int RecordUnpacker::bitrev10(int i) {
	int r = 0;
	for (int b = 0; b < 10; b++) r |= ((i >> b) & 1) << (9 - b);
	return r;
}

RecordUnpacker::RecordUnpacker() {
	// byte = 8 lanes = 4 cells, cell i: I lane = bit 2i, Q lane = bit 2i+1; out byte i of the 32-bit word = cell i
	for (int v = 0; v < 256; v++) {
		uint32_t hi = 0, lo = 0;
		for (int i = 0; i < 4; i++) {
			const uint32_t I = (v >> (2 * i)) & 1, Q = (v >> (2 * i + 1)) & 1;
			hi |= (I << 3 | Q << 2) << (8 * i);
			lo |= (I << 1 | Q) << (8 * i);
		}
		lut_hi_[v] = hi;
		lut_lo_[v] = lo;
	}
	const Layout &L = layout();
	for (int p = 0; p < 4; p++)
		for (int K : L.data[p]) dpos_[p].push_back(uint16_t(binpos(K)));
}

void RecordUnpacker::unpack_all(const uint32_t *w, uint8_t *out) const {
	static const uint16_t one = 1;
	const bool le = *reinterpret_cast<const uint8_t *>(&one) == 1;
	for (int g = 0; g < 16; g++, w += 8)                // 64 bins per group
		for (int line = 0; line < 2; line++)
			for (int h = 0; h < 2; h++) {               // word h of the line: cells 16h .. 16h+15
				const uint32_t a = w[line * 2 + h], b = w[4 + line * 2 + h];
				uint8_t *o = out + g * 64 + line * 32 + h * 16;
				for (int k = 0; k < 4; k++) {
					uint32_t v = lut_hi_[(a >> (8 * k)) & 255] | lut_lo_[(b >> (8 * k)) & 255];
					if (!le) v = __builtin_bswap32(v);
					std::memcpy(o + 4 * k, &v, 4);
				}
			}
}

int RecordUnpacker::data_cells(const uint32_t *payload, int p, uint8_t *nib, uint8_t *scratch) const {
	unpack_all(payload, scratch);
	const std::vector<uint16_t> &d = dpos_[p & 3];
	const int n = int(d.size());
	const uint16_t *dp = d.data();
#pragma GCC unroll 8
	for (int i = 0; i < n; i++) nib[i] = scratch[dp[i]];
	return n;
}

}  // namespace hdz
