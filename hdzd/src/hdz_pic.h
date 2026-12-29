// SPDX-License-Identifier: MPL-2.0
// hdzd: HDZ-B picture codec, mode B720 (SPEC.md §6). Fixed-size intra DCT units, no entropy coding.
//
// Frame 960x720 Y'CbCr 4:2:0 (full range, BT.601). Unit = 16x8 pixels, raster order, 60 across x 90 down.
// Per unit: Y-left 8x8 (88 bit), Y-right 8x8 (88 bit), Cb 8x4 (36 bit), Cr 8x4 (36 bit) = 248 bit = 62 cells.
// Block: orthonormal DCT-II of (pixel - 128), zigzag, per-position width b[k] / step q[k] from
// hdz_pic_tables.h, two's complement, clamped. Coefficient by coefficient in zigzag order, MSB first.
//
// Stream bit i -> cell i/4, as cell bit b_(i mod 4); in a nibble, b0 is bit 3 (MSB) and b3 is bit 0.
// The nibbles here are the UNSCRAMBLED stream; the PRBS-15 XOR of SPEC §5.3 is the modem's job.
#pragma once

#include <cstdint>
#include <vector>

namespace hdz {

constexpr int PIC_W = 960, PIC_H = 720;
constexpr int UNITS_X = 60, UNITS_Y = 90, UNITS = UNITS_X * UNITS_Y;   // 5400
constexpr int CELLS_PER_UNIT = 62;                                    // 22 + 22 + 9 + 9
constexpr int PIC_CELLS = UNITS * CELLS_PER_UNIT;                     // 334 800

struct hdz_frame {
	int w = PIC_W, h = PIC_H;
	std::vector<uint8_t> y;        // w*h
	std::vector<uint8_t> cb, cr;   // (w/2)*(h/2)
	void alloc(uint8_t fill = 128) {
		y.assign(size_t(w) * h, fill);
		cb.assign(size_t(w / 2) * (h / 2), fill);
		cr.assign(size_t(w / 2) * (h / 2), fill);
	}
	bool valid() const {
		return w == PIC_W && h == PIC_H && y.size() == size_t(w) * h && cb.size() == size_t(w / 2) * (h / 2) &&
		       cr.size() == cb.size();
	}
};

// Encode one 960x720 frame into exactly PIC_CELLS nibbles (values 0..15). `in` must be valid().
void hdz_pic_encode(const hdz_frame& in, std::vector<uint8_t>& nibbles);

// Decode PIC_CELLS nibbles (only the low 4 bits of each byte are used).
// unit_bad: nullptr, or UNITS flags (raster order); a non-zero flag marks a unit as damaged.
// Concealment of a flagged unit: `out` doubles as the previous picture. If `out` is valid() on entry, a flagged
// unit keeps the pixels it already has there (= the previous decoded frame, when the caller decodes into the same
// object every frame). Otherwise `out` is (re)allocated and a flagged unit is mid-grey (128).
// Unflagged units are always decoded, whatever their bits.
void hdz_pic_decode(const uint8_t* nibbles, const uint8_t* unit_bad, hdz_frame& out);

// Table version compiled in (hdz_pic_tables.h).
int hdz_pic_table_version();

// Conversions used by the test card and the tools (BT.601 full range, 4:2:0 by 2x2 averaging).
void hdz_rgb_to_frame(const uint8_t* rgb /*w*h*3*/, int w, int h, hdz_frame& out);
void hdz_frame_to_rgb(const hdz_frame& f, std::vector<uint8_t>& rgb);

} // namespace hdz
