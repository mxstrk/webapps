// SPDX-License-Identifier: MPL-2.0
// hdzd: HDZ-B B720 allocation tables (SPEC.md §6.1). GENERATED - do not edit.
// Generator (in hdzd): build/pic_test --dump build/train && python3 tools/gen_alloc.py --data build/train --out src/hdz_pic_tables.h --version 1
// Training: 10 own synthetic frames x 4000 luma / 4000 chroma blocks, seed 20261219, min width 2, alpha 0.5. Model PSNR (mean over pictures) luma 34.59 dB, chroma 48.25 dB.
#pragma once

#include <cstdint>

namespace hdz {
namespace tables {

constexpr int VERSION = 1;
constexpr int LUMA_BITS = 88;
constexpr int CHROMA_BITS = 36;

// zigzag index k -> natural index v*8+u (u = column 0..7, v = row)
constexpr uint8_t ZZ_LUMA[64] = {0, 1, 8, 16, 9, 2, 3, 10, 17, 24, 32, 25, 18, 11, 4, 5, 12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13, 6, 7, 14, 21, 28, 35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51, 58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63};
constexpr uint8_t ZZ_CHROMA[32] = {0, 1, 8, 16, 9, 2, 3, 10, 17, 24, 25, 18, 11, 4, 5, 12, 19, 26, 27, 20, 13, 6, 7, 14, 21, 28, 29, 22, 15, 23, 30, 31};

// per zigzag position: width b[k] (two's complement; 0 = not sent) and step q[k]
constexpr uint8_t B_LUMA[64] = {8, 7, 7, 3, 3, 4, 4, 2, 2, 3, 2, 2, 2, 2, 3, 4, 2, 2, 0, 0, 2, 2, 2, 0, 0, 2, 2, 2, 4, 0, 0, 0, 0, 0, 0, 2, 0, 2, 0, 0, 0, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 2, 2, 0, 0, 0};
constexpr uint16_t Q_LUMA[64] = {8, 14, 12, 57, 58, 83, 94, 85, 50, 52, 93, 169, 81, 91, 111, 91, 83, 83, 0, 0, 96, 134, 185, 0, 0, 86, 144, 244, 108, 0, 0, 0, 0, 0, 0, 307, 0, 227, 0, 0, 0, 109, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 243, 216, 0, 0, 0};
constexpr uint8_t B_CHROMA[32] = {8, 7, 4, 2, 2, 3, 3, 0, 0, 0, 0, 0, 0, 2, 3, 0, 0, 0, 0, 0, 0, 0, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0};
constexpr uint16_t Q_CHROMA[32] = {6, 6, 20, 40, 32, 29, 28, 0, 0, 0, 0, 0, 0, 27, 26, 0, 0, 0, 0, 0, 0, 0, 32, 0, 0, 0, 0, 0, 0, 0, 0, 0};

} // namespace tables
} // namespace hdz
