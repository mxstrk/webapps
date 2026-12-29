// SPDX-License-Identifier: MPL-2.0
// Stage 5, per-sample part on the AU (SPEC.md stage 5): 7-sample sums, four threshold masks and their
// popcount accumulators (acquisition) for one push of 64 video samples. See fpv_slice_au.sx for the arithmetic.
#pragma once
#include <stdint.h>

#include "fpv_slice_io.h"    // fpv_slice_io (common/): k = constants (k[0] = 2^-10, k[1] = 14*2^-10, k[2+q] = K_q),
                            // h[8q], h[8q+1] = lanes 0..31, 32..63 of threshold q, cnt[q] += popcount; must be vector aligned

// bit (q, n) of h = 1 iff 2*s7[n] < c2[q]; c2[q] must be odd (a half-integer threshold in S7 units).
void fpv_slice_init(fpv_slice_io *io);
void fpv_slice_thr(fpv_slice_io *io, const int32_t c2[4]);
// x: 64 new samples (SM16, aligned), ring_line: where they go (aligned), prev_line: the aligned line holding the 64
// samples before x (only its last 6 are read).
void fpv_slice_sx(const uint16_t *x, uint16_t *ring_line, const uint16_t *prev_line, fpv_slice_io *io);
