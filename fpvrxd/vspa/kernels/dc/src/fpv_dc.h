// SPDX-License-Identifier: MPL-2.0
// Stage 2 (DC block, SPEC.md): per 128-sample segment, exact I/Q sums (vendor dot product on the AU)
// and x' = sat(x - d) with d from the state BEFORE this segment (AU rmad, half_fixed out).
#pragma once
#include <stdint.h>
typedef struct { int32_t ci, cq, init; int32_t di, dq; } fpv_dc_t;
void fpv_dc_init(fpv_dc_t *s);
// x: 128 SM16 complex words, vector aligned. y: 128 words, vector aligned (may not alias x).
void fpv_dc_seg(fpv_dc_t *s, const uint32_t *x, uint32_t *y);
