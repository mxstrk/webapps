// SPDX-License-Identifier: MPL-2.0
#ifndef HDZ_MICRO_H
#define HDZ_MICRO_H
#include <stdint.h>
void hdz_eq(const uint32_t *y, const uint32_t *g, uint32_t *z, int nlines);
void hdz_interp(const uint32_t *gp, const uint32_t *gc, const uint32_t *gn, const float *w, uint32_t *g);
void hdz_cpcorr(const uint32_t *x0, uint32_t *p, uint32_t *m, const float *w1);
// hand assembly (hdz_qam16_au.sx): 16QAM hard decisions of 1024 cells (32 lines of z), H sign capture.
// Per 64 cells (2 lines L0, L1) 8 words: w0,w1 = sign(Re), sign(Im) of L0 (bit 2c = b0, 2c+1 = b1 of cell c),
// w2,w3 = same for L1, w4,w5 = |Re| > T, |Im| > T of L0 (b2, b3), w6,w7 = same for L1. t2 = T in both halves (SM16).
void hdz_qam16_sx(const uint32_t *z, uint32_t *bits, uint32_t t2);
#endif
