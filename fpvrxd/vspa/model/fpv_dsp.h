/* SPDX-License-Identifier: MPL-2.0 */
/* Host model of the AU stages 1-4 of the fpvrxd VSPA chain (vspa/SPEC.md): truncating float32
 * arithmetic of the VSPA AU, SM16 at every seam. One call = one 512-sample input segment. */
#ifndef FPV_DSP_H
#define FPV_DSP_H

#include <stdint.h>

#define FPV_SEG_IN 512
#define FPV_SEG_DEC 128
#define FPV_SEG_VID 64

typedef struct {
	double hrev_dec[32], hrev_vid[32];
	double h1i[31], h1q[31], h2i[31], h2q[31];   /* decimator histories (stage 1, stage 2) per lane */
	int32_t dc_i, dc_q;                          /* Q15 * 2^8 */
	int dc_init;
	int32_t d_i, d_q;                            /* correction applied to the current segment */
	double pr, pi;                               /* last DC-corrected sample (Q15 value) */
	double vh[31];                               /* video FIR history (discriminator samples) */
	/* taps of the per-stage outputs of the last segment (for the ISS vector generator) */
	uint32_t dec_out[FPV_SEG_DEC], dc_out[FPV_SEG_DEC];
	uint16_t disc_out[FPV_SEG_DEC], vid_out[FPV_SEG_VID];
} fpv_dsp;

void fpv_dsp_init(fpv_dsp *s);
/* in: 512 SM16 complex words (low half I, high half Q). out: 64 SM16 video words. */
void fpv_dsp_segment(fpv_dsp *s, const uint32_t *in, uint16_t *out);

/* primitives (exported for tests) */
double fpv_tr32(double x);                 /* to float32, toward zero, subnormals -> +-0 */
uint16_t fpv_q15t(double x);               /* float -> SM16, truncating, sign of zero kept */
double fpv_sm16(uint16_t w);               /* SM16 -> value (-0 kept) */
uint16_t fpv_atan2_hf(double re, double im);   /* vendor r_atan2(single in, half_fixed out, 4 coeff, norm) */

#endif
