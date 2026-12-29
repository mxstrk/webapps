/* SPDX-License-Identifier: MPL-2.0 AND BSD-3-Clause */
/* Bit-exact host model of fpv_chroma_line (fpv_chroma.c): the same AU operations in the same order, with the
 * VSPA arithmetic of vspa-lib vspa/arith.py (r_smad): every product and every add is truncated to float32
 * toward zero (subnormals flush to a signed zero), every write to half_fixed truncates to Q15 (sign kept, so
 * a value in (-2^-15, 0] gives the word 0x8000), saturating at 0x7FFF. Doubles hold every float32 product
 * exactly, and they keep the IEEE sign of zero, which the words depend on. Host only. */
#include <math.h>
#include <stdint.h>
#include <string.h>
#include "fpv_chroma.h"
#include "fpv_chroma_tab.h"

/* round toward zero to float32 (vspa.arith._f64_to_f32_trunc) */
static double t32(double x)
{
	float f = (float)x;   /* nearest */
	if (fabs((double)f) > fabs(x)) {
		uint32_t u;
		memcpy(&u, &f, 4);
		u -= 1u;     /* one ulp toward zero (|f| > 0 here) */
		memcpy(&f, &u, 4);
	}
	if (f != 0.0f && fabsf(f) < 1.17549435e-38f) f = signbit(f) ? -0.0f : 0.0f;
	return (double)f;
}

static double hf(uint32_t w)
{
	double v = (double)(w & 0x7FFFu) / 32768.0;
	return (w & 0x8000u) ? -v : v;
}

static uint16_t q15t(double x)
{
	double a = fabs(x) * 32768.0;
	uint32_t m = a >= 32767.0 ? 0x7FFFu : (uint32_t)floor(a);
	return (uint16_t)(signbit(x) ? (m | 0x8000u) : m);
}

/* rmad / rmac on one lane: acc = t32(acc + t32(a * b)); the first op of a chain starts from S2 = +0 */
static double mac(double acc, double a, double b) { return t32(acc + t32(a * b)); }
/* cmad / cmac lane pair (vid kernel): acc + t32(t32(h0 x0) + t32(h1 x1)) */
static double mac2(double acc, double h0, double x0, double h1, double x1)
{
	return t32(acc + t32(t32(h0 * x0) + t32(h1 * x1)));
}

#define TAPLO(k) hf(FPV_CH_TAPS[k] & 0xFFFFu)
#define TAPHI(k) hf(FPV_CH_TAPS[k] >> 16)
#define ROT(k) hf(FPV_CH_ROT[k] & 0xFFFFu)

void fpv_chroma_ref(uint16_t *x, int32_t blank, uint16_t *out)
{
	int b, l, n, j, P, m, i, B;
	const uint32_t nb = blank > 0 ? (0x8000u | (uint32_t)blank) : (uint32_t)(-blank);   /* SM16 of -blank */
	const double s2 = hf(nb);
	/* 1. y = x * 1 + (-blank), in place, r in [64, 768) */
	for (b = 0; b < FPV_CH_NYL; b++)
		for (l = 0; l < 64; l++) {
			uint16_t *p = &x[FPV_CH_Y0 + 64 * b + l];
			*p = q15t(t32(s2 + t32(hf(*p) * 1.0)));
		}
	/* 2. luma(104 + n) = sum_j L[j] y[99 + n + j] */
	for (n = 0; n < FPV_CH_NL; n++) {
		double acc = 0.0;
		for (j = 0; j < 11; j++) acc = mac(acc, TAPLO(j), hf(x[FPV_CH_R0 - 5 + n + j]));
		out[FPV_CH_LUMA + n] = q15t(acc);
	}
	/* 3. a(r_q), r_q = 104 + 2q, q = 32 P + m: pairs over y[99 + 64 P + 2 m + 2 i + {0, 1}] */
	{
		static double ar[FPV_CH_NC], ai[FPV_CH_NC];
		for (P = 0; P < FPV_CH_NC / 32; P++)
			for (m = 0; m < 32; m++) {
				const int base = FPV_CH_R0 - 5 + 64 * P + 2 * m;
				double accr = 0.0, acci = 0.0;
				for (i = 0; i < 6; i++) {
					const double x0 = hf(x[base + 2 * i]), x1 = hf(x[base + 2 * i + 1]);
					accr = mac2(accr, TAPLO(12 + i), x0, TAPHI(12 + i), x1);
					acci = mac2(acci, TAPLO(18 + i), x0, TAPHI(18 + i), x1);
				}
				ar[32 * P + m] = hf(q15t(accr));
				ai[32 * P + m] = hf(q15t(acci));
			}
		/* 4. derotation by e^{-j dth r}, r = 104 + 2 (64 B + l), in two steps (one mode switch each):
		 *    4a  u = a e^{-j dth (104 + 2 l)}:  u1 = ar T2c + ai T2s, u2 = ai T2c + ar (-T2s)   (all blocks)
		 *    4b  z = u e^{-j dth 128 B}:        zr = Rc u1 + Rs u2,   zi = Rc u2 + (-Rs) u1     (all blocks) */
		static double u1[FPV_CH_NC], u2[FPV_CH_NC];
		for (B = 0; B < FPV_CH_NC / 64; B++)
			for (l = 0; l < 64; l++) {
				const int q = 64 * B + l;
				const double tc = hf(FPV_CH_T2[l]), ts = hf(FPV_CH_T2[64 + l]), tn = hf(FPV_CH_T2[128 + l]);
				u1[q] = hf(q15t(mac(mac(0.0, ar[q], tc), ai[q], ts)));
				u2[q] = hf(q15t(mac(mac(0.0, ai[q], tc), ar[q], tn)));
			}
		for (B = 0; B < FPV_CH_NC / 64; B++) {
			const double rc = ROT(4 * B), rs = ROT(4 * B + 1), mrs = ROT(4 * B + 2);
			for (l = 0; l < 64; l++) {
				const int q = 64 * B + l;
				out[FPV_CH_ZR + q] = q15t(mac(mac(0.0, rc, u1[q]), rs, u2[q]));
				out[FPV_CH_ZI + q] = q15t(mac(mac(0.0, rc, u2[q]), mrs, u1[q]));
			}
		}
	}
	/* 5. the burst window y(64 .. 127) */
	memcpy(&out[FPV_CH_YB], &x[64], 64 * sizeof(uint16_t));
}
