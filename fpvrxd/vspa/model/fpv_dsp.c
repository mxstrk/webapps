/* SPDX-License-Identifier: MPL-2.0 AND BSD-3-Clause */
/* Host model of the AU stages (see fpv_dsp.h, vspa/SPEC.md). Ports of the NXP vspa-lib Python
 * models (BSD-3-Clause): vspa.arith (_f64_to_f32_trunc, _q15_truncate, r_smad), atan r_rcp/r_atan/
 * r_atan2, and the decimator lane formula of the vendor decimator. Every operation
 * is evaluated in double and truncated to float32 in the same order as the Python models. */
#include "fpv_dsp.h"
#include "../common/fpv_taps.h"

#include <float.h>
#include <math.h>
#include <string.h>

double fpv_tr32(double x)
{
	float f;
	if (isnan(x)) return x;
	f = (float)x;
	if (fabs((double)f) > fabs(x)) f = nextafterf(f, 0.0f);
	if (f != 0.0f && fabsf(f) < FLT_MIN) f = signbit(f) ? -0.0f : 0.0f;
	return (double)f;
}

static double sm(double a, double b, double c) { return fpv_tr32(c + fpv_tr32(a * b)); }

uint16_t fpv_q15t(double x)
{
	int neg = signbit(x) ? 1 : 0;
	double ax = isnan(x) ? 1.0 : fmin(fabs(x), 1.0), sc = ax * 32768.0;
	long iv = (long)floor(sc);
	if (sc < 0.5) iv = 0;
	if (iv > 0x7FFF) iv = 0x7FFF;
	return (uint16_t)(iv | (neg << 15));
}

double fpv_sm16(uint16_t w)
{
	double v = (double)(w & 0x7FFF) / 32768.0;
	return (w & 0x8000) ? -v : v;
}

/* ---- reciprocal (vspa-lib atan/python/model.py r_rcp: M=7, Q=18, Qout=20) ---- */
static long long rcp_y[128], rcp_m[128];
static int rcp_ready;

static void rcp_init(void)
{
	double y[129];
	int k;
	for (k = 0; k < 128; k++) {
		double x1 = 1.0 + k / 128.0, mid = x1 + 1.0 / 256.0;
		double ya = 2.0 / x1, yb = k < 127 ? 2.0 / (x1 + 1.0 / 128.0) : 1.0;
		double e = 2.0 / mid - 0.5 * (ya + yb);
		y[k] = ya + e / 2.0;
	}
	y[128] = 1.0;
	for (k = 0; k < 128; k++) {
		rcp_y[k] = (long long)nearbyint((y[k] - 1.0) * 262144.0);
		rcp_m[k] = (long long)nearbyint((y[k + 1] - y[k]) * 262144.0);
	}
	rcp_ready = 1;
}

static double rcp(double x)
{
	const double sp_max = FLT_MAX, sp_min = FLT_MIN;
	double ax, man, xr, may_raw, may, yv;
	int ex;
	long long idx, frac;
	if (!rcp_ready) rcp_init();
	if (isnan(x)) return 0.0;
	if (x == 0.0) return 0x1p128;
	if (fabs(x) > 1.0 / sp_min) return 0.0;
	if (fabs(x) < sp_min) return x < 0 ? -0x1p128 : 0x1p128;
	ax = fabs(x);
	man = frexp(ax, &ex) * 2.0;
	ex -= 1;
	xr = floor((man - 1.0) * 524288.0) / 524288.0;
	idx = (long long)floor(xr * 128.0);
	frac = ((long long)floor(xr * 262144.0)) % 2048;
	may_raw = ((double)rcp_y[idx] * 2048.0 + (double)rcp_m[idx] * (double)frac) / 536870912.0;
	may = 1.0 + floor(may_raw * 1048576.0) / 1048576.0;
	yv = may * ldexp(1.0, -(ex + 1));
	if (yv > sp_max) yv = 0x1p128;
	return x < 0 ? -yv : yv;
}

static double f32hex(uint32_t w) { float f; memcpy(&f, &w, 4); return (double)f; }

uint16_t fpv_atan2_hf(double re, double im)
{
	static const uint32_t C[4] = {0xBC54B5E1u, 0x3D422AF3u, 0xBDD21235u, 0x3EA2DCD7u};
	const double hmax = 1.0 - 1.0 / 32768.0;
	double re_rcp = rcp(re), im_rcp = rcp(im);
	double tan_v = sm(im, re_rcp, 0.0), tan_rcp = sm(re, im_rcp, 0.0);
	double diff = sm(-fabs(tan_rcp), 1.0, 1.0);
	double mask = diff >= 0.0 ? 1.0 : 0.0;
	double tp = sm(-tan_v, mask, tan_v), x2, v, atan_p, add_half, add_full, add_total, ph;
	double mask_re = re < 0.0 ? 0.0 : 1.0, sign_im = signbit(im) ? -1.0 : 1.0;
	tp = sm(-tan_rcp, mask, tp);
	x2 = sm(tp, tp, 0.0);
	v = sm(x2, f32hex(C[0]), f32hex(C[1]));
	v = sm(v, x2, f32hex(C[2]));
	v = sm(v, x2, f32hex(C[3]));
	atan_p = sm(v, tp, 0.0);
	add_half = sm(tan_v < 0.0 ? -1.0 : 1.0, mask, 0.0);
	add_full = sm(-mask_re, sign_im, sign_im);
	add_total = sm(add_half, 0.5, add_full);
	ph = sm(atan_p, 1.0, add_total);
	if (ph >= -1.0 && ph <= -hmax) ph = -hmax;
	if (ph >= hmax && ph <= 1.0) ph = hmax;
	return fpv_q15t(ph);
}

/* ---- one /2 stage on one real lane (rxpath_lib._lane_2x) ---- */
static void lane_2x(const double *x, int n, double *hist, const double *hrev, double *out)
{
	double xp[31 + FPV_SEG_IN];
	int m, i;
	memcpy(xp, hist, 31 * sizeof(double));
	memcpy(xp + 31, x, (size_t)n * sizeof(double));
	for (m = 0; m < n / 2; m++) {
		double acc = 0.0;
		for (i = 0; i < 16; i++) {
			double t1 = fpv_tr32(hrev[2 * i] * xp[2 * m + 2 * i]);
			double t2 = fpv_tr32(hrev[2 * i + 1] * xp[2 * m + 2 * i + 1]);
			acc = fpv_tr32(acc + fpv_tr32(t1 + t2));
		}
		out[m] = fpv_sm16(fpv_q15t(acc));
	}
	memcpy(hist, xp + n, 31 * sizeof(double));
}

void fpv_dsp_init(fpv_dsp *s)
{
	static const uint32_t D[32] = {FPV_DEC_TAPS_U32}, V[32] = {FPV_VID_TAPS_U32};
	int k;
	memset(s, 0, sizeof(*s));
	for (k = 0; k < 32; k++) {
		s->hrev_dec[k] = f32hex(D[31 - k]);
		s->hrev_vid[k] = f32hex(V[31 - k]);
	}
}

static int32_t sm2i(uint16_t w) { return (w & 0x8000) ? -(int32_t)(w & 0x7FFF) : (int32_t)(w & 0x7FFF); }
static uint16_t i2sm(int32_t v) { return v < 0 ? (uint16_t)(0x8000 | (-v)) : (uint16_t)v; }

void fpv_dsp_segment(fpv_dsp *s, const uint32_t *in, uint16_t *out)
{
	double xi[FPV_SEG_IN], xq[FPV_SEG_IN], a[FPV_SEG_IN / 2], b[FPV_SEG_IN / 2], yi[FPV_SEG_DEC], yq[FPV_SEG_DEC];
	double d[FPV_SEG_DEC], vo[FPV_SEG_VID];
	int32_t si = 0, sq = 0;
	int k;
	/* 1. /4 decimation */
	for (k = 0; k < FPV_SEG_IN; k++) { xi[k] = fpv_sm16((uint16_t)in[k]); xq[k] = fpv_sm16((uint16_t)(in[k] >> 16)); }
	lane_2x(xi, FPV_SEG_IN, s->h1i, s->hrev_dec, a);
	lane_2x(a, FPV_SEG_IN / 2, s->h2i, s->hrev_dec, yi);
	lane_2x(xq, FPV_SEG_IN, s->h1q, s->hrev_dec, b);
	lane_2x(b, FPV_SEG_IN / 2, s->h2q, s->hrev_dec, yq);
	/* 2. DC block: subtract the state of the previous segment, then update from this segment's sums */
	for (k = 0; k < FPV_SEG_DEC; k++) {
		uint16_t wi = fpv_q15t(yi[k]), wq = fpv_q15t(yq[k]);
		int32_t ci, cq;
		s->dec_out[k] = (uint32_t)wi | ((uint32_t)wq << 16);
		si += sm2i(wi);
		sq += sm2i(wq);
		ci = sm2i(wi) - s->d_i;
		cq = sm2i(wq) - s->d_q;
		if (ci > 32767) ci = 32767;
		if (ci < -32767) ci = -32767;
		if (cq > 32767) cq = 32767;
		if (cq < -32767) cq = -32767;
		s->dc_out[k] = (uint32_t)i2sm(ci) | ((uint32_t)i2sm(cq) << 16);
	}
	/* first segment: its mean; segments 1..1023 (5.7 ms): fast loop (>> 6); then >> 14 (91 ms) */
	if (!s->dc_init) { s->dc_i = si * 2; s->dc_q = sq * 2; }
	else {
		int sh = s->dc_init < 1024 ? 6 : 14;
		s->dc_i += (si * 2 - s->dc_i) >> sh;
		s->dc_q += (sq * 2 - s->dc_q) >> sh;
	}
	if (s->dc_init < 1024) s->dc_init++;
	s->d_i = (s->dc_i + 128) >> 8;
	s->d_q = (s->dc_q + 128) >> 8;
	/* 3. discriminator: z = x' * conj(x'[n-1]) (one cmad), atan2 / pi -> SM16 */
	for (k = 0; k < FPV_SEG_DEC; k++) {
		double xr = fpv_sm16((uint16_t)s->dc_out[k]), xm = fpv_sm16((uint16_t)(s->dc_out[k] >> 16));
		double br = s->pr, bi = -s->pi;                    /* B = conj(p) */
		double zr = fpv_tr32(0.0 + fpv_tr32(fpv_tr32(xr * br) + fpv_tr32(-xm * bi)));
		double zi = fpv_tr32(0.0 + fpv_tr32(fpv_tr32(xr * bi) + fpv_tr32(xm * br)));
		s->disc_out[k] = fpv_atan2_hf(zr, zi);
		d[k] = fpv_sm16(s->disc_out[k]);
		s->pr = xr;
		s->pi = xm;
	}
	/* 4. video FIR /2 */
	lane_2x(d, FPV_SEG_DEC, s->vh, s->hrev_vid, vo);
	for (k = 0; k < FPV_SEG_VID; k++) out[k] = s->vid_out[k] = fpv_q15t(vo[k]);
}
