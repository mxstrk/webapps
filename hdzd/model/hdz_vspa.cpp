// SPDX-License-Identifier: MPL-2.0 AND BSD-3-Clause
// hdzd/model: VSPA arithmetic, bit-exact ports of the vendor behavioural models (see hdz_vspa.h).
// Every operation is done in double in the same order as the numpy model, so IEEE signed zeros come out the same;
// the -0 handling is part of the gate (the ISS comparison is on raw SM16 words).
//
// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
#include "hdz_vspa.h"

#include <array>
#include <cmath>
#include <cstring>

namespace hdz {
namespace vspa {

// ---------------------------------------------------------------------------------------------------------------
float tz(double x) {
	float f = float(x);                                   // round to nearest
	if (std::fabs(double(f)) > std::fabs(x)) {            // rounded away from zero: step one ulp back
		uint32_t u;
		std::memcpy(&u, &f, 4);
		u -= 1;
		std::memcpy(&f, &u, 4);
	}
	const float a = std::fabs(f);
	if (a > 0.f && a < 1.17549435e-38f) f = std::signbit(f) ? -0.f : 0.f;
	return f;
}

float q15(double x) {
	const bool neg = std::signbit(x);
	double a = std::isnan(x) ? 1.0 : std::min(std::fabs(x), 1.0);
	const double s = a * 32768.0;
	int64_t k = int64_t(std::floor(s));
	if (s < 0.5) k = 0;
	if (k > 0x7fff) k = 0x7fff;
	const double r = double(k) / 32768.0;
	return float(neg ? -r : r);
}

// numpy `re + 1j * im` (how r_smad and r_half build their complex result): 1j*im = (0*im - 0) + (0 + im)j, then
// re is promoted to re + 0j. Net effect on signed zeros: im = -0 becomes +0; re = -0 stays -0 only if im < 0 or -0.
static inline void npc(double &re, double &im) {
	const double r1 = 0.0 * im - 0.0, i1 = 0.0 + im;
	re = re + r1;
	im = 0.0 + i1;
}

// arith.r_smad, complex branch: re = tz(cr + tz(tz(ar*br) + tz(-ai*bi))), im = tz(ci + tz(tz(ar*bi) + tz(ai*br)))
static inline void smad_d(double ar, double ai, double br, double bi, double cr, double ci, float &re, float &im) {
	const double t1r = tz(ar * br), t2r = tz((-ai) * bi), t3r = tz(t1r + t2r);
	double r = tz(cr + t3r);
	const double t1i = tz(ar * bi), t2i = tz(ai * br), t3i = tz(t1i + t2i);
	double i = tz(ci + t3i);
	npc(r, i);
	re = float(r), im = float(i);
}
// r_half of a complex value (component-wise Q15 truncation, then the numpy complex build)
static inline cq q15c(double re, double im) {
	double r = q15(re), i = q15(im);
	npc(r, i);
	return cq(float(r), float(i));
}

cq q15(cq x) { return q15c(x.real(), x.imag()); }

cq smad(cq a, cq b, cq c) {
	float re, im;
	smad_d(a.real(), a.imag(), b.real(), b.imag(), c.real(), c.imag(), re, im);
	return cq(re, im);
}

cq rmad(float w, cq b, cq c) {
	float re, im;
	smad_d(w, 0.0, b.real(), b.imag(), c.real(), c.imag(), re, im);
	return cq(re, im);
}

cq iir(float a, cq v, cq h) {
	float re, im;
	smad_d(a, 0.0, double(v.real()) - double(h.real()), double(v.imag()) - double(h.imag()), h.real(), h.imag(), re, im);
	return cq(re, im);
}

namespace {
struct RcpTab {
	int64_t y[128], m[128];
	RcpTab() {
		double x1[129], yi[129];
		for (int i = 0; i < 128; i++) x1[i] = 1.0 + i * std::ldexp(1.0, -7), yi[i] = 2.0 / x1[i];
		x1[128] = 2.0, yi[128] = 1.0;
		double yy[129];
		for (int i = 0; i < 128; i++) {
			const double mid = x1[i] + std::ldexp(1.0, -8);
			// np.interp(mid, x1 ++ [2], y_ideal ++ [1]): slope * (x - xp[j]) + fp[j]
			const double sl = (yi[i + 1] - yi[i]) / (x1[i + 1] - x1[i]);
			const double e = 2.0 / mid - (sl * (mid - x1[i]) + yi[i]);
			yy[i] = yi[i] + e / 2.0;
		}
		yy[128] = 1.0;
		for (int i = 0; i < 128; i++) {
			y[i] = int64_t(std::nearbyint((yy[i] - 1.0) * 262144.0));
			m[i] = int64_t(std::nearbyint((yy[i + 1] - yy[i]) * 262144.0));
		}
	}
};
}  // namespace

double rcp(double x) {
	static const RcpTab t;
	if (x == 0.0) return std::ldexp(1.0, 128);
	if (std::fabs(x) < 1.17549435e-38) return std::ldexp(1.0, 128);
	const bool neg = x < 0;
	int e;
	double man = std::frexp(std::fabs(x), &e) * 2.0;
	e -= 1;
	const double xr = std::floor((man - 1.0) * 524288.0) / 524288.0;   // 2^(Q+1)
	const int64_t idx = int64_t(std::floor(xr * 128.0));
	const int64_t frac = int64_t(std::floor(xr * 262144.0)) % 2048;      // 2^(Q-M)
	const double raw = double(t.y[idx] * 2048 + t.m[idx] * frac) / std::ldexp(1.0, 29);
	const double my = 1.0 + std::floor(raw * 1048576.0) / 1048576.0;
	double y = my * std::ldexp(1.0, -(e + 1));
	if (y > 3.4028234663852886e38) y = std::ldexp(1.0, 128);
	return neg ? -y : y;
}

cq rcpv(cq x) {
	float r, i;
	smad_d(x.real(), -double(x.imag()), x.real(), x.imag(), 0.0, 0.0, r, i);   // conj(x) * x
	const double inv = rcp(r);
	smad_d(x.real(), -double(x.imag()), inv, 0.0, 0.0, 0.0, r, i);
	return cq(r, i);
}

// real r_smad: tz(C + tz(A B))
static inline double rs(double a, double b, double c) { return tz(c + double(tz(a * b))); }

int atan2_q15(cq z) {
	static const uint32_t ch[4] = {0xBC54B5E1u, 0x3D422AF3u, 0xBDD21235u, 0x3EA2DCD7u};
	float cf_[4];
	std::memcpy(cf_, ch, 16);
	const double re = z.real(), im = z.imag();
	const double re_rcp = rcp(re), im_rcp = rcp(im);
	const double tan_v = rs(im, re_rcp, 0.0), tan_rcp = rs(re, im_rcp, 0.0);
	const double diff = rs(-std::fabs(tan_rcp), 1.0, 1.0);
	const double mask = diff >= 0.0 ? 1.0 : 0.0;
	double tp = rs(-tan_v, mask, tan_v);
	tp = rs(-tan_rcp, mask, tp);
	// r_atan, normalised coefficients
	const double x1 = tp, x2 = rs(x1, x1, 0.0);
	double v = rs(x2, cf_[0], cf_[1]);
	v = rs(v, x2, cf_[2]);
	v = rs(v, x2, cf_[3]);
	v = rs(v, x1, 0.0);
	const double sign_tan = tan_v < 0.0 ? -1.0 : 1.0;
	const double add_half = rs(sign_tan, mask, 0.0);
	const double mask_re = re < 0.0 ? 0.0 : 1.0;
	const double sign_im = std::signbit(im) ? -1.0 : 1.0;          // 1/(-0) = -inf -> -1
	const double add_full = rs(-mask_re, sign_im, sign_im);
	const double add_total = rs(add_half, 0.5, add_full);
	double ph = rs(v, 1.0, add_total);
	const double hmax = 1.0 - std::ldexp(1.0, -15);
	if (ph >= -1.0 && ph <= -hmax) ph = -hmax;
	if (ph >= hmax && ph <= 1.0) ph = hmax;
	return int(std::lround(double(q15(ph)) * 32768.0));
}

static inline uint32_t sm16(float v) {
	const uint32_t mag = uint32_t(std::fabs(v) * 32768.f);
	return (std::signbit(v) ? 0x8000u : 0u) | (mag & 0x7fffu);
}
static inline float unsm16(uint32_t h) {
	const float m = float(h & 0x7fff) / 32768.f;
	return (h & 0x8000) ? -m : m;
}
uint32_t word(cq x) { return sm16(x.real()) | sm16(x.imag()) << 16; }
cq unword(uint32_t w) { return cq(unsm16(w & 0xffff), unsm16(w >> 16)); }

// ---------------------------------------------------------------------------------------------------------------
// NCO, M = 8, Q = 17 (nco.py / mixer model.py r_nco)
namespace {
constexpr int NM = 8, NQ = 17;
struct NcoTab {
	std::array<int64_t, 257> yc, ys, mc, ms;
	NcoTab() {
		double cv[258], sv[258];
		for (int i = 0; i < 257; i++) {
			const double x1 = double(i) / 256.0;
			cv[i] = std::cos(M_PI * x1 / 4);
			sv[i] = std::sin(M_PI * x1 / 4);
			yc[i] = int64_t(std::nearbyint(cv[i] / std::ldexp(1.0, -NQ)));
			ys[i] = int64_t(std::nearbyint(sv[i] / std::ldexp(1.0, -NQ)));
		}
		cv[257] = sv[257] = std::sqrt(2.0) / 2.0;
		for (int i = 0; i < 257; i++) {
			mc[i] = int64_t(std::nearbyint((cv[i + 1] - cv[i]) / std::ldexp(1.0, -NQ)));
			ms[i] = int64_t(std::nearbyint((sv[i + 1] - sv[i]) / std::ldexp(1.0, -NQ)));
		}
	}
	double lut(const std::array<int64_t, 257> &y, const std::array<int64_t, 257> &m, int64_t ph) const {
		const int64_t idx = ph >> (NQ - NM), frac = ph & ((1 << (NQ - NM)) - 1);
		return double((int64_t(1) << (NQ - NM)) * y[idx] + m[idx] * frac) / double(int64_t(1) << (2 * NQ - NM));
	}
};
const NcoTab &ntab() {
	static const NcoTab t;
	return t;
}
// one NCO sample: returns I and Q of the model (y = I - jQ is formed by the caller)
inline void nco_iq(uint64_t del_phase, uint64_t delta_q, int k, double &I, double &Q) {
	const NcoTab &t = ntab();
	const double raw = double(del_phase) + double(delta_q) * double(k);
	const double x = std::fmod(raw / 4294967296.0, 1.0);
	const int64_t val = int64_t(std::nearbyint(x * double(1 << (NQ + 3))));
	const int o = int((val >> NQ) & 7);
	const int64_t pl = val & ((1 << NQ) - 1), pr = (int64_t(1) << NQ) - pl;
	const double cd = t.lut(t.yc, t.mc, pl), sd = t.lut(t.ys, t.ms, pl);
	const double cr = t.lut(t.yc, t.mc, pr), sr = t.lut(t.ys, t.ms, pr);
	switch (o) {
	case 0: I = cd; Q = sd; break;
	case 1: I = sr; Q = cr; break;
	case 2: I = -sd; Q = cd; break;
	case 3: I = -cr; Q = sr; break;
	case 4: I = -cd; Q = -sd; break;
	case 5: I = -sr; Q = -cr; break;
	case 6: I = sd; Q = -cd; break;
	default: I = cr; Q = -sr; break;
	}
}
// numpy: y = i_arr - 1j * q_arr  ->  1j*q = (0*q - 1*0) + (0*0 + 1*q)j ;  y = (I - re1) + (0 - im1)j
inline void nco_y(double I, double Q, double &yr, double &yi) {
	const double re1 = 0.0 * Q - 0.0, im1 = 0.0 + Q;
	yr = I - re1;
	yi = 0.0 - im1;
}
inline uint64_t del_phase(uint64_t dq, uint64_t pc) {
	const uint64_t dl = dq & 0xffff, dh = dq & 0xffff0000u, pl = pc & 0xffff, ph = pc & 0xffff0000u;
	return (dl * ph + dh * pl + dl * pl) & 0xffffffffu;
}
}  // namespace

void nco(uint32_t delta_q, uint32_t phase_count, int L, cq *out) {
	const uint64_t dp = del_phase(delta_q, phase_count);
	for (int k = 0; k < L; k++) {
		double I, Q, yr, yi;
		nco_iq(dp, delta_q, k, I, Q);
		nco_y(I, Q, yr, yi);
		out[k] = cq(float(yr), float(yi));
	}
}

void mixer(const cq *x, cq *y, int L, uint32_t phase_in, int32_t freq_in) {
	// tone = conj(r_nco(-F / 2^32, L, PhaseIn)); f mod 1 -> delta_q = floor(((-F/2^32) mod 1) * 2^32)
	double f = std::fmod(-double(freq_in) / 4294967296.0, 1.0);
	if (f < 0) f += 1.0;                                  // python float % 1.0
	const uint64_t dq = uint64_t(std::floor(f * 4294967296.0));
	const uint64_t dp = del_phase(dq, phase_in);
	for (int k = 0; k < L; k++) {
		double I, Q, yr, yi;
		nco_iq(dp, dq, k, I, Q);
		nco_y(I, Q, yr, yi);
		yi = -yi;                                         // conj
		float re, im;
		smad_d(x[k].real(), x[k].imag(), yr, yi, 0.0, 0.0, re, im);
		y[k] = q15c(re, im);
	}
}

// ---------------------------------------------------------------------------------------------------------------
int bitrev10(int i) {
	int r = 0;
	for (int b = 0; b < 10; b++) r |= ((i >> b) & 1) << (9 - b);
	return r;
}
int bitrev7(int i) {
	int r = 0;
	for (int b = 0; b < 7; b++) r |= ((i >> b) & 1) << (6 - b);
	return r;
}

namespace {
struct FftTw {
	// stage s (0..9): nsg = 512 >> s twiddles, r_nco(2^s / 1024, nsg, 0) as model doubles
	std::array<std::vector<double>, 10> re, im;
	FftTw() {
		for (int s = 0; s < 10; s++) {
			const int nsg = 512 >> s;
			const uint64_t dq = uint64_t(1) << (22 + s);       // floor((2^s/1024) * 2^32)
			re[s].resize(nsg);
			im[s].resize(nsg);
			for (int k = 0; k < nsg; k++) {
				double I, Q;
				nco_iq(0, dq, k, I, Q);
				nco_y(I, Q, re[s][k], im[s][k]);
			}
		}
	}
};
const FftTw &fftw() {
	static const FftTw t;
	return t;
}
}  // namespace

void fft_sc128_br(const cq *x, cq *out) {
	const FftTw &tw = fftw();
	double yr[1024], yi[1024];
	for (int i = 0; i < 1024; i++) yr[i] = x[i].real(), yi[i] = x[i].imag();
	int nsg = 512, ng = 1;
	for (int s = 0; s < 10; s++) {
		const double *wr = tw.re[s].data(), *wi = tw.im[s].data();
		for (int g = 0; g < ng; g++) {
			double *ar = yr + g * 2 * nsg, *ai = yi + g * 2 * nsg;
			double *br = ar + nsg, *bi = ai + nsg;
			for (int k = 0; k < nsg; k++) {
				const double t1r = ar[k], t1i = ai[k], t2r = br[k], t2i = bi[k];
				float inr, ini, o0r, o0i, o1r, o1i;
				smad_d(t1r, t1i, wr[k], wi[k], 0.0, 0.0, inr, ini);          // inner = T1*tw + 0
				smad_d(t2r, t2i, 1.0, 0.0, t1r, t1i, o0r, o0i);              // T2*1 + T1
				smad_d(-t2r, -t2i, wr[k], wi[k], inr, ini, o1r, o1i);         // -T2*tw + inner
				ar[k] = o0r, ai[k] = o0i, br[k] = o1r, bi[k] = o1i;
			}
		}
		if (s < 7) {
			// numpy complex / 2.0 (Smith, ratio 0): re = (a + b*0)/2, im = (b - a*0)/2
			for (int i = 0; i < 1024; i++) {
				const double a = yr[i], b = yi[i];
				const cq q = q15c((a + b * 0.0) / 2.0, (b - a * 0.0) / 2.0);
				yr[i] = q.real(), yi[i] = q.imag();
			}
		} else {
			for (int i = 0; i < 1024; i++) {
				const cq q = q15c(yr[i], yi[i]);
				yr[i] = q.real(), yi[i] = q.imag();
			}
		}
		nsg >>= 1;
		ng <<= 1;
	}
	for (int i = 0; i < 1024; i++) out[i] = cq(float(yr[i]), float(yi[i]));
}

// ---------------------------------------------------------------------------------------------------------------
Decim2::Decim2(const std::vector<float> &taps) : hist_(taps.size() - 1, cq(0.f, 0.f)) {
	f_.resize(taps.size());
	for (size_t i = 0; i < taps.size(); i++) f_[i] = float(taps[taps.size() - 1 - i]);   // r_single, reversed
}

void Decim2::set_taps(const std::vector<float> &taps) {
	for (size_t i = 0; i < taps.size(); i++) f_[i] = taps[taps.size() - 1 - i];
}

void Decim2::process(const cq *in, size_t n, std::vector<cq> &out) {
	const size_t H = hist_.size(), T = f_.size();
	std::vector<cq> p(H + n);
	std::copy(hist_.begin(), hist_.end(), p.begin());
	for (size_t i = 0; i < n; i++) p[H + i] = q15c(in[i].real(), in[i].imag());
	for (size_t m = 0; m < n / 2; m++) {
		// lanes 2m (I) and 2m+1 (Q): acc = Im(smad(h0 + j h1, s1, j acc)) = tz(acc + tz(tz(h0*x0) + tz(h1*x1)))
		double accI = 0.0, accQ = 0.0;
		for (size_t it = 0; it < T / 2; it++) {
			const double h0 = f_[2 * it], h1 = f_[2 * it + 1];
			const cq x0 = p[2 * m + 2 * it], x1 = p[2 * m + 2 * it + 1];
			float re, im;
			// lane 2m: s1 = x1.re + j x0.re ; lane 2m+1: s1 = x1.im + j x0.im ; C = j*acc = (0*acc - 0) + (0 + acc)j
			smad_d(h0, h1, x1.real(), x0.real(), 0.0 * accI - 0.0, 0.0 + accI, re, im);
			accI = im;
			smad_d(h0, h1, x1.imag(), x0.imag(), 0.0 * accQ - 0.0, 0.0 + accQ, re, im);
			accQ = im;
		}
		out.push_back(q15c(accI, accQ));
	}
	std::copy(p.end() - H, p.end(), hist_.begin());
}

// ---------------------------------------------------------------------------------------------------------------
void pack_record(const uint8_t *nib, uint32_t *w) {
	std::memset(w, 0, 512);
	for (int pos = 0; pos < 1024; pos++) {
		const int grp = pos >> 6, line = (pos >> 5) & 1, c = pos & 31;
		const uint8_t b = nib[pos];
		const int lI = 2 * c, lQ = 2 * c + 1;               // real lanes of the line
		uint32_t *op1 = w + grp * 8 + line * 2, *op2 = w + grp * 8 + 4 + line * 2;
		if (b & 8) op1[lI >> 5] |= 1u << (lI & 31);
		if (b & 4) op1[lQ >> 5] |= 1u << (lQ & 31);
		if (b & 2) op2[lI >> 5] |= 1u << (lI & 31);
		if (b & 1) op2[lQ >> 5] |= 1u << (lQ & 31);
	}
}

uint8_t record_nib(const uint32_t *w, int pos) {
	const int grp = pos >> 6, line = (pos >> 5) & 1, c = pos & 31;
	const int lI = 2 * c, lQ = 2 * c + 1;
	const uint32_t *op1 = w + grp * 8 + line * 2, *op2 = w + grp * 8 + 4 + line * 2;
	return uint8_t((op1[lI >> 5] >> (lI & 31) & 1) << 3 | (op1[lQ >> 5] >> (lQ & 31) & 1) << 2 |
	               (op2[lI >> 5] >> (lI & 31) & 1) << 1 | (op2[lQ >> 5] >> (lQ & 31) & 1));
}

}  // namespace vspa
}  // namespace hdz
