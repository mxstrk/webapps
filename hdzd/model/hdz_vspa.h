// SPDX-License-Identifier: MPL-2.0 AND BSD-3-Clause
// hdzd/model: VSPA arithmetic, bit-exact ports of the vendor behavioural models that the ISS gates use.
//
// Sources of the behaviour (BSD-3-Clause Python models, re-implemented here, no code copied verbatim):
//   NXP vspa_model (BSD-3-Clause) fft.py      r_dif_fft_sc128, r_nco
//   la931x_vspa_common vspa-lib/common/python/vspa/arith.py   r_smad (two truncating float32 steps), r_half (Q15)
//   la931x_vspa_common vspa-lib/mixer/python/model.py         r_mixer
//   NXP vspa_model (BSD-3-Clause) filter.py   r_decimator_2x
// model/check_prims.py compares every primitive here with those Python models (make modelcheck).
//
// Number formats. A Q15 ("half_fixed") value is held as a float that is an exact multiple of 2^-15 in [-1, 1),
// with the sign of zero kept (SM16 words distinguish -0). AU "single" values are float32 produced by tz().
//
// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
#pragma once

#include <complex>
#include <cstdint>
#include <vector>

namespace hdz {
namespace vspa {

using cq = std::complex<float>;            // Q15 complex (or AU single complex)

// float64 -> float32, truncated toward zero, subnormals flushed to signed zero (arith._f64_to_f32_trunc)
float tz(double x);
// Q15 truncation (arith.r_half): |x| clamped to 1, truncated to k/32768, k <= 32767, sign kept (incl. -0)
float q15(double x);
cq q15(cq x);                               // complex r_half (incl. numpy's signed-zero quirk, see .cpp)
// complex multiply-add A*B + C with the AU's two truncating float32 steps (arith.r_smad, complex branch)
cq smad(cq a, cq b, cq c);
// real-weight variant: w*B + C (the rmad/rmac broadcast form)
cq rmad(float w, cq b, cq c);

// IIR update h + a (v - h) as r_smad(a, v - h, h): v - h exact (double), product and sum truncated
cq iir(float a, cq v, cq h);
// hardware reciprocal, lo mode (rcp.py r_rcp: M 7, Q 18, Qout 20); x >= 0 here
double rcp(double x);
// csp_chf_rcpv_asm (r_csp_chf_rcpv): half_fixed in, single out: conj(x) * r_rcp(Re r_smad(conj x, x, 0))
cq rcpv(cq x);

// atan2_x64_csp_hf_asm (atan/python/model.py r_atan2, inp single, 4 coefficients, out half_fixed):
// atan2(im, re)/pi as a Q15 integer in [-32767, 32767]
int atan2_q15(cq z);

// SM16 word <-> Q15 complex (low half = I, sign-magnitude, -0 kept)
uint32_t word(cq x);
cq unword(uint32_t w);
inline int16_t q15_int(float v) { return int16_t(v * 32768.f); }   // two's complement view (loses -0)

// NCO (r_nco): exp(-j 2 pi (delta_q (phase_count + k)) / 2^32) with the hardware 8-octant LUT (M 8, Q 17),
// for k = 0..L-1. delta_q = the 32-bit phase increment.
void nco(uint32_t delta_q, uint32_t phase_count, int L, cq *out);

// mixerc_asm (r_mixer): y[k] = Q15( x[k] * exp(-j 2 pi F (PhaseIn + k) / 2^32) )
void mixer(const cq *x, cq *y, int L, uint32_t phase_in, int32_t freq_in);

// 1024-point DIF FFT, scaling 1/2 in stages 1..7 (gain 1/128), r_dif_fft_sc128. Output in BIT-REVERSED order
// (as the kernel stores it, no bit reversal): out[pos] = bin bitrev10(pos).
void fft_sc128_br(const cq *x, cq *out_br);
int bitrev10(int i);
int bitrev7(int i);

// decimator_2x_x32hf (r_decimator_2x, half_fixed in, single taps, half_fixed out), streaming. Output m uses
// the inputs 2m-31 .. 2m (newest = 2m, absolute input indices) with the taps reversed; the first call starts
// with a zero history of 31 samples.
class Decim2 {
public:
	explicit Decim2(const std::vector<float> &taps);   // 32 taps in the order of gen_resampler / hb54_taps()
	void process(const cq *in, size_t n, std::vector<cq> &out);   // n even; appends n/2
	void set_taps(const std::vector<float> &taps);      // keeps the history (AGC gain change)
private:
	std::vector<float> f_;          // r_single(taps)[::-1]
	std::vector<cq> hist_;          // 31 input samples
};

// eq kernel (a): z = Q15(y * g)  (cmad, half_fixed in/out)          [ISS: <= 1 LSB]
inline cq eq(cq y, cq g) { return q15(smad(y, g, cq(0.f, 0.f))); }
// interp kernel (c): g = Q15(wb * B + (wa * A))  (rmad then rmac)     [ISS: <= 1 LSB]
inline cq interp(float wa, cq a, float wb, cq b) { return q15(rmad(wb, b, rmad(wa, a, cq(0.f, 0.f)))); }

// 16QAM decision kernel (b): the 4 sign bits of one equalised cell. b0/b1 = sign bit of z (so -0 -> 1),
// b2/b3 = |z| > T (exact for Q15 integers). T in Q15.
inline uint8_t decide_nib(cq z, float T) {
	return uint8_t(std::signbit(z.real()) << 3 | std::signbit(z.imag()) << 2 | (std::fabs(z.real()) > T) << 1 |
	               (std::fabs(z.imag()) > T));
}
// Pack the decisions of 1024 bins (bit-reversed order) into the 512-byte H layout (see vspa/image/include/hdz_rec.h):
// per 2 lines (64 bins) 8 words: op1 L0 (b0/b1 lanes 0..63), op1 L1, op2 L0 (b2/b3), op2 L1; lane n -> bit n%32
// of word n/32; lane 2c = I of cell c, 2c+1 = Q.
void pack_record(const uint8_t *nib_br, uint32_t *words128);
// inverse (host side): nibble of bitrev position pos
uint8_t record_nib(const uint32_t *words128, int pos);

}  // namespace vspa
}  // namespace hdz
