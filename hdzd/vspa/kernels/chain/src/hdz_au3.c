// SPDX-License-Identifier: MPL-2.0
// HDZ-B TRACK chain, model v3: the per-line AU operations of S3/S6 with the r_smad semantics of
// the model (each product truncated to float32, then the sum). C intrinsics; every kernel resets VRAincr first.
// Layouts: hfx = 32 complex SM16 per DMEM line; single = 16 complex float32 per line (32 words), "2 lines" = 32 complex.
// Complex single results are written with wr.hlinecplx (Vprec single: 16 complex per cmad, rV steps one register);
// wr.straight would leave every other word zero.
#include <stdint.h>
#include <vspa/intrinsics.h>
#include "vspa.h"
#include "vcpu.h"
#include "hdz_chain.h"

// out (32 complex single, 2 lines) = smad(a, b, 0), a and b hfx (1 line)
void hdz_hh2s(const uint32_t *a, const uint32_t *b, uint32_t *out)
{
    __set_VRAincr(0, 0, 0, 0, 0);
    __set_prec(half_fixed, half_fixed, half_fixed, single, single);
    __set_Smode(S0hlinecplx, S1hlinecplx, S2zeros);
    __set_VRAincr_rS0(_VRH);
    __set_VRAincr_rS1(_VRH);
    __set_VRAincr_rV(_VR);
    __ld_Rx_mem(0, a);
    __ld_Rx_mem(1, b);
    __set_VRAptr_rS0(_VR0);
    __set_VRAptr_rS1(_VR1);
    __set_VRAptr_rV(_VR2);
    __rd_S0(); __rd_S1(); __rd_S2(); __cmad(); __wr(hlinecplx);
    __rd_S0(); __rd_S1(); __rd_S2(); __cmad(); __wr(hlinecplx);
    __set_VRAptr_rSt(2); __st_vec(out);
    __set_VRAptr_rSt(3); __st_vec(out + 32);
}

// out (single, 2 lines) = smad(h, s, 0): h hfx (1 line), s single (2 lines); setup of NXP chp_chf_csp_vmult
void hdz_sh2s(const uint32_t *s, const uint32_t *h, uint32_t *out)
{
    __set_VRAincr(0, 0, 0, 0, 0);
    __set_prec(half_fixed, single, half_fixed, single, single);
    __set_Smode(S0hlinecplx, S1hlinecplx, S2zeros);
    __set_VRAincr_rS0(_VRH);
    __set_VRAincr_rS1(_VR);
    __set_VRAincr_rV(_VR);
    __ld_Rx_mem(0, h);
    __ld_Rx_mem(2, s);
    __ld_Rx_mem(3, s + 32);
    __set_VRAptr_rS0(_VR0);
    __set_VRAptr_rS1(_VR2);
    __set_VRAptr_rV(_VR4);
    __rd_S0(); __rd_S1(); __rd_S2(); __cmad(); __wr(hlinecplx);
    __rd_S0(); __rd_S1(); __rd_S2(); __cmad(); __wr(hlinecplx);
    __set_VRAptr_rSt(4); __st_vec(out);
    __set_VRAptr_rSt(5); __st_vec(out + 32);
}

// out = smad(a, conj(b), 0), all single (2 lines)
void hdz_ssc2s(const uint32_t *a, const uint32_t *b, uint32_t *out)
{
    __set_VRAincr(0, 0, 0, 0, 0);
    __set_prec(single, single, single, single, single);
    __set_Smode(S0conj, S0hlinecplx, S1hlinecplx, S2zeros);
    __set_VRAincr_rS0(_VR);
    __set_VRAincr_rS1(_VR);
    __set_VRAincr_rV(_VR);
    __ld_Rx_mem(0, b);
    __ld_Rx_mem(1, b + 32);
    __ld_Rx_mem(2, a);
    __ld_Rx_mem(3, a + 32);
    __set_VRAptr_rS0(_VR0);
    __set_VRAptr_rS1(_VR2);
    __set_VRAptr_rV(_VR4);
    __rd_S0(); __rd_S1(); __rd_S2(); __cmad(); __wr(hlinecplx);
    __rd_S0(); __rd_S1(); __rd_S2(); __cmad(); __wr(hlinecplx);
    __set_VRAptr_rSt(4); __st_vec(out);
    __set_VRAptr_rSt(5); __st_vec(out + 32);
}

// out = w .* x on 64 real single lanes (2 lines): rmad (w, x, 0) per lane
void hdz_rmul(const uint32_t *w, const uint32_t *x, uint32_t *out)
{
    __set_VRAincr(0, 0, 0, 0, 0);
    __set_prec(single, single, single, single, single);
    __set_Smode(S0straight, S1straight, S2zeros);
    __ld_Rx_mem(0, w);
    __ld_Rx_mem(1, w + 32);
    __ld_Rx_mem(2, x);
    __ld_Rx_mem(3, x + 32);
    __set_VRAptr_rS0(_VR0); __set_VRAptr_rS1(_VR2); __set_VRAptr_rV(_VR4);
    __rd_S0(); __rd_S1(); __rd_S2(); __rmad(); __wr(straight);
    __set_VRAptr_rS0(_VR1); __set_VRAptr_rS1(_VR3); __set_VRAptr_rV(_VR5);
    __rd_S0(); __rd_S1(); __rd_S2(); __rmad(); __wr(straight);
    __set_VRAptr_rSt(4); __st_vec(out);
    __set_VRAptr_rSt(5); __st_vec(out + 32);
}

// st = iir(alpha, v, st) = tz(st + tz(alpha tz(v - st))) (model iir: r_smad(a, v - h, h), alpha a power of 2),
// 64 real single lanes (2 lines); ka: line with words 0 = -1.0f, 1 = alpha
void hdz_iir(uint32_t *st, const uint32_t *v, const float *ka)
{
    __set_VRAincr(0, 0, 0, 0, 0);
    __set_prec(single, single, single, single, single);
    __set_Smode(S0hword, S1straight, S2straight);
    __ld_Rx_mem(0, st);
    __ld_Rx_mem(1, st + 32);
    __ld_Rx_mem(2, v);
    __ld_Rx_mem(3, v + 32);
    __ld_Rx_mem(6, ka);
    // d = v + (-1) st
    __set_VRAptr_rS0(_VR6); __set_VRAptr_rS1(_VR0); __set_VRAptr_rS2(_VR2); __set_VRAptr_rV(_VR4);
    __rd_S0(); __rd_S1(); __rd_S2(); __rmad(); __wr(straight);
    __set_VRAptr_rS0(_VR6); __set_VRAptr_rS1(_VR1); __set_VRAptr_rS2(_VR3); __set_VRAptr_rV(_VR5);
    __rd_S0(); __rd_S1(); __rd_S2(); __rmad(); __wr(straight);
    // st = st + alpha d
    __set_VRAptr_rS0(_VR6 + 2); __set_VRAptr_rS1(_VR4); __set_VRAptr_rS2(_VR0); __set_VRAptr_rV(_VR2);
    __rd_S0(); __rd_S1(); __rd_S2(); __rmad(); __wr(straight);
    __set_VRAptr_rS0(_VR6 + 2); __set_VRAptr_rS1(_VR5); __set_VRAptr_rS2(_VR1); __set_VRAptr_rV(_VR3);
    __rd_S0(); __rd_S1(); __rd_S2(); __rmad(); __wr(straight);
    __set_VRAptr_rSt(2); __st_vec(st);
    __set_VRAptr_rSt(3); __st_vec(st + 32);
}

// out (hfx, 1 line) = q15(x), x single (2 lines): cmad with the broadcast complex single (1, 0) (ka words 2, 3)
void hdz_s2h(const uint32_t *x, uint32_t *out, const float *ka)
{
    __set_VRAincr(0, 0, 0, 0, 0);
    __set_prec(single, single, single, single, half_fixed);
    __set_Smode(S0word, S1hlinecplx, S2zeros);
    __set_VRAincr_rS1(_VR);
    __set_VRAincr_rV(_VRH);
    __ld_Rx_mem(2, x);
    __ld_Rx_mem(3, x + 32);
    __ld_Rx_mem(6, ka);
    __set_VRAptr_rS0(_VR6 + 4);
    __set_VRAptr_rS1(_VR2);
    __set_VRAptr_rV(_VR4);
    __rd_S0(); __rd_S1(); __rd_S2(); __cmad(); __wr(hlinecplx);
    __rd_S0(); __rd_S1(); __rd_S2(); __cmad(); __wr(hlinecplx);
    __set_VRAptr_rSt(4); __st_vec(out);
}

// Z = sum_i z_i, i = 0..23 ascending, each step Z = smad(z_i, 1, Z) (truncating): 24 accumulating cmac on the
// broadcast z_i (S0word) times (1, 0); out[0..1] = Z. ka words 2, 3 = (1.0f, 0.0f); one: line of (1, 0) single.
#define HDZ_CS(i) do { __set_VRAptr_rS0(4 * (i)); __rd_S0(); __rd_S1(); __cmac(); } while (0)
void hdz_csum24(const uint32_t *z, uint32_t *out, const uint32_t *one)
{
    __set_VRAincr(0, 0, 0, 0, 0);
    __set_prec(single, single, single, single, single);
    __set_Smode(S0word, S1hlinecplx, S2zeros);
    __ld_Rx_mem(0, z);
    __ld_Rx_mem(1, z + 32);
    __ld_Rx_mem(6, one);
    __set_VRAptr_rS1(_VR6);
    __set_VRAptr_rV(_VR4);
    __set_VRAptr_rS0(0); __rd_S0(); __rd_S1(); __rd_S2(); __cmad();
    HDZ_CS(1); HDZ_CS(2); HDZ_CS(3); HDZ_CS(4); HDZ_CS(5); HDZ_CS(6); HDZ_CS(7);
    HDZ_CS(8); HDZ_CS(9); HDZ_CS(10); HDZ_CS(11); HDZ_CS(12); HDZ_CS(13); HDZ_CS(14); HDZ_CS(15);
    HDZ_CS(16); HDZ_CS(17); HDZ_CS(18); HDZ_CS(19); HDZ_CS(20); HDZ_CS(21); HDZ_CS(22); HDZ_CS(23);
    __wr(hlinecplx);
    __set_VRAptr_rSt(4); __st_vec(out);
}

// out (32 real single lanes = 16 complex, 1 line) = w .* x: w single lanes (2 lines, 64-lane read; lanes 32.. unused),
// x half_fixed (1 line, read as 64 real lanes). Each lane tz(w x): exact for w = k/8 and Q15 x (interp weights).
void hdz_wmul(const uint32_t *w, const uint32_t *x, uint32_t *out)
{
    __set_VRAincr(0, 0, 0, 0, 0);
    __set_prec(single, half_fixed, half_fixed, single, single);
    __set_Smode(S0straight, S1straight, S2zeros);
    __ld_Rx_mem(0, w);
    __ld_Rx_mem(1, w + 32);
    __ld_Rx_mem(2, x);
    __set_VRAptr_rS0(_VR0); __set_VRAptr_rS1(_VR2); __set_VRAptr_rV(_VR4);
    __rd_S0(); __rd_S1(); __rd_S2(); __rmad(); __wr(straight);
    __set_VRAptr_rSt(4); __st_vec(out);
}

// out (single, 2 lines) = smad(c, s, 0) with c = word 4 of the half_fixed line cl broadcast (S0word): the comb
// pilots' c_4 (K = 8 m + 4) without a VCPU fill
void hdz_sh2s_c4(const uint32_t *s, const uint32_t *cl, uint32_t *out)
{
    __set_VRAincr(0, 0, 0, 0, 0);
    __set_prec(half_fixed, single, half_fixed, single, single);
    __set_Smode(S0word, S1hlinecplx, S2zeros);
    __set_VRAincr_rS1(_VR);
    __set_VRAincr_rV(_VR);
    __ld_Rx_mem(0, cl);
    __ld_Rx_mem(2, s);
    __ld_Rx_mem(3, s + 32);
    __set_VRAptr_rS0(_VR0 + 8);
    __set_VRAptr_rS1(_VR2);
    __set_VRAptr_rV(_VR4);
    __rd_S0(); __rd_S1(); __rd_S2(); __cmad(); __wr(hlinecplx);
    __rd_S0(); __rd_S1(); __rd_S2(); __cmad(); __wr(hlinecplx);
    __set_VRAptr_rSt(4); __st_vec(out);
    __set_VRAptr_rSt(5); __st_vec(out + 32);
}

// Constant lines of the chain, filled per call by the AU into scratch (VCPU DMEM): one = 2 lines of 32767 (hfx, mixer
// input), onel = (1.0f, 0) x 16, ka16 / ka4 = (-1, alpha, 1, 0) repeated (hdz_iir / hdz_s2h read words 0..3 only).
void hdz_consts(uint32_t *one, uint32_t *onel, uint32_t *ka16, uint32_t *ka4)
{
    __set_VRAincr(0, 0, 0, 0, 0);
    __set_VRAptr_rV(_VR0); __fill_w(0x00007FFFu);
    __set_VRAptr_rV(_VR1); __fill_d_rV_pair(0x3F800000u, 0u);
    __set_VRAptr_rV(_VR2); __fill_q_rV_double_pair(0xBF800000u, 0x3D800000u, 0x3F800000u, 0u);
    __set_VRAptr_rV(_VR3); __fill_q_rV_double_pair(0xBF800000u, 0x3E800000u, 0x3F800000u, 0u);
    __set_VRAptr_rSt(0); __st_vec(one);
    __st_vec(one + 32);
    __set_VRAptr_rSt(1); __st_vec(onel);
    __set_VRAptr_rSt(2); __st_vec(ka16);
    __set_VRAptr_rSt(3); __st_vec(ka4);
}

// d = s, 2 lines (64 words), through the AU (the VCPU word loop costs ~350 cycles)
void hdz_copy2(uint32_t *d, const uint32_t *s)
{
    __ld_Rx_mem(0, s);
    __ld_Rx_mem(1, s + 32);
    __set_VRAptr_rSt(0); __st_vec(d);
    __set_VRAptr_rSt(1); __st_vec(d + 32);
}
