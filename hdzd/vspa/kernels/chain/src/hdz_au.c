// SPDX-License-Identifier: MPL-2.0
// HDZ-B TRACK chain: small per-line AU kernels (C intrinsics). All hfx buffers: SM16 complex words (low = I),
// 32 complex per DMEM line, vector aligned. Every kernel resets VRAincr first (vendor kernels leave it set).
#include <stdint.h>
#include <vspa/intrinsics.h>
#include "vspa.h"
#include "vcpu.h"
#include "hdz_chain.h"

// z = conj(a) .* b (hfx)
void hdz_cmulc(const uint32_t *a, const uint32_t *b, uint32_t *z, int nlines)
{
    int k;
    __set_VRAincr(0, 0, 0, 0, 0);
    __set_prec(half_fixed, half_fixed, half_fixed, single, half_fixed);
    __set_Smode(S0conj, S0hlinecplx, S1hlinecplx, S2zeros);
    __set_VRAincr_rS0(_VRH);
    __set_VRAincr_rS1(_VRH);
    __set_VRAincr_rV(_VRH);
    for (k = 0; k < nlines; k++) {
        __ld_Rx_mem(0, a + 32 * k);
        __ld_Rx_mem(1, b + 32 * k);
        __set_VRAptr_rS0(_VR0);
        __set_VRAptr_rS1(_VR1);
        __set_VRAptr_rV(_VR2);
        __rd_S0();
        __rd_S1();
        __rd_S2();
        __cmad();
        __wr(hlinecplx);
        __rd_S0();
        __rd_S1();
        __rd_S2();
        __cmad();
        __wr(hlinecplx);
        __set_VRAptr_rSt(2);
        __st_vec(z + 32 * k);
    }
}

// out = w[0] A + w[1] B (hfx lines, real single weights = words 0 and 1 of the line w)
void hdz_axpby(const uint32_t *A, const uint32_t *B, const float *w, uint32_t *out, int nlines)
{
    int l;
    __set_VRAincr(0, 0, 0, 0, 0);
    __set_prec(single, half_fixed, half_fixed, single, half_fixed);
    __set_Smode(S0hword, S1straight, S2zeros);
    __ld_Rx_mem(6, w);
    __set_VRAptr_rV(_VR2);
    __set_VRAptr_rSt(2);
    for (l = 0; l < nlines; l++) {
        __ld_Rx_mem(0, A + 32 * l);
        __ld_Rx_mem(1, B + 32 * l);
        __set_VRAptr_rS0(_VR6);
        __set_VRAptr_rS1(_VR0);
        __rd_S0();
        __rd_S1();
        __rd_S2();
        __rmad();
        __set_VRAptr_rS0(_VR6 + 2);
        __set_VRAptr_rS1(_VR1);
        __rd_S0();
        __rd_S1();
        __rmac();
        __wr(straight);
        __st_vec(out + 32 * l);
    }
}

// x = w[0] x, single lines in place (w: line, word 0 = single weight)
void hdz_sscale(uint32_t *x, const float *w, int nlines)
{
    int l;
    __set_VRAincr(0, 0, 0, 0, 0);
    __set_prec(single, single, single, single, single);
    __set_Smode(S0hword, S1straight, S2zeros);
    __ld_Rx_mem(6, w);
    __set_VRAptr_rV(_VR2);
    __set_VRAptr_rSt(2);
    for (l = 0; l < nlines; l++) {
        __ld_Rx_mem(0, x + 32 * l);
        __set_VRAptr_rS0(_VR6);
        __set_VRAptr_rS1(_VR0);
        __rd_S0();
        __rd_S1();
        __rd_S2();
        __rmad();
        __wr(straight);
        __st_vec(x + 32 * l);
    }
}

// out (hfx) = t (hfx) .* hi (complex single, 2 lines per output line). Operand setup of NXP vspa-lib
// chp_chf_csp_vmult_asm.sx (S0 hfx hlinecplx step half a register, S1 single hlinecplx step one register).
void hdz_gcmul(const uint32_t *hi, const uint32_t *t, uint32_t *out, int nlines)
{
    int l;
    __set_VRAincr(0, 0, 0, 0, 0);
    __set_prec(half_fixed, single, half_fixed, single, half_fixed);
    __set_Smode(S0hlinecplx, S1hlinecplx, S2zeros);
    __set_VRAincr_rS0(_VRH);
    __set_VRAincr_rS1(_VR);
    __set_VRAincr_rV(_VRH);
    for (l = 0; l < nlines; l++) {
        __ld_Rx_mem(0, t + 32 * l);
        __ld_Rx_mem(2, hi + 64 * l);
        __ld_Rx_mem(3, hi + 64 * l + 32);
        __set_VRAptr_rS0(_VR0);
        __set_VRAptr_rS1(_VR2);
        __set_VRAptr_rV(_VR1);
        __rd_S0();
        __rd_S1();
        __rd_S2();
        __cmad();
        __wr(hlinecplx);
        __rd_S0();
        __rd_S1();
        __rd_S2();
        __cmad();
        __wr(hlinecplx);
        __set_VRAptr_rSt(1);
        __st_vec(out + 32 * l);
    }
}

// G (bitrev10 order, 1024) from the comb gains: block j (r = bitrev3(j)) = w[2j] A[l] + w[2j+1] B[l], l = 0..3,
// A/B = gp/gc (r < 4) or gc/gn (r >= 4) given as 4 line pointers each. VRA pointers must be constants: unrolled.
#define HDZ_TBLOCK(j, A, B)                                   \
    for (l = 0; l < 4; l++) {                                 \
        __ld_Rx_mem(0, (A)[l]);                               \
        __ld_Rx_mem(1, (B)[l]);                               \
        __set_VRAptr_rS0(_VR6 + 4 * (j));                     \
        __set_VRAptr_rS1(_VR0);                               \
        __rd_S0();                                            \
        __rd_S1();                                            \
        __rd_S2();                                            \
        __rmad();                                             \
        __set_VRAptr_rS0(_VR6 + 4 * (j) + 2);                 \
        __set_VRAptr_rS1(_VR1);                               \
        __rd_S0();                                            \
        __rd_S1();                                            \
        __rmac();                                             \
        __wr(straight);                                       \
        __st_vec(g + 128 * (j) + 32 * l);                     \
    }
void hdz_interp_t(const uint32_t *const *gp, const uint32_t *const *gc, const uint32_t *const *gn, const float *w,
                  uint32_t *g)
{
    int l;
    __set_VRAincr(0, 0, 0, 0, 0);
    __set_prec(single, half_fixed, half_fixed, single, half_fixed);
    __set_Smode(S0hword, S1straight, S2zeros);
    __ld_Rx_mem(6, w);
    __set_VRAptr_rV(_VR2);
    __set_VRAptr_rSt(2);
    HDZ_TBLOCK(0, gp, gc)       /* r = 0 */
    HDZ_TBLOCK(1, gc, gn)       /* r = 4 */
    HDZ_TBLOCK(2, gp, gc)       /* r = 2 */
    HDZ_TBLOCK(3, gc, gn)       /* r = 6 */
    HDZ_TBLOCK(4, gp, gc)       /* r = 1 */
    HDZ_TBLOCK(5, gc, gn)       /* r = 5 */
    HDZ_TBLOCK(6, gp, gc)       /* r = 3 */
    HDZ_TBLOCK(7, gc, gn)       /* r = 7 */
}

