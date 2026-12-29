// SPDX-License-Identifier: MPL-2.0
// HDZ-B per-carrier micro-kernels on the AU (C intrinsics), ISS cost probes for the per-symbol chain.
// All buffers: SM16 complex words (low = I), 32 complex per DMEM line, vector aligned unless noted.
#include <stdint.h>
#include <vspa/intrinsics.h>
#include "vspa.h"
#include "vcpu.h"
#include "hdz_micro.h"

// (a) z = y .* g, nlines lines of 32 complex. cmad with S0/S1 hlinecplx (16 complex per op), half_fixed out.
void hdz_eq(const uint32_t *y, const uint32_t *g, uint32_t *z, int nlines)
{
    int k;
    __set_VRAincr(0, 0, 0, 0, 0);               // vendor kernels leave pointer increments set
    __set_prec(half_fixed, half_fixed, half_fixed, single, half_fixed);
    __set_Smode(S0hlinecplx, S1hlinecplx, S2zeros);
    __set_VRAincr_rS0(_VRH);
    __set_VRAincr_rS1(_VRH);
    __set_VRAincr_rV(_VRH);
    for (k = 0; k < nlines; k++) {
        __ld_Rx_mem(0, y + 32 * k);
        __ld_Rx_mem(1, g + 32 * k);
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

// (c) g[bitrev10 order, 1024] from the comb gains in bitrev7 order (gp = comb m-1, gc = comb m, gn = comb m+1;
// 128 complex each). Block j (bins with K mod 8 = bitrev3(j)) = w[2j] * A + w[2j+1] * B with
// A, B = (gp, gc) for r < 4 and (gc, gn) for r >= 4. w: 16 floats (single), one line.
// VRA pointers must be compile-time constants, so the 8 blocks are unrolled by a macro.
#define HDZ_IBLOCK(j, a, b)                                   \
    for (l = 0; l < 4; l++) {                                 \
        __ld_Rx_mem(0, (a) + 32 * l);                         \
        __ld_Rx_mem(1, (b) + 32 * l);                         \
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
void hdz_interp(const uint32_t *gp, const uint32_t *gc, const uint32_t *gn, const float *w, uint32_t *g)
{
    int l;
    __set_VRAincr(0, 0, 0, 0, 0);
    __set_prec(single, half_fixed, half_fixed, single, half_fixed);
    __set_Smode(S0hword, S1straight, S2zeros);
    __ld_Rx_mem(6, w);
    __set_VRAptr_rV(_VR2);
    __set_VRAptr_rSt(2);
    HDZ_IBLOCK(0, gp, gc)       /* r = 0 */
    HDZ_IBLOCK(1, gc, gn)       /* r = 4 (weights 1, 0) */
    HDZ_IBLOCK(2, gp, gc)       /* r = 2 */
    HDZ_IBLOCK(3, gc, gn)       /* r = 6 */
    HDZ_IBLOCK(4, gp, gc)       /* r = 1 */
    HDZ_IBLOCK(5, gc, gn)       /* r = 5 */
    HDZ_IBLOCK(6, gp, gc)       /* r = 3 */
    HDZ_IBLOCK(7, gc, gn)       /* r = 7 */
}

// (d) CP correlation for 32 lags: M[t] = (1/32) sum_{k=0..31} conj(x[t+k]) x[t+k+1024], t = 0..31,
// x = 63 + 1024 samples starting at x0 (any alignment, no wrap). p: 96-word scratch (vector aligned),
// m: 32 words out (SM16 complex). w1: one line whose word 0 = 1/32 (single).
void hdz_cpcorr(const uint32_t *x0, uint32_t *p, uint32_t *m, const float *w1)
{
    int k;
    const uint32_t *a = x0, *b = x0 + 1024, *q;
    // products P[n] = conj(x[n]) x[n+1024], n = 0..63, half_fixed (|P| < 1)
    __set_VRAincr(0, 0, 0, 0, 0);
    __set_prec(half_fixed, half_fixed, half_fixed, single, half_fixed);
    __set_Smode(S0conj, S0hlinecplx, S1hlinecplx, S2zeros);
    __set_VRAincr_rS0(_VRH);
    __set_VRAincr_rS1(_VRH);
    __set_VRAincr_rV(_VRH);
    for (k = 0; k < 2; k++) {
        __ld_Rx_mem_unaligned(0, a);
        __ld_Rx_mem_unaligned(1, b);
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
        __st_vec(p + 32 * k);
    }
    // sliding sum over 32: 32 lane-wise accumulations of the line starting at P[k]
    __set_VRAincr(0, 0, 0, 0, 0);
    __set_prec(single, half_fixed, half_fixed, single, half_fixed);
    __set_Smode(S0hword, S1straight, S2zeros);
    __ld_Rx_mem(6, w1);
    __set_VRAptr_rS0(_VR6);
    __set_VRAptr_rS1(_VR0);
    q = p;
    __ld_Rx_mem_unaligned(0, q);
    __rd_S0();
    __rd_S1();
    __rd_S2();
    __rmad();
    for (k = 1; k < 32; k++) {
        q = p + k;
        __ld_Rx_mem_unaligned(0, q);
        __rd_S1();
        __rmac();
    }
    __set_VRAptr_rV(_VR2);
    __wr(straight);
    __set_VRAptr_rSt(2);
    __st_vec(m);
}
