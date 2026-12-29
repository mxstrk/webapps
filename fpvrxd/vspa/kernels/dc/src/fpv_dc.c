// SPDX-License-Identifier: MPL-2.0
#include <stdint.h>
#include <vspa/intrinsics.h>
#include "vspa.h"
#include "vcpu.h"
#include "fpv_dc.h"

#define DSEG 128
void dot_prod_line_x32chf_csp_asm(cfixed16_t *inp1_p, cfixed16_t *inp2_p, void *dot_prod_p, uint32_t num_lines);

// 0.5 + 0j in every word: sum = 2 * dot(conj(HALF), x), exact (all partial sums < 2^24 ulp)
_VSPA_VECTOR_ALIGN static const uint32_t HALF[DSEG] = {
#define H4 0x4000u, 0x4000u, 0x4000u, 0x4000u
#define H32 H4, H4, H4, H4, H4, H4, H4, H4
    H32, H32, H32, H32
};
_VSPA_VECTOR_ALIGN static uint32_t negd[_VR / 2];   // word 0 = -d (SM16 I low, Q high)
static uint32_t dres[2];

// float32 bits of 0.5*sum(x)/2^15 -> sum of the Q15 integers (exact by construction)
static int32_t f2sum(uint32_t f)
{
    int32_t e = (int32_t)((f >> 23) & 0xFFu), sh;
    uint32_t m;
    int32_t v;
    if (e == 0) return 0;
    m = (f & 0x7FFFFFu) | 0x800000u;
    sh = 134 - e;                      // sum = m * 2^(e - 134)
    v = sh >= 0 ? (int32_t)(m >> sh) : (int32_t)(m << (-sh));
    return (f >> 31) ? -v : v;
}
static uint32_t sm16(int32_t v) { return v < 0 ? ((uint32_t)(-v) | 0x8000u) : (uint32_t)v; }

void fpv_dc_init(fpv_dc_t *s) { s->ci = s->cq = s->init = 0; s->di = s->dq = 0; }

void fpv_dc_seg(fpv_dc_t *s, const uint32_t *x, uint32_t *y)
{
    int32_t si, sq, i;
    // d from the state before this segment
    s->di = s->init ? (s->ci + 128) >> 8 : 0;
    s->dq = s->init ? (s->cq + 128) >> 8 : 0;
    negd[0] = sm16(-s->di) | (sm16(-s->dq) << 16);
    // x' = x - d: S0 = x (straight), S1 = 1, S2 = -d broadcast (i1r1i1r1), half_fixed out
    __set_VRAincr(0, 0, 0, 0, 0);               // vendor kernels leave pointer increments set
    __set_prec(half_fixed, half_fixed, half_fixed, single, half_fixed);
    __set_Smode(S0straight, S1real1, S2i1r1i1r1);
    __ld_Rx_mem(7, negd);
    __set_VRAptr_rS2(_VR7);
    __set_VRAptr_rS0(_VR0);
    __set_VRAptr_rV(_VR1);
    __set_VRAptr_rSt(1);
    for (i = 0; i < DSEG / 32; i++) {
        __ld_Rx_mem(0, x + 32 * i);
        __rd_S0();
        __rd_S1();
        __rd_S2();
        __rmad();
        __wr(straight);
        __st_vec(y + 32 * i);
    }
    // exact sums for the state update
    dot_prod_line_x32chf_csp_asm((cfixed16_t *)HALF, (cfixed16_t *)x, dres, DSEG / 32);
    si = f2sum(dres[0]);
    sq = f2sum(dres[1]);
    /* first segment: dc = its mean; segments 1..1023 (5.7 ms): fast loop (>> 6); then >> 14 (91 ms) */
    if (!s->init) { s->ci = si << 1; s->cq = sq << 1; }
    else { int sh = s->init < 1024 ? 6 : 14; s->ci += ((si << 1) - s->ci) >> sh; s->cq += ((sq << 1) - s->cq) >> sh; }
    if (s->init < 1024) s->init++;
}
