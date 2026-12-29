// SPDX-License-Identifier: MPL-2.0
// Stage 6: PAL luma/chroma separation and chroma demodulation on the AU (fpv_chroma.h).
// Every per-sample operation is an AU op on 64 lanes (or 32 lane pairs); the VCPU only sets pointers.
// Precision: S0/S1/S2 half_fixed, AU single, V half_fixed throughout; 4 mode switches per call.
// The host model fpv_chroma_ref.c performs the same ops in the same order.
#include <stdint.h>
#include <vspa/intrinsics.h>
#include "vspa.h"
#include "vcpu.h"
#include "fpv_chroma.h"
#include "fpv_chroma_tab.h"

_VSPA_VECTOR_ALIGN static uint32_t negb[32];   // word 0 = -blank in both halves (S2i1r1i1r1 broadcast)

static uint32_t sm16(int32_t v) { return v < 0 ? ((uint32_t)(-v) | 0x8000u) : (uint32_t)v; }

// luma tap j: S0 = (L[j], L[j]) broadcast from R0 word j, S1 = y[99 + 64 n + j] (unaligned line)
#define LTAP(j, OP)                                     \
    p = x + (FPV_CH_R0 - 5) + 64 * n + (j);             \
    __ld_Rx_mem_unaligned(1, p);                        \
    __set_VRAptr_rS0(_VR0 + 2 * (j));                   \
    __set_VRAptr_rS1(_VR1);                             \
    __rd_S0();                                          \
    __rd_S1();                                          \
    __rd_S2();                                          \
    OP();
// chroma pair i of tap set w0 (12 = Re, 18 = Im): S1 = y[99 + 64 P + 2 i ...], lanes (2m, 2m+1) -> output m
#define CPAIR(w0, i, OP)                                \
    p = x + (FPV_CH_R0 - 5) + 64 * P + 2 * (i);         \
    __ld_Rx_mem_unaligned(1, p);                        \
    __set_VRAptr_rS0(_VR0 + 2 * ((w0) + (i)));          \
    __set_VRAptr_rS1(_VR1);                             \
    __rd_S0();                                          \
    __rd_S1();                                          \
    __rd_S2();                                          \
    OP();
#define CHAIN6(w0) CPAIR(w0, 0, __cmad) CPAIR(w0, 1, __cmac) CPAIR(w0, 2, __cmac) \
                   CPAIR(w0, 3, __cmac) CPAIR(w0, 4, __cmac) CPAIR(w0, 5, __cmac)
// one AU op with both sources straight from registers
#define OP2(ra, rb, OP)                                 \
    __set_VRAptr_rS0(ra);                               \
    __set_VRAptr_rS1(rb);                               \
    __rd_S0();                                          \
    __rd_S1();                                          \
    __rd_S2();                                          \
    OP();

void fpv_chroma_line_zs(uint16_t *x, int32_t blank, uint16_t *out, uint16_t *zs)
{
    int b, n, P, B;
    uint16_t *p;
    negb[0] = sm16(-blank) * 0x10001u;
    __set_VRAincr(0, 0, 0, 0, 0);               // vendor kernels leave pointer increments set
    __set_prec(half_fixed, half_fixed, half_fixed, single, half_fixed);

    // 1. y = x * 1 + (-blank), in place, r in [64, 768)
    __set_Smode(S0straight, S1real1, S2i1r1i1r1);
    __ld_Rx_mem(7, negb);
    __set_VRAptr_rS2(_VR7);
    __set_VRAptr_rS0(_VR0);
    __set_VRAptr_rV(_VR2);
    __set_VRAptr_rSt(2);
    for (b = 0; b < FPV_CH_NYL; b++) {
        __ld_Rx_mem(0, x + FPV_CH_Y0 + 64 * b);
        __rd_S0();
        __rd_S1();
        __rd_S2();
        __rmad();
        __wr(straight);
        __st_vec(x + FPV_CH_Y0 + 64 * b);
    }

    // 2. luma: 11-tap real FIR, 64 outputs per block
    __set_Smode(S0i1r1i1r1, S1straight, S2zeros);
    __ld_Rx_mem(0, FPV_CH_TAPS);
    __set_VRAptr_rV(_VR2);
    __set_VRAptr_rSt(2);
    for (n = 0; n < FPV_CH_NL / 64; n++) {
        LTAP(0, __rmad) LTAP(1, __rmac) LTAP(2, __rmac) LTAP(3, __rmac) LTAP(4, __rmac) LTAP(5, __rmac)
        LTAP(6, __rmac) LTAP(7, __rmac) LTAP(8, __rmac) LTAP(9, __rmac) LTAP(10, __rmac)
        __wr(straight);
        __st_vec(out + FPV_CH_LUMA + 64 * n);
    }

    // 3. chroma a(r), r = 104 + 2 q: 12-tap complex-tap FIR /2 as 6 lane-pair ops per 32 outputs and component
    for (P = 0; P < FPV_CH_NC / 32; P++) {
        CHAIN6(12)
        if (P & 1) { __set_VRAptr_rV(_VR2 + _VRH); } else { __set_VRAptr_rV(_VR2); }
        __wr(hlinecplx);
        CHAIN6(18)
        if (P & 1) { __set_VRAptr_rV(_VR3 + _VRH); } else { __set_VRAptr_rV(_VR3); }
        __wr(hlinecplx);
        if (P & 1) {
            __set_VRAptr_rSt(2);
            __st_vec(zs + 32 * (P - 1));
            __set_VRAptr_rSt(3);
            __st_vec(zs + FPV_CH_NC + 32 * (P - 1));
        }
    }

    // 4a. u = a e^{-j dth (104 + 2 l)}: R0 = ar, R1 = ai, R4/R5/R6 = T2 cos / sin / -sin, u1 -> R2, u2 -> R3
    __set_Smode(S0straight, S1straight, S2zeros);
    __ld_Rx_mem(4, FPV_CH_T2);
    __ld_Rx_mem(5, FPV_CH_T2 + 64);
    __ld_Rx_mem(6, FPV_CH_T2 + 128);
    for (B = 0; B < FPV_CH_NC / 64; B++) {
        __ld_Rx_mem(0, zs + 64 * B);
        __ld_Rx_mem(1, zs + FPV_CH_NC + 64 * B);
        OP2(_VR0, _VR4, __rmad) OP2(_VR1, _VR5, __rmac)
        __set_VRAptr_rV(_VR2);
        __wr(straight);
        OP2(_VR1, _VR4, __rmad) OP2(_VR0, _VR6, __rmac)
        __set_VRAptr_rV(_VR3);
        __wr(straight);
        __set_VRAptr_rSt(2);
        __st_vec(zs + 64 * B);
        __set_VRAptr_rSt(3);
        __st_vec(zs + FPV_CH_NC + 64 * B);
    }

    // 4b. z = u e^{-j dth 128 B}: R7 = (Rc, Rs, -Rs) words of block B, R0 = u1, R1 = u2
    __set_Smode(S0i1r1i1r1, S1straight, S2zeros);
    for (B = 0; B < FPV_CH_NC / 64; B++) {
        const uint32_t *rw = FPV_CH_ROT + 4 * B;
        __ld_Rx_mem_unaligned(7, rw);
        __ld_Rx_mem(0, zs + 64 * B);
        __ld_Rx_mem(1, zs + FPV_CH_NC + 64 * B);
        OP2(_VR7, _VR0, __rmad) OP2(_VR7 + 2, _VR1, __rmac)
        __set_VRAptr_rV(_VR2);
        __wr(straight);
        OP2(_VR7, _VR1, __rmad) OP2(_VR7 + 4, _VR0, __rmac)
        __set_VRAptr_rV(_VR3);
        __wr(straight);
        __set_VRAptr_rSt(2);
        __st_vec(out + FPV_CH_ZR + 64 * B);
        __set_VRAptr_rSt(3);
        __st_vec(out + FPV_CH_ZI + 64 * B);
    }

    // 5. the burst window y(64 .. 127): one line
    __ld_Rx_mem(0, x + 64);
    __set_VRAptr_rSt(0);
    __st_vec(out + FPV_CH_YB);
}
