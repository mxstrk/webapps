// SPDX-License-Identifier: MPL-2.0
#include <stdint.h>
#include <vspa/intrinsics.h>
#include "vspa.h"
#include "vcpu.h"
#include "fpv_taps.h"
#include "fpv_vid.h"

// taps as complex float32 pairs (h[2i], h[2i+1]); the filter is symmetric, so reversed == natural
_VSPA_VECTOR_ALIGN static const uint32_t TAPW[32] = { FPV_VID_TAPS_U32 };

#define LOAD(i)                                  \
    p = b + 33 + 64 * L + 2 * (i);               \
    __ld_Rx_mem_unaligned(1, p);                 \
    __set_VRAptr_rS1(_VR1);                      \
    __rd_S0();                                   \
    __rd_S1();                                   \
    __rd_S2();
#define PAIR0 LOAD(0) __cmad()
#define PAIR(i) LOAD(i) __cmac()

void fpv_vid_seg(uint16_t *b, uint16_t *v)
{
    int L;
    uint16_t *p;
    __set_VRAincr(0, 0, 0, 0, 0);               // vendor kernels leave pointer increments set
    __set_prec(single, half_fixed, half_fixed, single, half_fixed);
    __set_Smode(S0i1r1i1r1, S1straight, S2zeros);
    __ld_Rx_mem(0, TAPW);
    __ld_Rx_mem(2, b + 128);                    // the line that becomes the next history (stored at the end)
    __set_VRAincr_rS0(4);
    for (L = 0; L < 2; L++) {
        __set_VRAptr_rS0(_VR0);
        PAIR0 PAIR(1) PAIR(2) PAIR(3) PAIR(4) PAIR(5) PAIR(6) PAIR(7)
        PAIR(8) PAIR(9) PAIR(10) PAIR(11) PAIR(12) PAIR(13) PAIR(14) PAIR(15)
        if (L == 0) { __set_VRAptr_rV(_VR3); } else { __set_VRAptr_rV(_VR3 + _VRH); }
        __wr(hlinecplx);
    }
    __set_VRAptr_rSt(3);
    __st_vec(v);
    __set_VRAptr_rSt(2);
    __st_vec(b);                                // b[128..191] -> b[0..63]: history = last 31 d at b[33..63]
}
