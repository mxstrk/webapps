// SPDX-License-Identifier: MPL-2.0
#include <stdint.h>
#include <vspa/intrinsics.h>
#include "vspa.h"
#include "vcpu.h"
#include "atan.h"
#include "fpv_disc.h"

#define DSEG 128

void fpv_disc_seg(uint32_t *xbuf, uint32_t *z, uint16_t *d)
{
    int k;
    __set_VRAincr(0, 0, 0, 0, 0);               // vendor kernels leave pointer increments set
    __set_prec(half_fixed, half_fixed, half_fixed, single, single);
    __set_Smode(S0conj, S0hlinecplx, S1hlinecplx, S2zeros);
    __set_VRAincr_rS0(_VRH);
    __set_VRAincr_rS1(_VRH);
    for (k = 0; k < DSEG / 32; k++) {
        uint32_t *lag = xbuf + 31 + 32 * k;                  // x'[32k-1 ..]: one complex sample earlier
        __ld_Rx_mem(0, xbuf + 32 + 32 * k);                  // x'[32k ..]
        __ld_Rx_mem_unaligned(1, lag);
        __set_VRAptr_rS0(_VR1);
        __set_VRAptr_rS1(_VR0);
        __rd_S0();
        __rd_S1();
        __rd_S2();
        __cmad();
        __set_VRAptr_rV(_VR2);
        __wr(hlinecplx);
        __rd_S0();
        __rd_S1();
        __rd_S2();
        __cmad();
        __set_VRAptr_rV(_VR3);
        __wr(hlinecplx);
        __set_VRAptr_rSt(2);
        __st_vec(z + 64 * k);
        __set_VRAptr_rSt(3);
        __st_vec(z + 64 * k + 32);
    }
    xbuf[31] = xbuf[32 + DSEG - 1];
    atan2_x64_csp_hf_asm((cfloat32_t *)z, (fixed16_t *)d, DSEG / 64);
}
