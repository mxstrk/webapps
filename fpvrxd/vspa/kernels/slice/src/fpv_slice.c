// SPDX-License-Identifier: MPL-2.0
// VCPU helpers of the slice kernel: the float32 constants, built with integer operations only (no fp runtime).
#include <stdint.h>
#include <vspa/intrinsics.h>
#include "fpv_slice.h"

// float32 bits of d * 2^-25 (exact for |d| < 2^24)
static uint32_t fbits25(int32_t d)
{
    uint32_t m = d < 0 ? (uint32_t)(-d) : (uint32_t)d, s = d < 0 ? 0x80000000u : 0u;
    int e;
    if (!m) return 0;
    __ff1(e, m);                                   // index of the most significant set bit
    return s | ((uint32_t)(e - 25 + 127) << 23) | ((m << (23 - e)) & 0x7FFFFFu);
}

void fpv_slice_init(fpv_slice_io *io)
{
    int i;
    for (i = 0; i < 32; i++) io->k[i] = 0;
    io->k[0] = 0x3A800000u;                        // 2^-10
    io->k[1] = 0x3C600000u;                        // 14 * 2^-10 (times 0.5 in R6)
}

void fpv_slice_thr(fpv_slice_io *io, const int32_t c2[4])
{
    // acc after the offset op = (2 s7 + 458752) * 2^-26; each op adds 0.5 * K_q = D_q * 2^-26
    io->k[2] = fbits25(-458752 - c2[0]);
    io->k[3] = fbits25(c2[0] - c2[1]);
    io->k[4] = fbits25(c2[1] - c2[2]);
    io->k[5] = fbits25(c2[2] - c2[3]);
}
