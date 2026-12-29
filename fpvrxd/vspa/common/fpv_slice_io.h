/* SPDX-License-Identifier: MPL-2.0 */
/* fpvrxd VSPA chain, stage 5: the interface between the per-sample part (the AU slice kernel
 * kernels/slice/src/fpv_slice_au.sx on the VSPA, fpv_slice_ref() in common/fpv_sync.c on the host) and the sparse
 * event walker in common/fpv_sync.c. One call per push of FPV_PUSH = 64 video samples x[0..63], with x[-6..-1]
 * the last samples of the previous push and s7[n] = x[n] + x[n-1] + ... + x[n-6] (SM16 -> integer, Q15 units):
 *   h[8q] bit n (n < 32), h[8q+1] bit n-32  = 1  iff  2*s7[n] < c2[q]   (q = 0..3, c2[q] odd)
 *   cnt[q] += popcount of those 64 bits                                (32-bit, wrapping; the acquisition counts)
 * Mask q sits in its own 16-halfword block (h[8q..8q+7], words 2..7 zero): the AU kernel stores H once per
 * threshold, and the H store/load ignores the low 4 halfword address bits. The caller zeroes cnt when it wants.
 * Both implementations are exact (integers; the AU sums are exact in float32, see the kernel header). */
#ifndef FPV_SLICE_IO_H
#define FPV_SLICE_IO_H

#include <stdint.h>

#define FPV_PUSH 64
#define FPV_HW(q, w) (8 * (q) + (w))   /* index of word w (lanes 32w..32w+31) of mask q in h */

#ifdef __VSPA__
#define FPV_LINE_ALIGN __attribute__((aligned(64)))   /* one DMEM line (64 halfwords) on vspa2_16au */
#else
#define FPV_LINE_ALIGN
#endif

typedef struct {
	uint32_t k[32];                     /* line 0: AU constants (VSPA only; fpv_slice_init / fpv_slice_thr) */
	uint32_t h[32];                     /* line 1: lane bits of threshold q in h[8q], h[8q+1] */
	uint32_t cnt[32];                   /* line 2: cnt[0..3], popcount accumulators of the 4 masks */
} fpv_slice_io;

#endif
