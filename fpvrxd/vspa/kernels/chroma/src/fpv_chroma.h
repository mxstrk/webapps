/* SPDX-License-Identifier: MPL-2.0 */
/* fpvrxd stage 6: PAL chroma/luma separation on the VSPA AU.
 *
 * One call per line record. Index r is the record-sample index (r = 0 at s0 = floor(0H) - FPV_REC_PRE, the
 * record payload of fpv_rec.h format 1). In:
 *   x     the record's SM16 video samples, line aligned, readable for r < FPV_CH_XN (768; the record has 752,
 *         so the staging buffer needs 16 more halfwords; their values only reach outputs that are not used).
 *   blank raw blanking level in Q15 units (pol * blank_q4 / 16, rounded): y = x - blank (sign as received).
 * Out (out, FPV_CH_OUTN halfwords, line aligned, SM16):
 *   [FPV_CH_LUMA, +640)  luma(r), r = 104 .. 743         = y - Re{e^{j th} LP(2 y e^{-j th})} (11-tap FIR on y)
 *   [FPV_CH_ZR,   +320)  Re z(r), r = 104, 106 .. 742    z = e^{-j dth r} sum_j g[j] y[r-5+j]
 *   [FPV_CH_ZI,   +320)  Im z(r)                         (the U/V baseband, phase relative to r = 0)
 *   [FPV_CH_YB,   +64)   y(r), r = 64 .. 127              (the burst window, for the host's burst phasor)
 * x is overwritten: x[64 .. 768) holds y afterwards (in place, one line at a time).
 * Everything is linear in y; polarity, AGC, burst phase, V switch, colour killer and PAL-D stay on the host. */
#ifndef FPV_CHROMA_H
#define FPV_CHROMA_H
#include <stdint.h>

#define FPV_CH_XN 768
#define FPV_CH_Y0 64          /* y = x - blank for r in [64, 768): 11 lines */
#define FPV_CH_NYL 11
#define FPV_CH_R0 104         /* first output sample */
#define FPV_CH_NL 640         /* luma outputs (10 lines) */
#define FPV_CH_NC 320         /* chroma outputs per component (5 lines), r = R0 + 2q */
#define FPV_CH_LUMA 0
#define FPV_CH_ZR 640
#define FPV_CH_ZI 960
#define FPV_CH_YB 1280
#define FPV_CH_OUTN 1344

/* the VSPA kernel. zs: FPV_CH_NC * 2 halfwords, line aligned, the chroma scratch of steps 3 and 4a (the AU reads it
 * back); fpv_chroma_line uses out + FPV_CH_ZR. The image passes a VCPU-DMEM scratch so that, with out in IPPU DMEM,
 * the AU only ever STORES to IPPU (an IPPU-DMEM AU source returned zeros on silicon for one vendor
 * kernel). Same words either way. */
void fpv_chroma_line_zs(uint16_t *x, int32_t blank, uint16_t *out, uint16_t *zs);
#define fpv_chroma_line(x, blank, out) fpv_chroma_line_zs((x), (blank), (out), (out) + FPV_CH_ZR)
/* the bit-exact host model (fpv_chroma_ref.c); same in/out contract */
void fpv_chroma_ref(uint16_t *x, int32_t blank, uint16_t *out);

#endif
