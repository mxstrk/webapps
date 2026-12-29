// SPDX-License-Identifier: MPL-2.0
// Stage 3 (discriminator, SPEC.md): z[n] = x'[n] conj(x'[n-1]) as one cmad per 16 samples (single
// precision), then the vendor atan2_x64_csp_hf_asm -> d[n] = arg(z)/pi, SM16.
#pragma once
#include <stdint.h>
// xbuf: 160 words, vector aligned. x'[0..127] at xbuf[32..159]; xbuf[31] = x'[-1] (the carry; 0 at start).
// z: 256 words scratch (128 complex float32), vector aligned. d: 128 halfwords (2 lines), vector aligned.
// After the call xbuf[31] holds x'[127] for the next segment.
void fpv_disc_seg(uint32_t *xbuf, uint32_t *z, uint16_t *d);
