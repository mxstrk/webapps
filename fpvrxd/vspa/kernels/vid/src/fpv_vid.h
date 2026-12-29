// SPDX-License-Identifier: MPL-2.0
// Stage 4 (video FIR /2, SPEC.md): 32-tap real FIR on the discriminator output, every second output.
// Lane formula of the vendor decimator (one cmad/cmac per tap pair, truncating float32), half_fixed out.
#pragma once
#include <stdint.h>
// b: 192 halfwords, vector aligned. b[33..63] = history (the 31 previous d), b[64..191] = the 128 new d
// (the discriminator writes there). v: 64 halfwords out, vector aligned. Moves the history at the end.
void fpv_vid_seg(uint16_t *b, uint16_t *v);
