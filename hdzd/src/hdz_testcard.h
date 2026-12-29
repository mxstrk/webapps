// SPDX-License-Identifier: MPL-2.0
// hdzd: own 960x720 moving test card for HDZ-B, plus a few synthetic still pictures used to design and test
// the picture codec (tools/gen_alloc.py, tools/pic_test.cpp). Everything is deterministic from its arguments.
#pragma once

#include "hdz_pic.h"

namespace hdz {

// Moving test card, frame n: colour bars, grey gradient + hue sweep, line gratings, a zone plate patch, a large
// 5-digit frame counter (n mod 100000) and a box bouncing across the bottom. RGB, 960*720*3 bytes.
void hdz_testcard_rgb(uint32_t n, std::vector<uint8_t>& rgb);
void hdz_testcard(uint32_t n, hdz_frame& out);   // same, converted (BT.601 full range, 4:2:0)

enum class synth { fpv_scene, fractal, shapes, gradients, white_noise };
const char* synth_name(synth s);
// Synthetic still pictures (our own, generated; no external images): FPV-like landscape, coloured 1/f texture,
// hard-edged shapes with OSD-like digits, smooth colour gradients, uniform white noise (stress case).
void hdz_synth_rgb(synth s, uint32_t seed, std::vector<uint8_t>& rgb);
void hdz_synth(synth s, uint32_t seed, hdz_frame& out);

} // namespace hdz
