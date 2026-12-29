// SPDX-License-Identifier: MPL-2.0
// fpvrxd: JPEG output for the decoded frames.
//
// Own baseline encoder (JFIF, YCbCr 4:2:0, ITU-T T.81 Annex K tables scaled by the IJG quality
// formula, float AAN DCT, Huffman with the standard tables) - no dependencies, used on the host
// and as the fallback on the board. When libturbojpeg.so.0 can be dlopen()ed at run time (the
// RFNM rootfs ships the library but no headers) the same 4:2:0 planes go through
// tjCompressFromYUVPlanes instead; prototypes are declared locally, nothing links against it.
//
// A small baseline decoder is included for the selftest (and for any baseline JPEG, e.g. the
// turbo output): it checks that a stream is structurally valid and returns the planes so the
// round trip can be measured in PSNR.
//
// Not thread-safe per object: one encoder per thread.
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace fpvrx {

class jpeg_encoder {
public:
	enum backend { AUTO = 0, OWN, TURBO };
	explicit jpeg_encoder(backend want = AUTO);
	~jpeg_encoder();
	jpeg_encoder(const jpeg_encoder &) = delete;
	jpeg_encoder &operator=(const jpeg_encoder &) = delete;

	// 4:4:4 full-range planes (stride = w) -> JFIF 4:2:0. quality 1..100. false only on a
	// turbo failure that the own encoder could not cover either (practically never).
	// c422: Cb/Cr are already horizontally halved ((w + 1) / 2 wide, stride (w + 1) / 2, h rows; the
	// native-grid frames of format-2 records): only the vertical pair average is left.
	bool encode(const uint8_t *y, const uint8_t *cb, const uint8_t *cr, int w, int h, int quality, std::vector<uint8_t> &out, bool c422 = false);
	// the backend that produced the last image ("own" / "turbo"), or the selected one before
	const char *backend_name() const { return use_turbo_ ? "turbo" : "own"; }
	bool turbo_available() const { return tj_ != nullptr; }

private:
	bool encode_own(int w, int h, int quality, std::vector<uint8_t> &out);
	bool encode_turbo(int w, int h, int quality, std::vector<uint8_t> &out);
	void downsample(const uint8_t *y, const uint8_t *cb, const uint8_t *cr, int w, int h, bool c422);
	void build_tables(int quality);

	// work planes: Y w*h, Cb/Cr ((w+1)/2)*((h+1)/2)
	std::vector<uint8_t> py_, pcb_, pcr_;
	int cw_ = 0, ch_ = 0;
	int q_ = -1;
	uint8_t qt_[2][64];                 // zig-zag order, as written to DQT
	float fdiv_[2][64];                 // natural order: 1 / (q * aan_scale_row * aan_scale_col * 8)
	// turbo (dlopen)
	void *lib_ = nullptr;
	void *tj_ = nullptr;
	bool use_turbo_ = false;
	void *fn_compress_ = nullptr, *fn_free_ = nullptr, *fn_destroy_ = nullptr;
};

// baseline (SOF0) decoder, Huffman only, no restart markers / progressive / arithmetic.
// Output: Y, Cb, Cr at full resolution (chroma replicated), or Y only for grey images.
struct jpeg_image {
	int w = 0, h = 0, ncomp = 0;
	int hs[3] = { 0, 0, 0 }, vs[3] = { 0, 0, 0 };   // sampling factors
	std::vector<uint8_t> y, cb, cr;
};
bool jpeg_decode(const uint8_t *data, size_t n, jpeg_image &out, std::string *err = nullptr);

} // namespace fpvrx
