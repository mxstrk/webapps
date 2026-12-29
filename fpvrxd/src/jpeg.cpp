// SPDX-License-Identifier: MPL-2.0
// fpvrxd: baseline JPEG encoder (own + optional libturbojpeg via dlopen) and a small baseline
// decoder for the selftest. See jpeg.h. Tables: ITU-T T.81 Annex K (K.1/K.2 quantisation,
// K.3/K.5 Huffman). DCT: the float Arai-Agui-Nakajima factorisation (scale folded into the
// quantiser).
#include "jpeg.h"

#include <dlfcn.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>

namespace fpvrx {

namespace {

const uint8_t k_zigzag[64] = {   // zig-zag index -> natural (row-major) index
	0, 1, 8, 16, 9, 2, 3, 10, 17, 24, 32, 25, 18, 11, 4, 5,
	12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13, 6, 7, 14, 21, 28,
	35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51,
	58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63
};

const uint8_t k_qlum[64] = {   // natural order (K.1)
	16, 11, 10, 16, 24, 40, 51, 61, 12, 12, 14, 19, 26, 58, 60, 55,
	14, 13, 16, 24, 40, 57, 69, 56, 14, 17, 22, 29, 51, 87, 80, 62,
	18, 22, 37, 56, 68, 109, 103, 77, 24, 35, 55, 64, 81, 104, 113, 92,
	49, 64, 78, 87, 103, 121, 120, 101, 72, 92, 95, 98, 112, 100, 103, 99
};
const uint8_t k_qchr[64] = {   // natural order (K.2)
	17, 18, 24, 47, 99, 99, 99, 99, 18, 21, 26, 66, 99, 99, 99, 99,
	24, 26, 56, 99, 99, 99, 99, 99, 47, 66, 99, 99, 99, 99, 99, 99,
	99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99,
	99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99
};

const uint8_t k_dc_lum_bits[16] = { 0, 1, 5, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0 };
const uint8_t k_dc_chr_bits[16] = { 0, 3, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0 };
const uint8_t k_dc_vals[12] = { 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11 };
const uint8_t k_ac_lum_bits[16] = { 0, 2, 1, 3, 3, 2, 4, 3, 5, 5, 4, 4, 0, 0, 1, 0x7d };
const uint8_t k_ac_lum_vals[162] = {
	0x01, 0x02, 0x03, 0x00, 0x04, 0x11, 0x05, 0x12, 0x21, 0x31, 0x41, 0x06, 0x13, 0x51, 0x61, 0x07,
	0x22, 0x71, 0x14, 0x32, 0x81, 0x91, 0xa1, 0x08, 0x23, 0x42, 0xb1, 0xc1, 0x15, 0x52, 0xd1, 0xf0,
	0x24, 0x33, 0x62, 0x72, 0x82, 0x09, 0x0a, 0x16, 0x17, 0x18, 0x19, 0x1a, 0x25, 0x26, 0x27, 0x28,
	0x29, 0x2a, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49,
	0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69,
	0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7a, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89,
	0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5, 0xa6, 0xa7,
	0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3, 0xc4, 0xc5,
	0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda, 0xe1, 0xe2,
	0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea, 0xf1, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8,
	0xf9, 0xfa
};
const uint8_t k_ac_chr_bits[16] = { 0, 2, 1, 2, 4, 4, 3, 4, 7, 5, 4, 4, 0, 1, 2, 0x77 };
const uint8_t k_ac_chr_vals[162] = {
	0x00, 0x01, 0x02, 0x03, 0x11, 0x04, 0x05, 0x21, 0x31, 0x06, 0x12, 0x41, 0x51, 0x07, 0x61, 0x71,
	0x13, 0x22, 0x32, 0x81, 0x08, 0x14, 0x42, 0x91, 0xa1, 0xb1, 0xc1, 0x09, 0x23, 0x33, 0x52, 0xf0,
	0x15, 0x62, 0x72, 0xd1, 0x0a, 0x16, 0x24, 0x34, 0xe1, 0x25, 0xf1, 0x17, 0x18, 0x19, 0x1a, 0x26,
	0x27, 0x28, 0x29, 0x2a, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48,
	0x49, 0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68,
	0x69, 0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7a, 0x82, 0x83, 0x84, 0x85, 0x86, 0x87,
	0x88, 0x89, 0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5,
	0xa6, 0xa7, 0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3,
	0xc4, 0xc5, 0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda,
	0xe2, 0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8,
	0xf9, 0xfa
};

// Huffman code table for the encoder: code/length per symbol
struct huff_enc {
	uint16_t code[256];
	uint8_t len[256];
	void build(const uint8_t bits[16], const uint8_t *vals) {
		memset(len, 0, sizeof(len));
		unsigned c = 0;
		int k = 0;
		for(int l = 1; l <= 16; l++) {
			for(int i = 0; i < bits[l - 1]; i++) {
				code[vals[k]] = (uint16_t)c;
				len[vals[k]] = (uint8_t)l;
				k++;
				c++;
			}
			c <<= 1;
		}
	}
};

struct huff_set {
	huff_enc dc[2], ac[2];
	huff_set() {
		dc[0].build(k_dc_lum_bits, k_dc_vals);
		dc[1].build(k_dc_chr_bits, k_dc_vals);
		ac[0].build(k_ac_lum_bits, k_ac_lum_vals);
		ac[1].build(k_ac_chr_bits, k_ac_chr_vals);
	}
};
const huff_set &huff() {
	static const huff_set h;
	return h;
}

class bit_writer {
public:
	explicit bit_writer(std::vector<uint8_t> &o) : o_(o) {}
	inline void put(uint32_t code, int n) {
		acc_ = (acc_ << n) | (code & ((1u << n) - 1));
		nb_ += n;
		while(nb_ >= 8) {
			uint8_t b = (uint8_t)(acc_ >> (nb_ - 8));
			o_.push_back(b);
			if(b == 0xFF) o_.push_back(0);
			nb_ -= 8;
		}
		acc_ &= (1u << nb_) - 1;
	}
	void flush() {
		if(nb_ > 0) put(0x7F, 7);   // pad with 1-bits (T.81 F.1.2.3)
		nb_ = 0;
		acc_ = 0;
	}

private:
	std::vector<uint8_t> &o_;
	uint32_t acc_ = 0;
	int nb_ = 0;
};

inline int bit_size(int v) {
	if(v < 0) v = -v;
	int n = 0;
	while(v) { n++; v >>= 1; }
	return n;
}

// float AAN forward DCT, in place, rows then columns (libjpeg jfdctflt structure)
inline void fdct8x8(float *d) {
	for(int pass = 0; pass < 2; pass++) {
		const int step = pass == 0 ? 1 : 8, stride = pass == 0 ? 8 : 1;
		for(int r = 0; r < 8; r++) {
			float *p = d + r * stride;
			float t0 = p[0 * step] + p[7 * step], t7 = p[0 * step] - p[7 * step];
			float t1 = p[1 * step] + p[6 * step], t6 = p[1 * step] - p[6 * step];
			float t2 = p[2 * step] + p[5 * step], t5 = p[2 * step] - p[5 * step];
			float t3 = p[3 * step] + p[4 * step], t4 = p[3 * step] - p[4 * step];
			float t10 = t0 + t3, t13 = t0 - t3, t11 = t1 + t2, t12 = t1 - t2;
			p[0 * step] = t10 + t11;
			p[4 * step] = t10 - t11;
			float z1 = (t12 + t13) * 0.707106781f;
			p[2 * step] = t13 + z1;
			p[6 * step] = t13 - z1;
			t10 = t4 + t5;
			t11 = t5 + t6;
			t12 = t6 + t7;
			float z5 = (t10 - t12) * 0.382683433f;
			float z2 = 0.541196100f * t10 + z5;
			float z4 = 1.306562965f * t12 + z5;
			float z3 = t11 * 0.707106781f;
			float z11 = t7 + z3, z13 = t7 - z3;
			p[5 * step] = z13 + z2;
			p[3 * step] = z13 - z2;
			p[1 * step] = z11 + z4;
			p[7 * step] = z11 - z4;
		}
	}
}

void put_marker_seg(std::vector<uint8_t> &o, uint8_t m, const std::vector<uint8_t> &payload) {
	o.push_back(0xFF);
	o.push_back(m);
	size_t L = payload.size() + 2;
	o.push_back((uint8_t)(L >> 8));
	o.push_back((uint8_t)L);
	o.insert(o.end(), payload.begin(), payload.end());
}

// libturbojpeg ABI (TurboJPEG 2.x API, stable since 1.4); declared here, resolved by dlsym
typedef void *tjhandle_t;
typedef tjhandle_t (*tj_init_fn)(void);
typedef int (*tj_compress_yuv_fn)(tjhandle_t, const unsigned char **, int, const int *, int, int, unsigned char **, unsigned long *, int, int);
typedef void (*tj_free_fn)(unsigned char *);
typedef int (*tj_destroy_fn)(tjhandle_t);
const int TJSAMP_420_ = 2;
const int TJFLAG_FASTDCT_ = 2048;

} // namespace

// ---- encoder -------------------------------------------------------------------------------------
jpeg_encoder::jpeg_encoder(backend want) {
	const char *env = getenv("FPVRX_JPEG");
	if(env && !strcmp(env, "own")) want = OWN;
	if(env && !strcmp(env, "turbo")) want = TURBO;
	if(want == OWN) return;
	lib_ = dlopen("libturbojpeg.so.0", RTLD_NOW | RTLD_LOCAL);
	if(!lib_) return;
	tj_init_fn init = (tj_init_fn)dlsym(lib_, "tjInitCompress");
	fn_compress_ = dlsym(lib_, "tjCompressFromYUVPlanes");
	fn_free_ = dlsym(lib_, "tjFree");
	fn_destroy_ = dlsym(lib_, "tjDestroy");
	if(init && fn_compress_ && fn_free_ && fn_destroy_) tj_ = init();
	if(!tj_) {
		dlclose(lib_);
		lib_ = nullptr;
		return;
	}
	use_turbo_ = true;
}

jpeg_encoder::~jpeg_encoder() {
	if(tj_) ((tj_destroy_fn)fn_destroy_)(tj_);
	if(lib_) dlclose(lib_);
}

void jpeg_encoder::downsample(const uint8_t *y, const uint8_t *cb, const uint8_t *cr, int w, int h, bool c422) {
	py_.assign(y, y + (size_t)w * h);
	cw_ = (w + 1) / 2;
	ch_ = (h + 1) / 2;
	pcb_.resize((size_t)cw_ * ch_);
	pcr_.resize((size_t)cw_ * ch_);
	if(c422) {   // already half width: vertical pairs only
		for(int j = 0; j < ch_; j++) {
			const uint8_t *a = cb + (size_t)(2 * j) * cw_, *b = cb + (size_t)std::min(2 * j + 1, h - 1) * cw_;
			const uint8_t *c = cr + (size_t)(2 * j) * cw_, *e = cr + (size_t)std::min(2 * j + 1, h - 1) * cw_;
			uint8_t *ob = &pcb_[(size_t)j * cw_], *oc = &pcr_[(size_t)j * cw_];
			for(int i = 0; i < cw_; i++) {
				ob[i] = (uint8_t)((a[i] + b[i] + 1) >> 1);
				oc[i] = (uint8_t)((c[i] + e[i] + 1) >> 1);
			}
		}
		return;
	}
	for(int j = 0; j < ch_; j++) {
		int r0 = 2 * j, r1 = std::min(2 * j + 1, h - 1);
		for(int i = 0; i < cw_; i++) {
			int c0 = 2 * i, c1 = std::min(2 * i + 1, w - 1);
			size_t a = (size_t)r0 * w, b = (size_t)r1 * w;
			pcb_[(size_t)j * cw_ + i] = (uint8_t)((cb[a + c0] + cb[a + c1] + cb[b + c0] + cb[b + c1] + 2) >> 2);
			pcr_[(size_t)j * cw_ + i] = (uint8_t)((cr[a + c0] + cr[a + c1] + cr[b + c0] + cr[b + c1] + 2) >> 2);
		}
	}
}

void jpeg_encoder::build_tables(int quality) {
	if(quality == q_) return;
	q_ = quality;
	int scale = quality < 50 ? 5000 / quality : 200 - 2 * quality;   // IJG
	static const double aan[8] = { 1.0, 1.387039845, 1.306562965, 1.175875602, 1.0, 0.785694958, 0.541196100, 0.275899379 };
	for(int t = 0; t < 2; t++) {
		const uint8_t *base = t == 0 ? k_qlum : k_qchr;
		for(int z = 0; z < 64; z++) {
			int nat = k_zigzag[z];
			int q = (base[nat] * scale + 50) / 100;
			q = std::max(1, std::min(255, q));
			qt_[t][z] = (uint8_t)q;
			fdiv_[t][nat] = (float)(1.0 / (q * aan[nat / 8] * aan[nat % 8] * 8.0));
		}
	}
}

bool jpeg_encoder::encode(const uint8_t *y, const uint8_t *cb, const uint8_t *cr, int w, int h, int quality, std::vector<uint8_t> &out, bool c422) {
	if(w <= 0 || h <= 0 || w > 65535 || h > 65535) return false;
	quality = std::max(1, std::min(100, quality));
	downsample(y, cb, cr, w, h, c422);
	if(use_turbo_ && encode_turbo(w, h, quality, out)) return true;
	use_turbo_ = false;   // a failing turbo stays off for this encoder
	return encode_own(w, h, quality, out);
}

bool jpeg_encoder::encode_turbo(int w, int h, int quality, std::vector<uint8_t> &out) {
	const unsigned char *planes[3] = { py_.data(), pcb_.data(), pcr_.data() };
	int strides[3] = { w, cw_, cw_ };
	unsigned char *buf = nullptr;
	unsigned long size = 0;
	int rc = ((tj_compress_yuv_fn)fn_compress_)(tj_, planes, w, strides, h, TJSAMP_420_, &buf, &size, quality, TJFLAG_FASTDCT_);
	if(rc != 0 || !buf) {
		if(buf) ((tj_free_fn)fn_free_)(buf);
		return false;
	}
	out.assign(buf, buf + size);
	((tj_free_fn)fn_free_)(buf);
	return true;
}

bool jpeg_encoder::encode_own(int w, int h, int quality, std::vector<uint8_t> &out) {
	build_tables(quality);
	out.clear();
	out.reserve((size_t)w * h / 4 + 1024);
	out.push_back(0xFF);
	out.push_back(0xD8);   // SOI
	put_marker_seg(out, 0xE0, { 'J', 'F', 'I', 'F', 0, 1, 1, 0, 0, 1, 0, 1, 0, 0 });
	{
		std::vector<uint8_t> p;
		for(int t = 0; t < 2; t++) {
			p.push_back((uint8_t)t);
			p.insert(p.end(), qt_[t], qt_[t] + 64);
		}
		put_marker_seg(out, 0xDB, p);
	}
	put_marker_seg(out, 0xC0, { 8, (uint8_t)(h >> 8), (uint8_t)h, (uint8_t)(w >> 8), (uint8_t)w, 3,
	                            1, 0x22, 0, 2, 0x11, 1, 3, 0x11, 1 });
	{
		std::vector<uint8_t> p;
		auto add = [&](uint8_t tc_th, const uint8_t *bits, const uint8_t *vals) {
			p.push_back(tc_th);
			int n = 0;
			for(int i = 0; i < 16; i++) { p.push_back(bits[i]); n += bits[i]; }
			p.insert(p.end(), vals, vals + n);
		};
		add(0x00, k_dc_lum_bits, k_dc_vals);
		add(0x10, k_ac_lum_bits, k_ac_lum_vals);
		add(0x01, k_dc_chr_bits, k_dc_vals);
		add(0x11, k_ac_chr_bits, k_ac_chr_vals);
		put_marker_seg(out, 0xC4, p);
	}
	put_marker_seg(out, 0xDA, { 3, 1, 0x00, 2, 0x11, 3, 0x11, 0, 63, 0 });

	const huff_set &H = huff();
	bit_writer bw(out);
	int dc_pred[3] = { 0, 0, 0 };
	float blk[64];
	auto code_block = [&](const uint8_t *plane, int pw, int ph, int x0, int y0, int comp) {
		const int t = comp ? 1 : 0;
		// fetch with edge replication, level shift
		for(int r = 0; r < 8; r++) {
			const uint8_t *row = plane + (size_t)std::min(y0 + r, ph - 1) * pw;
			if(x0 + 8 <= pw) {
				for(int c = 0; c < 8; c++) blk[r * 8 + c] = (float)row[x0 + c] - 128.f;
			} else {
				for(int c = 0; c < 8; c++) blk[r * 8 + c] = (float)row[std::min(x0 + c, pw - 1)] - 128.f;
			}
		}
		fdct8x8(blk);
		int q[64];
		for(int z = 0; z < 64; z++) {
			int nat = k_zigzag[z];
			q[z] = (int)lrintf(blk[nat] * fdiv_[t][nat]);
		}
		int diff = q[0] - dc_pred[comp];
		dc_pred[comp] = q[0];
		int s = bit_size(diff);
		bw.put(H.dc[t].code[s], H.dc[t].len[s]);
		if(s) bw.put((uint32_t)(diff < 0 ? diff - 1 : diff), s);
		int run = 0;
		for(int z = 1; z < 64; z++) {
			int v = q[z];
			if(!v) { run++; continue; }
			while(run > 15) {
				bw.put(H.ac[t].code[0xF0], H.ac[t].len[0xF0]);
				run -= 16;
			}
			int sz = bit_size(v);
			int sym = (run << 4) | sz;
			bw.put(H.ac[t].code[sym], H.ac[t].len[sym]);
			bw.put((uint32_t)(v < 0 ? v - 1 : v), sz);
			run = 0;
		}
		if(run) bw.put(H.ac[t].code[0], H.ac[t].len[0]);
	};
	const int mx = (w + 15) / 16, my = (h + 15) / 16;
	for(int j = 0; j < my; j++) {
		for(int i = 0; i < mx; i++) {
			code_block(py_.data(), w, h, i * 16, j * 16, 0);
			code_block(py_.data(), w, h, i * 16 + 8, j * 16, 0);
			code_block(py_.data(), w, h, i * 16, j * 16 + 8, 0);
			code_block(py_.data(), w, h, i * 16 + 8, j * 16 + 8, 0);
			code_block(pcb_.data(), cw_, ch_, i * 8, j * 8, 1);
			code_block(pcr_.data(), cw_, ch_, i * 8, j * 8, 2);
		}
	}
	bw.flush();
	out.push_back(0xFF);
	out.push_back(0xD9);   // EOI
	return true;
}

// ---- decoder -------------------------------------------------------------------------------------
namespace {

struct huff_dec {
	bool ok = false;
	int maxcode[18];
	int valptr[17];
	int mincode[17];
	uint8_t vals[256];
	bool build(const uint8_t bits[16], const uint8_t *v, int n) {
		if(n > 256) return false;
		memcpy(vals, v, (size_t)n);
		int code = 0, k = 0;
		for(int l = 1; l <= 16; l++) {
			valptr[l] = k;
			mincode[l] = code;
			code += bits[l - 1];
			k += bits[l - 1];
			maxcode[l] = bits[l - 1] ? code - 1 : -1;
			code <<= 1;
		}
		maxcode[17] = 0x7FFFFFFF;
		ok = true;
		return true;
	}
};

class bit_reader {
public:
	bit_reader(const uint8_t *p, size_t n) : p_(p), n_(n) {}
	int bit() {
		if(nb_ == 0) {
			uint8_t b = 0;
			if(!hit_marker_ && pos_ < n_) {
				b = p_[pos_];
				if(b == 0xFF) {
					uint8_t nx = pos_ + 1 < n_ ? p_[pos_ + 1] : 0;
					if(nx == 0x00) {
						pos_ += 2;
					} else {
						hit_marker_ = true;   // a marker ends the entropy data: feed zeros
						b = 0;
						overrun_++;
					}
				} else {
					pos_++;
				}
			} else {
				overrun_++;
			}
			cur_ = b;
			nb_ = 8;
		}
		nb_--;
		return (cur_ >> nb_) & 1;
	}
	int bits(int n) {
		int v = 0;
		for(int i = 0; i < n; i++) v = (v << 1) | bit();
		return v;
	}
	int decode(const huff_dec &h) {
		int code = 0;
		for(int l = 1; l <= 16; l++) {
			code = (code << 1) | bit();
			if(h.maxcode[l] >= 0 && code <= h.maxcode[l]) return h.vals[h.valptr[l] + code - h.mincode[l]];
		}
		return -1;
	}
	size_t overrun() const { return overrun_; }
	size_t pos() const { return pos_; }

private:
	const uint8_t *p_;
	size_t n_, pos_ = 0;
	int nb_ = 0;
	uint8_t cur_ = 0;
	bool hit_marker_ = false;
	size_t overrun_ = 0;
};

inline int extend(int v, int s) { return s && v < (1 << (s - 1)) ? v - (1 << s) + 1 : v; }

struct idct_table {
	float c[8][8];   // c[x][u] = C(u)/2 cos((2x+1) u pi / 16)
	idct_table() {
		for(int x = 0; x < 8; x++) {
			for(int u = 0; u < 8; u++) c[x][u] = (float)((u ? 1.0 : std::sqrt(0.5)) / 2.0 * std::cos((2 * x + 1) * u * M_PI / 16.0));
		}
	}
};

void idct8x8(const float *in, uint8_t *out, int stride) {
	static const idct_table T;
	float tmp[64];
	for(int v = 0; v < 8; v++) {         // rows of coefficients -> spatial x
		for(int x = 0; x < 8; x++) {
			float s = 0;
			for(int u = 0; u < 8; u++) s += T.c[x][u] * in[v * 8 + u];
			tmp[v * 8 + x] = s;
		}
	}
	for(int x = 0; x < 8; x++) {
		for(int y = 0; y < 8; y++) {
			float s = 0;
			for(int v = 0; v < 8; v++) s += T.c[y][v] * tmp[v * 8 + x];
			int p = (int)lrintf(s + 128.f);
			out[y * stride + x] = (uint8_t)std::max(0, std::min(255, p));
		}
	}
}

} // namespace

bool jpeg_decode(const uint8_t *d, size_t n, jpeg_image &img, std::string *err) {
	auto fail = [&](const char *m) {
		if(err) *err = m;
		return false;
	};
	if(n < 4 || d[0] != 0xFF || d[1] != 0xD8) return fail("no SOI");
	uint16_t qt[4][64];
	bool qok[4] = { false, false, false, false };
	huff_dec hdc[4], hac[4];
	int cid[3] = { 0, 0, 0 }, ctq[3] = { 0, 0, 0 }, ctd[3] = { 0, 0, 0 }, cta[3] = { 0, 0, 0 };
	bool sof = false;
	size_t p = 2;
	while(p + 4 <= n) {
		if(d[p] != 0xFF) return fail("marker expected");
		uint8_t m = d[p + 1];
		if(m == 0xFF) { p++; continue; }
		if(m == 0xD9) return fail("EOI before SOS");
		size_t L = ((size_t)d[p + 2] << 8) | d[p + 3];
		if(L < 2 || p + 2 + L > n) return fail("segment overruns");
		const uint8_t *s = d + p + 4;
		size_t sl = L - 2;
		if(m == 0xDB) {
			size_t k = 0;
			while(k < sl) {
				int pq = s[k] >> 4, tq = s[k] & 15;
				if(tq > 3 || k + 1 + 64 * (pq ? 2 : 1) > sl) return fail("bad DQT");
				for(int z = 0; z < 64; z++) qt[tq][k_zigzag[z]] = pq ? (uint16_t)((s[k + 1 + 2 * z] << 8) | s[k + 2 + 2 * z]) : s[k + 1 + z];
				qok[tq] = true;
				k += 1 + 64 * (pq ? 2 : 1);
			}
		} else if(m == 0xC4) {
			size_t k = 0;
			while(k + 17 <= sl) {
				int tc = s[k] >> 4, th = s[k] & 15;
				int cnt = 0;
				for(int i = 0; i < 16; i++) cnt += s[k + 1 + i];
				if(th > 3 || k + 17 + cnt > sl) return fail("bad DHT");
				(tc ? hac : hdc)[th].build(s + k + 1, s + k + 17, cnt);
				k += 17 + cnt;
			}
		} else if(m == 0xC0 || m == 0xC1) {
			if(sl < 6 || s[0] != 8) return fail("not 8-bit baseline");
			img.h = (s[1] << 8) | s[2];
			img.w = (s[3] << 8) | s[4];
			img.ncomp = s[5];
			if(img.ncomp != 1 && img.ncomp != 3) return fail("unsupported component count");
			if(sl < 6 + 3 * (size_t)img.ncomp || img.w <= 0 || img.h <= 0) return fail("bad SOF");
			for(int c = 0; c < img.ncomp; c++) {
				cid[c] = s[6 + 3 * c];
				img.hs[c] = s[7 + 3 * c] >> 4;
				img.vs[c] = s[7 + 3 * c] & 15;
				ctq[c] = s[8 + 3 * c];
				if(img.hs[c] < 1 || img.hs[c] > 2 || img.vs[c] < 1 || img.vs[c] > 2 || ctq[c] > 3) return fail("unsupported sampling");
			}
			sof = true;
		} else if(m == 0xC2 || m == 0xC3 || (m >= 0xC5 && m <= 0xCF && m != 0xC8 && m != 0xCC)) {
			return fail("not baseline");
		} else if(m == 0xDD) {
			if(sl >= 2 && ((s[0] << 8) | s[1]) != 0) return fail("restart intervals unsupported");
		} else if(m == 0xDA) {
			if(!sof) return fail("SOS before SOF");
			int ns = s[0];
			if(ns != img.ncomp || sl < 1 + 2 * (size_t)ns + 3) return fail("unsupported scan");
			for(int i = 0; i < ns; i++) {
				int c = 0;
				while(c < img.ncomp && cid[c] != s[1 + 2 * i]) c++;
				if(c == img.ncomp) return fail("scan component unknown");
				ctd[c] = s[2 + 2 * i] >> 4;
				cta[c] = s[2 + 2 * i] & 15;
				if(ctd[c] > 3 || cta[c] > 3 || !hdc[ctd[c]].ok || !hac[cta[c]].ok || !qok[ctq[c]]) return fail("missing table");
			}
			p += 2 + L;
			break;
		}
		p += 2 + L;
	}
	if(p >= n) return fail("no scan");
	int hmax = 1, vmax = 1;
	for(int c = 0; c < img.ncomp; c++) { hmax = std::max(hmax, img.hs[c]); vmax = std::max(vmax, img.vs[c]); }
	if(img.ncomp == 1) img.hs[0] = img.vs[0] = hmax = vmax = 1;   // single-component scans are non-interleaved
	const int mcux = (img.w + 8 * hmax - 1) / (8 * hmax), mcuy = (img.h + 8 * vmax - 1) / (8 * vmax);
	std::vector<uint8_t> plane[3];
	int pw[3];
	for(int c = 0; c < img.ncomp; c++) {
		pw[c] = mcux * img.hs[c] * 8;
		plane[c].assign((size_t)pw[c] * mcuy * img.vs[c] * 8, 0);
	}
	bit_reader br(d + p, n - p);
	int pred[3] = { 0, 0, 0 };
	float coef[64];
	for(int my = 0; my < mcuy; my++) {
		for(int mx = 0; mx < mcux; mx++) {
			for(int c = 0; c < img.ncomp; c++) {
				for(int by = 0; by < img.vs[c]; by++) {
					for(int bx = 0; bx < img.hs[c]; bx++) {
						std::fill(coef, coef + 64, 0.f);
						int s = br.decode(hdc[ctd[c]]);
						if(s < 0 || s > 11) return fail("bad DC code");
						pred[c] += extend(br.bits(s), s);
						coef[0] = (float)(pred[c] * qt[ctq[c]][0]);
						for(int k = 1; k < 64;) {
							int rs = br.decode(hac[cta[c]]);
							if(rs < 0) return fail("bad AC code");
							int r = rs >> 4, sz = rs & 15;
							if(!sz) {
								if(r == 15) { k += 16; continue; }
								break;
							}
							k += r;
							if(k > 63) return fail("AC index overrun");
							int nat = k_zigzag[k];
							coef[nat] = (float)(extend(br.bits(sz), sz) * qt[ctq[c]][nat]);
							k++;
						}
						int x0 = (mx * img.hs[c] + bx) * 8, y0 = (my * img.vs[c] + by) * 8;
						idct8x8(coef, plane[c].data() + (size_t)y0 * pw[c] + x0, pw[c]);
					}
				}
			}
		}
	}
	if(br.overrun() > 2) return fail("entropy data truncated");
	// EOI should follow the entropy data
	size_t q = p + br.pos();
	while(q + 1 < n && !(d[q] == 0xFF && d[q + 1] != 0x00 && d[q + 1] != 0xFF)) q++;
	if(q + 1 >= n || d[q + 1] != 0xD9) return fail("no EOI after scan");
	const size_t N = (size_t)img.w * img.h;
	std::vector<uint8_t> *outp[3] = { &img.y, &img.cb, &img.cr };
	for(int c = 0; c < img.ncomp; c++) {
		outp[c]->resize(N);
		for(int y = 0; y < img.h; y++) {
			int sy = y * img.vs[c] / vmax;
			for(int x = 0; x < img.w; x++) (*outp[c])[(size_t)y * img.w + x] = plane[c][(size_t)sy * pw[c] + x * img.hs[c] / hmax];
		}
	}
	if(err) err->clear();
	return true;
}

} // namespace fpvrx
