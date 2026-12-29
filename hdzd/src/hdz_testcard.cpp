// SPDX-License-Identifier: MPL-2.0
// hdzd: own moving test card and synthetic still pictures (see hdz_testcard.h).
#include "hdz_testcard.h"

#include <algorithm>
#include <cmath>

namespace hdz {

namespace {

constexpr int W = PIC_W, H = PIC_H;
constexpr double PI = 3.14159265358979323846;

inline uint8_t clamp8(double v) { return uint8_t(std::min(255.0, std::max(0.0, std::floor(v + 0.5)))); }

struct canvas {
	std::vector<uint8_t>& p;
	explicit canvas(std::vector<uint8_t>& rgb) : p(rgb) { p.assign(size_t(W) * H * 3, 0); }
	void set(int x, int y, double r, double g, double b) {
		if (x < 0 || y < 0 || x >= W || y >= H) return;
		uint8_t* q = &p[(size_t(y) * W + x) * 3];
		q[0] = clamp8(r); q[1] = clamp8(g); q[2] = clamp8(b);
	}
	void rect(int x0, int y0, int w, int h, double r, double g, double b) {
		for (int y = y0; y < y0 + h; y++)
			for (int x = x0; x < x0 + w; x++) set(x, y, r, g, b);
	}
};

// 7-segment digit, box w x h, stroke t. Segments a b c d e f g.
const uint8_t k_seg[10] = {0x3f, 0x06, 0x5b, 0x4f, 0x66, 0x6d, 0x7d, 0x07, 0x7f, 0x6f};

void digit(canvas& c, int x0, int y0, int w, int h, int t, int d, double r, double g, double b) {
	const int m = k_seg[d % 10], hh = h / 2;
	if (m & 0x01) c.rect(x0, y0, w, t, r, g, b);                 // a
	if (m & 0x02) c.rect(x0 + w - t, y0, t, hh, r, g, b);        // b
	if (m & 0x04) c.rect(x0 + w - t, y0 + hh, t, h - hh, r, g, b); // c
	if (m & 0x08) c.rect(x0, y0 + h - t, w, t, r, g, b);         // d
	if (m & 0x10) c.rect(x0, y0 + hh, t, h - hh, r, g, b);       // e
	if (m & 0x20) c.rect(x0, y0, t, hh, r, g, b);                // f
	if (m & 0x40) c.rect(x0, y0 + hh - t / 2, w, t, r, g, b);    // g
}

void number(canvas& c, int x0, int y0, int w, int h, int t, uint32_t v, int ndig, double r, double g, double b) {
	for (int i = ndig - 1; i >= 0; i--, v /= 10) digit(c, x0 + i * (w + w / 4), y0, w, h, t, int(v % 10), r, g, b);
}

void hue(double hdeg, double& r, double& g, double& b) {   // full-saturation hue, 0..255
	const double h6 = std::fmod(hdeg, 360.0) / 60.0, x = 1.0 - std::fabs(std::fmod(h6, 2.0) - 1.0);
	const int s = int(h6);
	const double t[6][3] = {{1, x, 0}, {x, 1, 0}, {0, 1, x}, {0, x, 1}, {x, 0, 1}, {1, 0, x}};
	r = 255 * t[s][0]; g = 255 * t[s][1]; b = 255 * t[s][2];
}

uint64_t mix(uint64_t z) {   // splitmix64 finaliser
	z += 0x9e3779b97f4a7c15ull;
	z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ull;
	z = (z ^ (z >> 27)) * 0x94d049bb133111ebull;
	return z ^ (z >> 31);
}
double urand(uint64_t a, uint64_t b, uint64_t c, uint64_t d) {   // deterministic in [0,1)
	return double(mix(a * 0x100000001b3ull ^ mix(b ^ mix(c ^ mix(d)))) >> 11) * (1.0 / 9007199254740992.0);
}

// Value noise with smoothstep interpolation, octaves from `s0` down to 2 px, amplitude ~ spacing^beta.
// beta = 1 gives a roughly 1/f^2 power spectrum, like natural pictures. Result ~ zero mean, |v| <~ 1.
double fractal(uint32_t seed, int ch, double x, double y, int s0, double beta) {
	double v = 0, norm = 0;
	int o = 0;
	for (int s = s0; s >= 2; s /= 2, o++) {
		const double fx = x / s, fy = y / s;
		const double ix = std::floor(fx), iy = std::floor(fy);
		double tx = fx - ix, ty = fy - iy;
		tx = tx * tx * (3 - 2 * tx); ty = ty * ty * (3 - 2 * ty);
		auto L = [&](double a, double b) { return urand(seed, uint64_t(ch * 64 + o), uint64_t(int64_t(a) + 100000), uint64_t(int64_t(b) + 100000)) * 2 - 1; };
		const double v00 = L(ix, iy), v10 = L(ix + 1, iy), v01 = L(ix, iy + 1), v11 = L(ix + 1, iy + 1);
		const double a = std::pow(double(s), beta);
		v += a * ((v00 * (1 - tx) + v10 * tx) * (1 - ty) + (v01 * (1 - tx) + v11 * tx) * ty);
		norm += a;
	}
	return v / norm * 1.8;
}

} // namespace

void hdz_rgb_to_frame(const uint8_t* rgb, int w, int h, hdz_frame& out) {
	out.w = w; out.h = h;
	out.y.resize(size_t(w) * h);
	out.cb.resize(size_t(w / 2) * (h / 2));
	out.cr.resize(out.cb.size());
	std::vector<float> cb(size_t(w) * h), cr(size_t(w) * h);
	for (size_t i = 0; i < size_t(w) * h; i++) {
		const double r = rgb[3 * i], g = rgb[3 * i + 1], b = rgb[3 * i + 2];
		out.y[i] = clamp8(0.299 * r + 0.587 * g + 0.114 * b);
		cb[i] = float(128 - 0.168736 * r - 0.331264 * g + 0.5 * b);
		cr[i] = float(128 + 0.5 * r - 0.418688 * g - 0.081312 * b);
	}
	for (int y = 0; y < h / 2; y++)
		for (int x = 0; x < w / 2; x++) {
			const size_t a = size_t(2 * y) * w + 2 * x, b = a + w;
			out.cb[size_t(y) * (w / 2) + x] = clamp8((cb[a] + cb[a + 1] + cb[b] + cb[b + 1]) / 4.0);
			out.cr[size_t(y) * (w / 2) + x] = clamp8((cr[a] + cr[a + 1] + cr[b] + cr[b + 1]) / 4.0);
		}
}

void hdz_frame_to_rgb(const hdz_frame& f, std::vector<uint8_t>& rgb) {
	rgb.resize(size_t(f.w) * f.h * 3);
	for (int y = 0; y < f.h; y++)
		for (int x = 0; x < f.w; x++) {
			const double Y = f.y[size_t(y) * f.w + x];
			const double cb = f.cb[size_t(y / 2) * (f.w / 2) + x / 2] - 128.0;
			const double cr = f.cr[size_t(y / 2) * (f.w / 2) + x / 2] - 128.0;
			uint8_t* p = &rgb[(size_t(y) * f.w + x) * 3];
			p[0] = clamp8(Y + 1.402 * cr);
			p[1] = clamp8(Y - 0.344136 * cb - 0.714136 * cr);
			p[2] = clamp8(Y + 1.772 * cb);
		}
}

void hdz_testcard_rgb(uint32_t n, std::vector<uint8_t>& rgb) {
	canvas c(rgb);
	// background: dark grey with a faint 40 px grid
	for (int y = 0; y < H; y++)
		for (int x = 0; x < W; x++) {
			const double v = (x % 40 == 0 || y % 40 == 0) ? 72 : 48;
			c.set(x, y, v, v, v);
		}
	// 1. colour bars, 100 %, y 0..159
	const double bars[8][3] = {{255, 255, 255}, {255, 255, 0}, {0, 255, 255}, {0, 255, 0},
	                           {255, 0, 255},   {255, 0, 0},   {0, 0, 255},   {0, 0, 0}};
	for (int i = 0; i < 8; i++) c.rect(i * 120, 0, 120, 160, bars[i][0], bars[i][1], bars[i][2]);
	// 2. grey ramp y 160..223, hue sweep y 224..263
	for (int y = 160; y < 224; y++)
		for (int x = 0; x < W; x++) { const double v = x * 255.0 / (W - 1); c.set(x, y, v, v, v); }
	for (int y = 224; y < 264; y++)
		for (int x = 0; x < W; x++) { double r, g, b; hue(x * 360.0 / W, r, g, b); c.set(x, y, r, g, b); }
	// 3. vertical line gratings, periods 2, 3, 4, 6, 8, 12 px, y 280..343, x 0..623 (104 px each)
	const int per[6] = {2, 3, 4, 6, 8, 12};
	for (int i = 0; i < 6; i++)
		for (int y = 280; y < 344; y++)
			for (int x = i * 104; x < i * 104 + 104; x++) {
				const double v = (x % per[i]) * 2 < per[i] ? 235 : 20;
				c.set(x, y, v, v, v);
			}
	// 4. zone plate 288x288 at (656, 280): cos(pi*r^2/288), local frequency 0 .. ~0.5 cycle/px at the rim
	for (int y = 0; y < 288; y++)
		for (int x = 0; x < 288; x++) {
			const double dx = x - 143.5, dy = y - 143.5, r2 = dx * dx + dy * dy;
			const double v = 128 + 110 * std::cos(PI * r2 / 288.0);
			c.set(656 + x, 280 + y, v, v, v);
		}
	// 5. frame counter, 5 digits of 80x136, on a black panel
	c.rect(16, 360, 5 * 100 + 16, 168, 0, 0, 0);
	number(c, 32, 376, 80, 136, 16, n % 100000u, 5, 255, 255, 255);
	// 6. bouncing box, 96x96, y 600..695, 8 px/frame, colour from the hue wheel
	const int span = W - 96, pos = int((n * 8u) % uint32_t(2 * span));
	const int bx = pos < span ? pos : 2 * span - pos;
	double r, g, b;
	hue(double(n % 360u) * 3.0, r, g, b);
	c.rect(bx, 600, 96, 96, r, g, b);
	c.rect(bx + 32, 632, 32, 32, 255, 255, 255);
	// 7. small static frame marker so a frozen picture is visible: a 16x16 square stepping along y 712..719
	c.rect(int((n % 60u) * 16u), 704, 16, 16, 255, 255, 255);
}

void hdz_testcard(uint32_t n, hdz_frame& out) {
	std::vector<uint8_t> rgb;
	hdz_testcard_rgb(n, rgb);
	hdz_rgb_to_frame(rgb.data(), W, H, out);
}

const char* synth_name(synth s) {
	switch (s) {
	case synth::fpv_scene: return "fpv_scene";
	case synth::fractal: return "fractal";
	case synth::shapes: return "shapes";
	case synth::gradients: return "gradients";
	case synth::white_noise: return "white_noise";
	}
	return "?";
}

void hdz_synth_rgb(synth s, uint32_t seed, std::vector<uint8_t>& rgb) {
	canvas c(rgb);
	switch (s) {
	case synth::fpv_scene: {
		// tilted horizon, sky gradient with cloud noise, textured ground whose texture scale grows towards the
		// camera, a road, dark tree blobs on the horizon.
		const double tilt = (urand(seed, 1, 0, 0) - 0.5) * 0.3, hy = 250 + 80 * urand(seed, 2, 0, 0);
		for (int y = 0; y < H; y++)
			for (int x = 0; x < W; x++) {
				const double hor = hy + tilt * (x - W / 2);
				if (y < hor) {
					const double t = y / std::max(1.0, hor);
					const double cl = std::max(0.0, fractal(seed, 0, x, y * 2.0, 256, 1.0));
					c.set(x, y, 90 + 110 * t + 120 * cl, 140 + 80 * t + 100 * cl, 230 + 15 * t + 20 * cl);
				} else {
					const double d = (y - hor) + 8;                 // distance below horizon
					const double sx = (x - W / 2) * 120.0 / d, sy = 12000.0 / d;   // ground-plane coordinates
					const double n1 = fractal(seed, 1, sx + 5000, sy, 128, 0.9);
					const double n2 = fractal(seed, 2, sx * 4 + 9000, sy * 4, 64, 0.8);
					double r = 95 + 60 * n1 + 25 * n2, g = 120 + 55 * n1 + 30 * n2, b = 55 + 30 * n1;
					const double road = std::fabs(sx - 40 * std::sin(sy / 300.0)) ;
					if (road < 60) { const double v = 150 + 25 * n2; r = v; g = v; b = v - 5; }
					if (road > 56 && road < 60) { r = g = b = 235; }
					c.set(x, y, r, g, b);
				}
			}
		for (int i = 0; i < 40; i++) {   // trees on the horizon
			const double tx = urand(seed, 3, i, 0) * W, ts = 10 + 30 * urand(seed, 4, i, 0);
			const double ty = hy + tilt * (tx - W / 2);
			for (int y = int(ty - 2.5 * ts); y < int(ty + 4); y++)
				for (int x = int(tx - ts); x < int(tx + ts); x++) {
					const double dx = (x - tx) / ts, dy = (ty - y) / (2.5 * ts);
					if (std::fabs(dx) < 1 - dy) {
						const double v = fractal(seed, 5, x * 3, y * 3, 16, 0.5);
						c.set(x, y, 30 + 20 * v, 70 + 30 * v, 35 + 15 * v);
					}
				}
		}
		// OSD: white digits with a black outline in two corners
		number(c, 24, 24, 24, 40, 6, (seed * 7919u) % 1000u, 3, 255, 255, 255);
		number(c, W - 140, H - 70, 24, 40, 6, (seed * 104729u) % 10000u, 4, 255, 255, 255);
		break;
	}
	case synth::fractal:
		for (int y = 0; y < H; y++)
			for (int x = 0; x < W; x++) {
				const double l = fractal(seed, 0, x, y, 256, 1.0), a = fractal(seed, 1, x, y, 256, 1.2);
				const double bb = fractal(seed, 2, x, y, 256, 1.2);
				c.set(x, y, 128 + 100 * l + 50 * a, 128 + 100 * l - 30 * a - 20 * bb, 128 + 100 * l + 50 * bb);
			}
		break;
	case synth::shapes: {
		for (int y = 0; y < H; y++)
			for (int x = 0; x < W; x++) c.set(x, y, 40 + 0.15 * x, 60 + 0.2 * y, 120);
		for (int i = 0; i < 70; i++) {
			const double r = 255 * urand(seed, 10, i, 0), g = 255 * urand(seed, 11, i, 0), b = 255 * urand(seed, 12, i, 0);
			const int cx = int(W * urand(seed, 13, i, 0)), cy = int(H * urand(seed, 14, i, 0));
			const int sz = 8 + int(140 * urand(seed, 15, i, 0) * urand(seed, 16, i, 0));
			const int kind = int(4 * urand(seed, 17, i, 0));
			if (kind == 0) c.rect(cx - sz, cy - sz / 2, 2 * sz, sz, r, g, b);
			else if (kind == 1) {
				for (int y = cy - sz; y <= cy + sz; y++)
					for (int x = cx - sz; x <= cx + sz; x++)
						if ((x - cx) * (x - cx) + (y - cy) * (y - cy) <= sz * sz) c.set(x, y, r, g, b);
			} else if (kind == 2) {   // thick line at an angle
				const double a = PI * urand(seed, 18, i, 0), ca = std::cos(a), sa = std::sin(a);
				for (int t = -3 * sz; t <= 3 * sz; t++)
					for (int k = -2; k <= 2; k++) c.set(int(cx + t * ca - k * sa), int(cy + t * sa + k * ca), r, g, b);
			} else {
				number(c, cx, cy, 12 + sz / 4, 20 + sz / 2, 3 + sz / 30, uint32_t(i * 37 + seed), 3, r, g, b);
			}
		}
		break;
	}
	case synth::gradients: {
		const double ox = W * urand(seed, 20, 0, 0), oy = H * urand(seed, 21, 0, 0);
		for (int y = 0; y < H; y++)
			for (int x = 0; x < W; x++) {
				const double rr = std::hypot(x - ox, y - oy) / 900.0;
				c.set(x, y, 255 * x / double(W), 255 * (1 - rr), 128 + 120 * std::sin(2 * PI * (x + y) / 1400.0 + seed));
			}
		break;
	}
	case synth::white_noise:
		for (int y = 0; y < H; y++)
			for (int x = 0; x < W; x++)
				c.set(x, y, 256 * urand(seed, 30, x, y), 256 * urand(seed, 31, x, y), 256 * urand(seed, 32, x, y));
		break;
	}
}

void hdz_synth(synth s, uint32_t seed, hdz_frame& out) {
	std::vector<uint8_t> rgb;
	hdz_synth_rgb(s, seed, rgb);
	hdz_rgb_to_frame(rgb.data(), W, H, out);
}

} // namespace hdz
