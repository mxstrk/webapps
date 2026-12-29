// SPDX-License-Identifier: MPL-2.0
// hdzd: resamplers (see hdz_resample.h)
// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
#include "hdz_resample.h"

#include <algorithm>
#include <cmath>
#include <numeric>

namespace hdz {

static double bessel_i0(double x) {
	double s = 1, t = 1;
	for (int k = 1; k < 60; k++) {
		t *= (x / (2 * k)) * (x / (2 * k));
		s += t;
		if (t < 1e-17 * s) break;
	}
	return s;
}

static double kaiser_beta(double a) {
	if (a > 50) return 0.1102 * (a - 8.7);
	if (a > 21) return 0.5842 * std::pow(a - 21, 0.4) + 0.07886 * (a - 21);
	return 0;
}

std::vector<float> Resampler::design(int L, int M, double fs_in, double pass_hz, double stop_hz, double atten_db) {
	const double fs_p = double(L) * fs_in;
	const double fc = 0.5 * (pass_hz + stop_hz);
	const double dw = 2 * M_PI * (stop_hz - pass_hz) / fs_p;
	int n = int(std::ceil((atten_db - 7.95) / (2.285 * dw))) + 1;
	int T = (n + L - 1) / L;
	int ntot = L * T;
	const double beta = kaiser_beta(atten_db), i0b = bessel_i0(beta);
	std::vector<float> h(ntot);
	const double c = (ntot - 1) / 2.0, x = 2 * fc / fs_p;
	for (int k = 0; k < ntot; k++) {
		double a = k - c;
		double s = a == 0 ? x : std::sin(M_PI * x * a) / (M_PI * a);
		double r = a / (c + 0.5);
		double w = bessel_i0(beta * std::sqrt(std::max(0.0, 1 - r * r))) / i0b;
		h[k] = float(s * w);
	}
	(void)M;
	return h;
}

Resampler::Resampler(int L, int M, const std::vector<float> &proto) : L_(L), M_(M) {
	T_ = int((proto.size() + L - 1) / L);
	double sum = std::accumulate(proto.begin(), proto.end(), 0.0);
	double g = sum != 0 ? L / sum : 1.0;
	hp_.assign(size_t(L) * T_, 0.f);
	for (int ph = 0; ph < L; ph++)
		for (int i = 0; i < T_; i++) {
			size_t k = size_t(ph) + size_t(i) * L;
			hp_[size_t(ph) * T_ + i] = k < proto.size() ? float(proto[k] * g) : 0.f;
		}
	reset();
}

void Resampler::reset() {
	buf_.assign(T_ - 1, cf(0, 0));
	base_ = T_ - 1;
	phase_ = 0;
}

void Resampler::process(const cf *in, size_t n, std::vector<cf> &out) {
	buf_.insert(buf_.end(), in, in + n);
	const long long sz = (long long)buf_.size();
	while (base_ < sz) {
		const cf *x = buf_.data() + base_;
		const float *h = hp_.data() + size_t(phase_) * T_;
		float re = 0, im = 0;
		for (int i = 0; i < T_; i++) {
			re += x[-i].real() * h[i];
			im += x[-i].imag() * h[i];
		}
		out.emplace_back(re, im);
		phase_ += M_;
		base_ += phase_ / L_;
		phase_ %= L_;
	}
	long long drop = std::min<long long>(base_ - (T_ - 1), sz);
	if (drop > 0) {
		buf_.erase(buf_.begin(), buf_.begin() + drop);
		base_ -= drop;
	}
}

// ---------------------------------------------------------------------------------------------
const std::vector<float> &hb54_taps() {
	static const std::vector<float> t = {
	-5.477424245e-03f, 1.131972240e-04f, 1.153341681e-02f, 7.728521712e-03f,
	-1.074912492e-02f, -8.022695780e-03f, 1.847038232e-02f, 1.498737838e-02f,
	-2.566770650e-02f, -2.350997552e-02f, 3.879226744e-02f, 4.027877003e-02f,
	-6.375361234e-02f, -8.116783947e-02f, 1.501106620e-01f, 4.363337755e-01f,
	4.363337755e-01f, 1.501106620e-01f, -8.116783947e-02f, -6.375361234e-02f,
	4.027877003e-02f, 3.879226744e-02f, -2.350997552e-02f, -2.566770650e-02f,
	1.498737838e-02f, 1.847038232e-02f, -8.022695780e-03f, -1.074912492e-02f,
	7.728521712e-03f, 1.153341681e-02f, 1.131972240e-04f, -5.477424245e-03f};
	return t;
}

// ---------------------------------------------------------------------------------------------
FracResampler::FracResampler(double ratio, double cutoff, int taps, int phases, double beta)
	: T_(taps), P_(phases), step_(1.0 / ratio) {
	tab_.resize(size_t(P_ + 1) * T_);
	const double i0b = bessel_i0(beta), half = T_ / 2.0;
	for (int j = 0; j <= P_; j++) {
		double mu = double(j) / P_;
		double sum = 0;
		for (int i = 0; i < T_; i++) {
			double a = (i - T_ / 2 + 1) - mu;
			double s = a == 0 ? 2 * cutoff : std::sin(2 * M_PI * cutoff * a) / (M_PI * a);
			double r = a / half;
			double w = std::fabs(r) >= 1 ? 0 : bessel_i0(beta * std::sqrt(1 - r * r)) / i0b;
			tab_[size_t(j) * T_ + i] = float(s * w);
			sum += s * w;
		}
		for (int i = 0; i < T_; i++) tab_[size_t(j) * T_ + i] = float(tab_[size_t(j) * T_ + i] / sum);
	}
	buf_.assign(T_ / 2 - 1, cf(0, 0));
	t_ = T_ / 2 - 1;
}

void FracResampler::process(const cf *in, size_t n, std::vector<cf> &out) {
	buf_.insert(buf_.end(), in, in + n);
	const long long sz = (long long)buf_.size();
	for (;;) {
		long long n0 = (long long)std::floor(t_);
		if (n0 + T_ / 2 >= sz) break;
		double mu = t_ - n0;
		double fp = mu * P_;
		int j = std::min(int(fp), P_ - 1);
		float f = float(fp - j);
		const float *h0 = tab_.data() + size_t(j) * T_, *h1 = h0 + T_;
		const cf *x = buf_.data() + (n0 - T_ / 2 + 1);
		float re = 0, im = 0;
		for (int i = 0; i < T_; i++) {
			float h = h0[i] + f * (h1[i] - h0[i]);
			re += x[i].real() * h;
			im += x[i].imag() * h;
		}
		out.emplace_back(re, im);
		t_ += step_;
	}
	long long drop = (long long)std::floor(t_) - (T_ / 2 - 1);
	drop = std::min(drop, sz);
	if (drop > 0) {
		buf_.erase(buf_.begin(), buf_.begin() + drop);
		t_ -= double(drop);
	}
}

}  // namespace hdz
