// SPDX-License-Identifier: MPL-2.0
// hdzd/model: AcqFx, the fixed-point / VSPA-numerics acquisition of HDZ-B (ACQ + SEARCH of hdz_rx.cpp),
// one step per symbol period, exactly as vspa/kernels/acq/src/hdz_acq.c runs it. Contract and numerics:
// vspa/kernels/acq/src/hdz_acq.h.
//
//   AGC     per step: decimate 33 lines (vendor decimator_2x_x32hf, taps = tz(G hb54)), p = sum |x|^2 (vendor
//           dot_prod_line), integer log2 -> gain index k (G = 2^(k/16)), dead band +-1 step, step <= x4
//   CPACC   32 steps: P = conj(x[n]) x[n+1024] (cmad, half_fixed), A[n mod 1056] += P/4 (rmad/rmac, half_fixed),
//           samples in a 36-line ring (11 decimator chunks of 3 lines, no copy; the chunks may sit in separate buffers)
//   EVAL    one call after the 32nd CPACC step (no ring access): 5 in-place doubling passes M = mean_32(A),
//           metric |M|^2 (cmad), argmax = first maximum (AU extrema engine, half lines), phi = atan2 M (vendor atan2,
//           Q15 of pi), f = phi << 6
//   SEARCH  8 steps: window at (T + 24) & ~15 (decimated 32 lines), mixerc (PhaseIn = w, FreqIn = f), FFT sc128
//           (bitrev), packed energy E (16 lines: line j re = |Y_j|^2, im = |Y_j+16|^2, cmad, half_fixed), 32 line sums
//           (dot_prod_line) -> int, rotated by the symbol count into T[8][4]
//   DECIDE  two calls: continual-pilot energies from E (VCPU, 2 x 17 x 12 loads),
//           score(d, h) = C(d) + T[bitrev3((4+d)&7)][(h + floor((4+d)/8)) & 3], first maximum -> handover (TRACK
//           starts at the symbol after the DECIDE period: t = T0 + 9 * 1056).
//
// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
#pragma once

#include "hdz_rx.h"
#include "hdz_vspa.h"

#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <vector>

namespace hdz {

struct AcqOut {
	uint32_t t_int = 0, t_frac = 0;   // CP start of the first TRACK symbol, 27 MS/s stream index (decimator: n <-> x54[2n])
	uint32_t f = 0;                   // mixer FreqIn, Q32 cycles per sample (fractional + integer CFO)
	uint32_t p0 = 0;                  // pilot phase of that symbol
	int32_t gain_k = 0;               // G = 2^(k/16), frozen
	int32_t d = 0, h = 0;             // integer CFO (carriers), phase hypothesis
	int32_t tpk = 0;                  // CP-metric peak lane (0..1055)
	int32_t phi_q15 = 0;              // CP correlation angle
};

// Per-step trace for the ISS twin (kernels/acq/tests): what each kernel produced.
struct AcqTrace {
	int phase = 0;                                // phase of the step just run (AcqFx::AGC ...)
	uint32_t p_bits = 0;                          // AGC: dot_prod power (float bits)
	int32_t k = 0;                                // gain index after the step
	std::vector<uint32_t> dec;                    // decimated words of this step (1056 or 1024)
	std::vector<uint32_t> A, M, metric;           // EVAL step: A before the passes (34 lines), M, metric
	std::vector<uint32_t> mix, Y, E;              // SEARCH: mixer out, FFT out (bitrev), packed energy (16 lines)
	std::vector<uint32_t> lsum;                   // SEARCH: 32 line sums (float bits)
	std::array<std::array<int32_t, 4>, 8> T{};    // SEARCH accumulators after the step
	std::array<int32_t, 17> C{};                  // DECIDE steps: continual energies (partial after the first)
};

class AcqFx {
public:
	static constexpr int RING_LINES = 36, A_LINES = 34, AGC_MAX = 16;
	enum { AGC = 0, CPACC = 1, EVAL = 2, SEARCH = 3, DECIDE = 4, DONE = 5 };
	static constexpr int KMIN = -64, KMAX = 96, TGT5 = 193;    // G in [1/16, 64]; 32 log2(1056 (1/4)^2)
	explicit AcqFx(int search_syms = 8, bool agc = true, int cpacc_syms = 32);
	// start at 27 MS/s stream index n27 (multiple of 16); k = current gain index (kept across re-acquisitions)
	void init(uint64_t n27, int32_t k);
	// 54 MS/s stream index (exclusive) the next step reads up to
	uint64_t need() const;
	// one step; x54(i) returns the Q15 54 MS/s sample at absolute index i (decim2 = false: the 27 MS/s sample)
	// returns true on handover (out filled)
	bool step(const std::function<vspa::cq(uint64_t)> &x54, AcqOut &out, AcqTrace *tr = nullptr);
	int32_t gain_k() const { return k_; }
	int phase() const { return ph_; }
	uint64_t steps() const { return nstep_; }

	// ---- the kernels' models (also used by the ISS twin) ----
	static float gain(int32_t k);                                    // 2^(k/16), float32 (table mantissa + exponent)
	static std::vector<float> taps(int32_t k);                       // float32(G hb54[i]) (VCPU soft float, RN)
	// decimate nl lines (32 outputs each) starting at 27 MS/s index a: out[j] = sum_k h[k] x54[2(a+j) - k]
	static void decim(const std::vector<float> &taps, const std::function<vspa::cq(uint64_t)> &x54, uint64_t a, int nl,
	                  vspa::cq *out);
	static vspa::cq dot_line(const vspa::cq *x, const vspa::cq *y, int nlines);   // vendor dot_prod_line (sum conj(x) y)
	static int32_t agc_dk(uint32_t pbits);                           // gain change in 1/16 octaves (before the dead band)
	static int32_t f2i15(uint32_t fbits);                            // floor(f 2^15) for f >= 0, saturating at 2^30
	static void cp_update(const vspa::cq *prev_l1, const vspa::cq *cur_l0, vspa::cq *A, int nlines);   // nlines lines
	static void cp_eval(vspa::cq *A, vspa::cq *metric);              // in place: A (34 lines) -> M (33 lines + wrap)
	static int argmax_xtrm(const vspa::cq *metric, int nlines);      // first maximum of |Re| (extrema engine, see .cpp)
	// packed energy, 16 lines: E[j].re += |Y line j|^2, E[j].im += |Y line j+16|^2 (see .cpp)
	static void energy(const vspa::cq *Y, vspa::cq *E);
	static int32_t e_bin(const vspa::cq *E, uint32_t p);             // |energy| of bitrev position p, Q15 LSB

private:
	int S_;                       // search symbols
	int NA_;                      // CPACC symbols
	bool agc_;                    // 54 MS/s path (decimator + AGC); false: 27 MS/s input taken as is
	int ph_ = 0;                  // AGC .. DONE
	int sub_ = 0;                 // DECIDE: first or second half
	uint64_t a_ = 0;              // 27 MS/s index of the next block (AGC/CPACC)
	uint64_t nstep_ = 0;          // steps since init
	int32_t k_ = 0;
	int nagc_ = 0, nacc_ = 0, ns_ = 0;
	uint32_t blk_ = 0;            // block count since init (ring slot = 33 blk mod 36)
	std::vector<float> taps_;
	std::vector<vspa::cq> ring_, A_, B1_, B2_, E_;
	int32_t tpk_ = 0, phq_ = 0;
	uint32_t ffrac_ = 0;
	uint64_t T0_ = 0, w0_ = 0;    // first SEARCH symbol CP start / window
	std::array<std::array<int32_t, 4>, 8> Tacc_{};
	std::array<int32_t, 17> C_{};
	void set_gain(int32_t k);
};

// Receiver with the fixed-point acquisition in front of a TRACK receiver (float Rx or RxFx at 27 MS/s): AcqFx on
// the ADC stream (54 MS/s: decimator + AGC as on the VSPA), at handover the TRACK receiver is entered with
// (t, f, p0) and fed the decimated stream (frozen taps); on loss of lock (TRACK -> ACQ) AcqFx runs again.
struct AcqStats {
	uint64_t handovers = 0;
	double t_first_handover = -1;     // s of signal (27 MS/s index / 27e6) of the first TRACK symbol
	double t_first_lock = -1;         // s of signal at the first frame with info CRC ok
	AcqOut first;                     // first handover
	double f_hz = 0;                  // CFO at the first handover (Hz)
};

class RxAcqFx : public RxBase {
public:
	// fx_track: TRACK = model/RxFx (VSPA numerics) at 27 MS/s, else the float Rx. in_fs: 54e6 or 27e6.
	RxAcqFx(const RxConfig &cfg, bool fx_track, double in_fs, std::shared_ptr<AcqStats> st);
	~RxAcqFx() override;
	void push(const int16_t *iq, size_t n) override;
	void push(const cf *x, size_t n) override;
	const RxStats &stats() const override;
	double input_fs() const override { return in_fs_; }
	// host-assisted acquisition instead of AcqFx in the loop (54 MS/s only): collect dump_ms of input, run
	// acq_from_dump on it, enter TRACK at acq_advance(t_min = dump end + latency_ms), as the image's INJECT path; on
	// loss of lock the next dump starts where TRACK stopped
	void host_assist(double dump_ms, double latency_ms);

private:
	struct Impl;
	std::unique_ptr<Impl> m_;
	double in_fs_;
	void feed(const vspa::cq *x, size_t n);
};

// ---- host-assisted acquisition ----
// The VSPA's acquisition run on the host over a raw ADC dump: AcqFx (bit-exact VSPA numerics, 54 MS/s with
// decimator + AGC) from the start of the dump and, if the dump is long enough, once more from its middle (gain kept):
// two handovers give the symbol period in RX samples (sample clock offset), which acq_advance needs to place the
// TRACK start far behind the dump (host latency). Units = the image's inj_* words / hdz_init():
//   t_int  27 MS/s stream index of the CP start of the TRACK symbol (absolute: the image's stream index 0 = first
//          sample after the FIFO enable; 54 MS/s index = 2 t_int), mod 2^32
//   t_frac fractional part of t, Q32
//   f      mixer FreqIn, Q32 turns per 27 MS/s sample (fractional + integer CFO)
//   p0     pilot phase of that symbol (0..3)
//   gain_k AGC gain index of the dump (taps = AcqFx::taps(k): the decimator taps the VSPA must use, G = 2^(k/16))
struct HostAcq {
	bool ok = false;                  // at least one handover in the dump
	AcqOut out;                       // the later handover (second if drift_ok, else first)
	uint64_t t27 = 0;                 // its t_int, 64 bit
	bool drift_ok = false;            // two handovers >= 128 symbols apart (dump >= ~8 ms), same grid, p0 and d
	double sym27 = 1056;              // symbol period in 27 MS/s RX samples, 1056 (1 + SFO); 1056 unless drift_ok
	uint64_t t27_first = 0;           // t of the first handover (diagnostics)
	int handovers = 0;
};
// iq: cs16 (I, Q interleaved, as the ADC / AXIQ ring delivers them), n54 complex samples at 54 MS/s; iq[0] is
// absolute 54 MS/s stream index s0. k0: start gain index (0 at power-up, the last gain_k otherwise). dc: subtract
// the dump mean first (the RFNM RX DC spur; the VSPA does not, so gain_k then differs from what its AGC would pick).
HostAcq acq_from_dump(const int16_t *iq, size_t n54, uint64_t s0, int32_t k0 = 0, int search_syms = 8, bool dc = false);
// the handover moved to the first symbol start at or after 27 MS/s index t_min (t += m sym27, p0 += m; f, k
// unchanged): the VSPA must get a TRACK start it has not read yet. t27 (optional): the 64-bit t_int.
AcqOut acq_advance(const HostAcq &h, uint64_t t_min, uint64_t *t27 = nullptr);

// Float reference with the same probes (TRACK entry time, first locked frame): plain Rx / RxFx.
std::unique_ptr<RxBase> make_acq_probe(const RxConfig &cfg, bool fx_track, double in_fs, std::shared_ptr<AcqStats> st);

}  // namespace hdz
