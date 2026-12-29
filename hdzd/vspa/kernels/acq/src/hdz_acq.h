// SPDX-License-Identifier: MPL-2.0
// HDZ-B acquisition on the VSPA (SPEC.md §8.1-8.2, host reference hdz_rx.cpp ACQ + SEARCH, model
// model/hdz_acq_fx.cpp AcqFx).
//
// hdz_acq_step() is called once per pass while the AXIQ write index has reached hdz_acq_need(). It returns 0 (more
// to do: waiting for data or work left in a call that reads no ring) until it returns 1 = handover with out filled;
// then hdz_init(&st, out.t_int, out.t_frac, out.f, out.p0) and hdz_track() per symbol. The decimator taps
// (DECIM_FLT_BUFF, 32 float32) carry the AGC gain and stay frozen after the handover.
//
// No static data: the state, the AU weight line and the constant tables live in the caller's `home` lines, all
// working buffers in the caller's x33 / z32 / e lines (they may alias the TRACK chain's buffers: ACQ and TRACK never
// run at the same time, but nothing else may write them between hdz_acq_step() calls).
#ifndef HDZ_ACQ_H
#define HDZ_ACQ_H
#include <stdint.h>

#ifndef HDZ_ACQ_SEARCH_SYMS
#define HDZ_ACQ_SEARCH_SYMS 8       // SEARCH symbols (the float reference: search_syms = 8)
#endif
#ifndef HDZ_ACQ_CPACC_SYMS
#define HDZ_ACQ_CPACC_SYMS 32       // CP-correlation averaging (the float reference: acq_syms = 32)
#endif
#define HDZ_ACQ_AGC_MAX 16
#define HDZ_ACQ_HOME_LINES 5        // home: 5 lines (640 B), line aligned

enum { HDZ_ACQ_AGC = 0, HDZ_ACQ_CPACC = 1, HDZ_ACQ_EVAL = 2, HDZ_ACQ_SEARCH = 3, HDZ_ACQ_DECIDE = 4, HDZ_ACQ_DONE = 5 };

// working memory, all line aligned (32 words = 128 B per line)
typedef struct {
    uint32_t *x33;                  // 33 lines contiguous (e.g. hdz_dbuf): A (CPACC/EVAL), decimated window + FFT out (SEARCH)
    uint32_t *z32;                  // 32 lines contiguous (e.g. hdz_work): ring lines 0..29 (CPACC), metric, mixer out
    uint32_t *e[2];                 // e[0]: 16 lines contiguous (ring lines 30..35 = lines 0..5, E); e[1] ignored (v3)
    uint32_t ne0;                   // ignored since v3 (was the split of E; the image's e[0] = hdz_u is contiguous)
    uint32_t *home;                 // HDZ_ACQ_HOME_LINES lines: hdz_acq_t (state + weights + tables)
} hdz_acq_mem_t;

typedef struct {
    uint32_t t_int, t_frac;         // CP start of the first TRACK symbol (27 MS/s stream index, n <-> 54 MS/s 2n)
    uint32_t f;                     // mixer FreqIn (Q32 cycles per sample): fractional + integer CFO
    uint32_t p0;                    // pilot phase of that symbol
    int32_t gain_k;                 // AGC gain index, G = 2^(k/16)
    int32_t d, h;                   // integer CFO (carriers), phase hypothesis of the first SEARCH symbol
    int32_t tpk;                    // CP metric peak (0..1055)
    int32_t phi_q15;                // CP correlation angle (Q15 of pi)
} hdz_acq_out_t;

// lives in home (line aligned: w is the AU weight line)
typedef struct {
    float w[4];                     // AU weights: 1, 1/4 (CP accumulation), 1/2, 1/2 (doubling passes)
    uint32_t mt[16];                // float32 bits of 2^(i/16)
    uint32_t lt5w[8];               // agc_dk table, 32 bytes
    uint32_t pad0[4];
    uint32_t hb54[16];              // hb54 taps 0..15, float32 bits (symmetric: tap 31 - i = tap i)
    uint32_t cpilw[6];              // continual pilot carriers 12..23, int16 (antisymmetric: carrier 11 - i = -(12 + i))
    uint32_t *x33, *z32, *e0;
    int (*fn[5])(void *, const uint32_t *, uint32_t, hdz_acq_out_t *);   // step function per phase AGC .. DECIDE
    uint32_t phase;                 // HDZ_ACQ_*
    uint32_t sub;                   // DECIDE: 0 or 1
    uint32_t a;                     // 27 MS/s index of the next AGC/CPACC block (multiple of 16)
    uint32_t blk;                   // ring block count (slot of line L = (33 blk + L) mod 36)
    int32_t k;                      // gain index
    uint32_t nagc, nacc, ns;
    int32_t tpk, phq;
    uint32_t ffrac;                 // fractional CFO, Q32 cycles per sample
    uint32_t t0, w0;                // first SEARCH symbol: CP start and window (w0 = (t0 + 24) & ~15)
    uint32_t p_bits;                // last AGC power (float bits), for the trace
    int32_t T[8][4];                // SEARCH: scattered-comb line energies, rotated by the symbol count
} hdz_acq_t;

// start (or restart) at 27 MS/s stream index n27 (rounded down to 16) with gain index k (0 at power-up, acq->k on
// re-acquisition); writes the state into m->home and the taps into DECIM_FLT_BUFF; returns the state
hdz_acq_t *hdz_acq_init(const hdz_acq_mem_t *m, uint32_t n27, int32_t k);
// 54 MS/s stream index (exclusive) the next call reads up to; it reads nothing below need - 2176
uint32_t hdz_acq_need(const hdz_acq_t *a);
// stream index rebase (before n27 reaches 2^31, where 2 n27 wraps): all absolute 27 MS/s indices of the state move
// down by d27 (need() by 2 d27); 2 d27 must be a multiple of ring_w, so ring positions and line alignment stay.
// Allowed between any two calls. SEARCH's mixer phase reference moves too, harmless: SEARCH keeps only |Y|^2.
void hdz_acq_rebase(hdz_acq_t *a, uint32_t d27);
// one call; ring = 54 MS/s AXIQ ring (ring_w words, multiple of 32), stream index 0 at ring word 0
int hdz_acq_step(hdz_acq_t *a, const uint32_t *ring, uint32_t ring_w, hdz_acq_out_t *out);

// AU kernels (hdz_acq.c), hfx = SM16 complex words, 32 per line, vector aligned unless noted; w = the weight line
// A += conj(prev) cur / 4 (first: A = conj(prev) cur / 4, A is not read)
void hdz_acq_cpup(const uint32_t *prev, const uint32_t *cur, uint32_t *A, const float *w, int first);
void hdz_acq_pass(uint32_t *S, int k, int nlines, const float *w);         // S[t] = S[t]/2 + S[t+k]/2 in place
void hdz_acq_pow(const uint32_t *x, uint32_t *z, int nlines);              // z = conj(x) x (hfx)
// packed energy, lines j0 .. j0+n-1: E[j].re += |Y_j|^2, E[j].im += |Y_j+16|^2 (J = line of (0, -32767));
// first: E is not read (starts at 0)
void hdz_acq_energy(const uint32_t *Y, uint32_t *E, const uint32_t *J, int j0, int n, int first);
uint32_t hdz_acq_argmax(const uint32_t *m, int nlines);                    // first max of Re (SM16)

#ifdef HDZ_ACQ_TRACE
void hdz_acq_trace(const char *tag, const uint32_t *v, int n);             // test hook
#endif
#endif
