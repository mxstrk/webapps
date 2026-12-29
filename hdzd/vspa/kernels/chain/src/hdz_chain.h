// SPDX-License-Identifier: MPL-2.0
// HDZ-B per-symbol TRACK chain on the VSPA (SPEC.md §8 TRACK, host reference hdz_rx.cpp track_symbol S1..S7).
#ifndef HDZ_CHAIN_H
#define HDZ_CHAIN_H
#include <stdint.h>
#include <vspa/intrinsics.h>

#define HDZ_NCP_PIL 24

// loop + reference state (VCPU, per symbol, 32-bit integer only). t = t_int + t_frac 2^-32 samples (27 MS/s,
// absolute stream index), f and dlt in Q32 turns (f per sample = the mixerc FreqIn, dlt = common phase still to apply
// after the mixer), eps in Q32 (dimensionless SFO, |eps| < 2^21), et_q16 = timing error in samples Q16 (|et| < 1).
typedef struct {
    uint32_t t_int, t_frac;
    int32_t eps;
    uint32_t f;
    uint32_t dlt;
    uint32_t sym;            // TRACK symbol count
    uint32_t p;              // pilot phase of this symbol
    uint32_t r_ok;           // continual-pilot references initialised
    uint32_t h_ok;           // bit p set: comb phase p initialised
    int32_t phi_q15;         // last CPE (Q15 of pi)
    int32_t slope_q32;       // last timing slope (turns per carrier, Q32)
    int32_t et_q16;          // last timing error (samples, Q16)
    uint32_t w;              // last window start
    uint32_t decided;        // last symbol produced decisions
} hdz_state_t;

void hdz_init(hdz_state_t *s, uint32_t t_int, uint32_t t_frac, uint32_t f, uint32_t p0);
// one TRACK symbol: ring = 54 MS/s AXIQ ring (ring_w words, multiple of 32), stream index 0 at ring word 0.
// rec: 132 words (16 B header + 512 B decisions) written when decisions are available.
void hdz_track(hdz_state_t *s, const uint32_t *ring, uint32_t ring_w, uint32_t *rec);
// Stream-index rebase between two hdz_track calls: t -= n (27 MS/s samples) with the phase kept exact (results equal
// up to mixer-LUT LSBs; needed only before t_int passes 2^32, i.e. once per 159 s; ring index = 2 (a27 mod ring_w/2)). n must be a multiple of 16 and 2 n a multiple of ring_w (the ring index is (2 w) mod ring_w),
// e.g. n = k * 1536 for ring_w = 3072. The caller shifts its own 54 MS/s write index by 2 n.
void hdz_rebase(hdz_state_t *s, uint32_t n);
// Chain buffers the image may use between two hdz_track calls (dead there, vector aligned): hdz_dbuf (1056 words),
// hdz_u (256 words) and hdz_work (1024 words) = one array hdz_uw, hdz_u directly before hdz_work. Use these names
// from this header (no own extern declarations of hdz_u / hdz_work: they are not separate objects).
extern _VSPA_VECTOR_ALIGN uint32_t hdz_dbuf[33 * 32];
extern _VSPA_VECTOR_ALIGN uint32_t hdz_uw[8 * 32 + 32 * 32];
#define hdz_u    (hdz_uw)
#define hdz_work (hdz_uw + 8 * 32)
// Pump hook (image): with -DHDZ_YIELD, hdz_track calls hdz_yield() at 4 points (after S1 decimation, after S2, after
// S5, before S7) so that no stretch between calls exceeds ~2.4 k ISS cycles. hdz_yield must be VCPU only: no AU
// instruction or mode/VRA change, no access to hdz_dbuf/hdz_work/hdz_u/hdz_qbr or the chain's other buffers.
void hdz_yield(void);

// old-design AU helpers (hdz_au.c, unit tests only; not linked by the chain), all hfx unless noted
void hdz_cmulc(const uint32_t *a, const uint32_t *b, uint32_t *z, int nlines);
void hdz_axpby(const uint32_t *A, const uint32_t *B, const float *w, uint32_t *out, int nlines);
void hdz_sscale(uint32_t *x, const float *w, int nlines);
void hdz_gcmul(const uint32_t *hi, const uint32_t *t, uint32_t *out, int nlines);
void hdz_interp_t(const uint32_t *const *gp, const uint32_t *const *gc, const uint32_t *const *gn, const float *w,
                  uint32_t *g);
// model-v3 per-line AU kernels (hdz_au3.c): r_smad semantics, single = 16 complex float32 per line
void hdz_hh2s(const uint32_t *a, const uint32_t *b, uint32_t *out);
void hdz_sh2s(const uint32_t *s, const uint32_t *h, uint32_t *out);
void hdz_ssc2s(const uint32_t *a, const uint32_t *b, uint32_t *out);
void hdz_rmul(const uint32_t *w, const uint32_t *x, uint32_t *out);
void hdz_iir(uint32_t *st, const uint32_t *v, const float *ka);
void hdz_s2h(const uint32_t *x, uint32_t *out, const float *ka);
void hdz_csum24(const uint32_t *z, uint32_t *out, const uint32_t *one);
void hdz_wmul(const uint32_t *w, const uint32_t *x, uint32_t *out);
void hdz_sh2s_c4(const uint32_t *s, const uint32_t *cl, uint32_t *out);
// assembly
void hdz_br128(uint32_t *dst, const uint32_t *src);
void hdz_perm32(uint32_t *dst, uint32_t *tmp, const uint32_t *src, uint32_t pre);
// generated straight-line kernels (gen_sx.py -> hdz_stream.sx)
void hdz_interp_sx(uint32_t *g, uint32_t *ext, const float *w);
void hdz_eq_sx(uint32_t *z, const uint32_t *y, const uint32_t *g);
void hdz_cint_sx(uint32_t *h, uint32_t *hq6, uint32_t *unused, const uint32_t *qcbr, const uint32_t *cw, uint32_t *pl);
void hdz_ymul8_sx(uint32_t *z, const uint32_t *y, const uint32_t *g);
void hdz_cinta_sx(uint32_t *h, uint32_t *hq6, uint32_t *unused, const uint32_t *qbr, const uint32_t *cw, uint32_t *pl);
void hdz_cintb_sx(uint32_t *h4, uint32_t *hq6, uint32_t *unused, const uint32_t *qbr, const uint32_t *cw, uint32_t *pl);
void hdz_consts(uint32_t *one, uint32_t *onel, uint32_t *ka16, uint32_t *ka4);
void hdz_copy2(uint32_t *d, const uint32_t *s);

#ifdef HDZ_PROFILE
extern int32_t hdz_prof[16];
#endif
#endif
