// SPDX-License-Identifier: MPL-2.0
// HDZ-B acquisition on the VSPA (see hdz_acq.h). Bit-exact twin: model/hdz_acq_fx.cpp (AcqFx).
// Per-sample / per-bin arithmetic runs on the AU (vendor kernels + the C-intrinsic kernels below); the VCPU does
// per-call scalars: AGC, ring addressing, the 32 line-sum conversions, the 2 x 17 x 12 continual-pilot loads and the
// 68-hypothesis decision. No static data (state + tables in the caller's home lines), no floating point on the VCPU.
#include <stdint.h>
#include <stddef.h>
#include <vspa/intrinsics.h>
#include "vspa.h"
#include "vcpu.h"
#include "decimator.h"
#include "hdz_acq.h"
#include "hdz_acq_tab.h"

void hdz_fft1024_sc128(const void *pIn, void *pOut, const void *pBuff, unsigned int cbuffSize);
unsigned int mixerc_asm(void *py, void *px, void *px_cbuf_beg, uint32_t PhaseIn, int FreqIn, unsigned int L,
                        unsigned int sz_px_cbuf);
void dot_prod_line_x32chf_csp_asm(const void *inp1_p, const void *inp2_p, void *dot_prod_p, uint32_t num_lines);
void atan2_x64_chf_hf_asm(void *inp_p, void *out_p, uint32_t count);
extern uint32_t DECIM_FLT_BUFF[DECIM_FLT_LEN];      // the image's decimator taps (AGC gain folded in), writable

#ifdef HDZ_ACQ_TRACE
#define TRACE(tag, v, n) hdz_acq_trace(tag, (const uint32_t *)(v), n)
#else
#define TRACE(tag, v, n) do {} while (0)
#endif

#define RING_LINES 36               // decimated-line ring: lines 0..29 = z32 0..29, 30..35 = e0 0..5; 12 chunks of 3
#define TGT5 193                    // round(32 log2(1056 (1/4)^2)): decimator output at -12 dBFS
#define KMIN (-64)
#define KMAX 96
#define NOINL __attribute__((noinline))

typedef char hdz_acq_home_fits[(sizeof(hdz_acq_t) <= 32u * 4u * HDZ_ACQ_HOME_LINES) ? 1 : -1];

#define LT5(a, i) ((int32_t)(((a)->lt5w[(i) >> 2] >> (((i) & 3u) << 3)) & 0xFFu))


// ---------------------------------------------------------------------------------------------- AU kernels
// A += conj(prev) cur / 4 for one line: cmad S0conj (two half lines) -> P in R2 (hfx), then rmad 1.0 x A + rmac
// 1/4 x P (hdz_axpby order) -> hfx
void hdz_acq_cpup(const uint32_t *prev, const uint32_t *cur, uint32_t *A, const float *w, int first)
{
    __set_VRAincr(0, 0, 0, 0, 0);
    __set_prec(half_fixed, half_fixed, half_fixed, single, half_fixed);
    __set_Smode(S0conj, S0hlinecplx, S1hlinecplx, S2zeros);
    __set_VRAincr_rS0(_VRH);
    __set_VRAincr_rS1(_VRH);
    __set_VRAincr_rV(_VRH);
    __ld_Rx_mem(0, prev);
    __ld_Rx_mem(1, cur);
    __set_VRAptr_rS0(_VR0);
    __set_VRAptr_rS1(_VR1);
    __set_VRAptr_rV(_VR2);
    __rd_S0();
    __rd_S1();
    __rd_S2();
    __cmad();
    __wr(hlinecplx);
    __rd_S0();
    __rd_S1();
    __rd_S2();
    __cmad();
    __wr(hlinecplx);
    __set_VRAincr(0, 0, 0, 0, 0);
    __set_prec(single, half_fixed, half_fixed, single, half_fixed);
    __set_Smode(S0hword, S1straight, S2zeros);
    __ld_Rx_mem(6, w);
    if (first) {                    // A = 1/4 x P (S2 = zeros): the first CPACC call needs no cleared A
        __set_VRAptr_rS0(_VR6 + 2);
        __set_VRAptr_rS1(_VR2);
        __rd_S0();
        __rd_S1();
        __rd_S2();
        __rmad();
    } else {
        __ld_Rx_mem(3, A);
        __set_VRAptr_rS0(_VR6);
        __set_VRAptr_rS1(_VR3);
        __rd_S0();
        __rd_S1();
        __rd_S2();
        __rmad();
        __set_VRAptr_rS0(_VR6 + 2);
        __set_VRAptr_rS1(_VR2);
        __rd_S0();
        __rd_S1();
        __rmac();
    }
    __set_VRAptr_rV(_VR4);
    __wr(straight);
    __set_VRAptr_rSt(4);
    __st_vec(A);
}

// one doubling pass in place: S[t] = S[t]/2 + S[t+k]/2 (rmad + rmac, hfx; weights = words 2, 3 of w), line
// l reads lines l, l+1 (unaligned) before it is written
void hdz_acq_pass(uint32_t *S, int k, int nlines, const float *w)
{
    int l;
    __set_VRAincr(0, 0, 0, 0, 0);
    __set_prec(single, half_fixed, half_fixed, single, half_fixed);
    __set_Smode(S0hword, S1straight, S2zeros);
    __ld_Rx_mem(6, w);
    __set_VRAptr_rV(_VR2);
    __set_VRAptr_rSt(2);
    for (l = 0; l < nlines; l++) {
        uint32_t *q = S + 32 * l + k;
        __ld_Rx_mem(0, S + 32 * l);
        __ld_Rx_mem_unaligned(1, q);
        __set_VRAptr_rS0(_VR6 + 4);
        __set_VRAptr_rS1(_VR0);
        __rd_S0();
        __rd_S1();
        __rd_S2();
        __rmad();
        __set_VRAptr_rS0(_VR6 + 6);
        __set_VRAptr_rS1(_VR1);
        __rd_S0();
        __rd_S1();
        __rmac();
        __wr(straight);
        __st_vec(S + 32 * l);
    }
}

// z = conj(x) x (hfx), the CP metric |M|^2 in the real halfwords
void hdz_acq_pow(const uint32_t *x, uint32_t *z, int nlines)
{
    int k;
    __set_VRAincr(0, 0, 0, 0, 0);
    __set_prec(half_fixed, half_fixed, half_fixed, single, half_fixed);
    __set_Smode(S0conj, S0hlinecplx, S1hlinecplx, S2zeros);
    __set_VRAincr_rS0(_VRH);
    __set_VRAincr_rS1(_VRH);
    __set_VRAincr_rV(_VRH);
    for (k = 0; k < nlines; k++) {
        __ld_Rx_mem(0, x + 32 * k);
        __set_VRAptr_rS0(_VR0);
        __set_VRAptr_rS1(_VR0);
        __set_VRAptr_rV(_VR2);
        __rd_S0();
        __rd_S1();
        __rd_S2();
        __cmad();
        __wr(hlinecplx);
        __rd_S0();
        __rd_S1();
        __rd_S2();
        __cmad();
        __wr(hlinecplx);
        __set_VRAptr_rSt(2);
        __st_vec(z + 32 * k);
    }
}

// packed energy (the image has no room for 32 energy lines), per line j = j0 .. j0 + n - 1, E line j - j0:
//   R2 = V = conj(Y_j+16) Y_j+16 (cmad, hfx)
//   R4 = conj(Y_j) Y_j + E + conj(J) V (cmad, cmac, hfx; J = (0, -32767/32768): conj(J) V = j 0.99997 V)
// -> E.re += |Y_j|^2, E.im += |Y_j+16|^2 (exact while |Y|^2 < 0.5). Half lines by explicit register pointers.
#define HDZ_EN_HALF(H)                                                \
    do {                                                              \
        __set_VRAptr_rS0(_VR0 + 32 * (H));                            \
        __set_VRAptr_rS1(_VR0 + 32 * (H));                            \
        __set_VRAptr_rS2(_VR3 + 32 * (H));                            \
        __rd_S0();                                                    \
        __rd_S1();                                                    \
        __rd_S2();                                                    \
        __cmad();                                                     \
        __set_VRAptr_rS0(_VR5 + 32 * (H));                            \
        __set_VRAptr_rS1(_VR2 + 32 * (H));                            \
        __rd_S0();                                                    \
        __rd_S1();                                                    \
        __cmac();                                                     \
        __set_VRAptr_rV(_VR4 + 32 * (H));                             \
        __wr(hlinecplx);                                              \
    } while (0)
#define HDZ_EN_V(H)                                                   \
    do {                                                              \
        __set_VRAptr_rS0(_VR1 + 32 * (H));                            \
        __set_VRAptr_rS1(_VR1 + 32 * (H));                            \
        __set_VRAptr_rV(_VR2 + 32 * (H));                             \
        __rd_S0();                                                    \
        __rd_S1();                                                    \
        __rd_S2();                                                    \
        __cmad();                                                     \
        __wr(hlinecplx);                                              \
    } while (0)
void hdz_acq_energy(const uint32_t *Y, uint32_t *E, const uint32_t *J, int j0, int n, int first)
{
    int j;
    __set_VRAincr(0, 0, 0, 0, 0);
    __set_prec(half_fixed, half_fixed, half_fixed, single, half_fixed);
    __ld_Rx_mem(5, J);
    for (j = j0; j < j0 + n; j++) {
        __ld_Rx_mem(0, Y + 32 * j);
        __ld_Rx_mem(1, Y + 32 * (j + 16));
        __set_Smode(S0conj, S0hlinecplx, S1hlinecplx, S2zeros);
        HDZ_EN_V(0);
        HDZ_EN_V(1);
        if (first) {                // first SEARCH call: E = 0 + ... (S2 = zeros), no cleared E needed
            __set_Smode(S0conj, S0hlinecplx, S1hlinecplx, S2zeros);
        } else {
            __ld_Rx_mem(3, E + 32 * (j - j0));
            __set_Smode(S0conj, S0hlinecplx, S1hlinecplx, S2hlinecplx);
        }
        HDZ_EN_HALF(0);
        HDZ_EN_HALF(1);
        __set_VRAptr_rSt(4);
        __st_vec(E + 32 * (j - j0));
    }
}

// argmax of the real halfwords (SM16 magnitude; the CP metric is >= 0) = the first maximum. Extrema engine on one
// half line (n = 32: 16 even candidates) at a time; it is exact only there (ISS probe/hdz_xtrm_probe3.c: n = 64
// skips the first half line, n = 512 skips the last one and reports t + 16). A tie inside a half line goes to the
// smallest index; the VCPU keeps the first half line on a tie. 66 searches for 33 lines.
#define HDZ_XTRM_HALF(PTR, idx)                                       \
    do {                                                              \
        __set_VRAincr_rS2(_VRH);                                      \
        __set_VRAptr_rS2(PTR);                                        \
        __set_xtrm(unsigned, max, even, index, 32);                   \
        idx = __xtrm_uint();                                          \
    } while (0)
uint32_t hdz_acq_argmax(const uint32_t *m, int nlines)
{
    int l;
    uint32_t best = 0, bv = 0, i0, i1, v0, v1;
    __set_VRAincr(0, 0, 0, 0, 0);
    for (l = 0; l < nlines; l++) {
        const uint32_t *p = m + 32 * l;
        __ld_Rx_mem(0, p);
        HDZ_XTRM_HALF(_VR0, i0);
        HDZ_XTRM_HALF(_VR0 + 32, i1);
        v0 = p[i0] & 0x7FFFu;
        v1 = p[16 + i1] & 0x7FFFu;
        if (l == 0 || v0 > bv) { bv = v0; best = 32u * (uint32_t)l + i0; }
        if (v1 > bv) { bv = v1; best = 32u * (uint32_t)l + 16u + i1; }
    }
    return best;
}

static NOINL void line_copy(uint32_t *dst, const uint32_t *src, uint32_t n)
{   // n lines
    __set_VRAincr(0, 0, 0, 0, 0);
    for (; n; n--, dst += 32, src += 32) {
        __ld_Rx_mem(0, src);
        __set_VRAptr_rSt(0);
        __st_vec(dst);
    }
}


// ---------------------------------------------------------------------------------------------- VCPU
// Control code, size first (PRAM): no floating point (no soft-float runtime), shared call sequences in non-inlined
// helpers, constant tables at half size (symmetries) and computed where cheap.

static uint32_t fmul_bits(uint32_t x, uint32_t y)
{   // float32 x * y for normal x, y and a normal product: IEEE round to nearest even with integers only (24 x 24
    // mantissa product in 12-bit halves). Equals the VCPU soft float / host float product bit for bit.
    const uint32_t ma = (x & 0x7FFFFFu) | 0x800000u, mb = (y & 0x7FFFFFu) | 0x800000u;
    const uint32_t ah = ma >> 12, al = ma & 0xFFFu, bh = mb >> 12, bl = mb & 0xFFFu, mid = ah * bl + al * bh;
    const uint32_t l0 = al * bl + ((mid & 0xFFFu) << 12), hi = ah * bh + (mid >> 12) + (l0 >> 24);
    const uint32_t c = hi >> 23, lo = l0 & 0xFFFFFFu;                 // c: product >= 2 (24-bit hi is normalised)
    const uint32_t m = (hi << (1u - c)) | (lo >> (23u + c)), r = (lo << (1u - c)) & 0xFFFFFFu;
    // round to nearest even: + 1 iff r > 1/2 or (r = 1/2 and m odd); a carry to 2^24 bumps the exponent by itself
    return ((x ^ y) & 0x80000000u) + ((x & 0x7F800000u) + (y & 0x7F800000u) - (127u << 23) + (c << 23) - (1u << 23)) +
           m + ((r + (m & 1u) + 0x7FFFFFu) >> 24);
}

static NOINL void set_taps(const hdz_acq_t *a, int32_t k)
{   // G = 2^(k/16): mantissa table + exponent add (exact); taps = float32(G hb54) (IEEE round to nearest), only when
    // k changes (<= HDZ_ACQ_AGC_MAX times per acquisition); hb54 is symmetric (16 stored taps)
    int i;
    const int32_t e = k >= 0 ? k >> 4 : -((-k + 15) >> 4);
    const uint32_t g = a->mt[k & 15] + ((uint32_t)e << 23);
    for (i = 0; i < 16; i++) DECIM_FLT_BUFF[i] = DECIM_FLT_BUFF[31 - i] = fmul_bits(g, a->hb54[i]);
    TRACE("TAPS", DECIM_FLT_BUFF, 32);
}

static int32_t agc_dk(const hdz_acq_t *a, uint32_t u)
{   // round(8 log2(p_tgt / p)) from the float bits: 1/16 octaves of amplitude
    const int32_t e = (int32_t)((u >> 23) & 0xFFu);
    int32_t v;
    if ((u >> 31) || e == 0) return 32;
    v = TGT5 - (32 * (e - 127) + LT5(a, (u >> 18) & 31u)) + 2;
    return v >= 0 ? v >> 2 : -((-v + 3) >> 2);
}

static int32_t f2i15(uint32_t u)
{   // floor(f 2^15), f >= 0
    const int32_t e = (int32_t)((u >> 23) & 0xFFu), sh = e - 135;
    const uint32_t m = (u & 0x7FFFFFu) | 0x800000u;
    if ((u >> 31) || e == 0 || sh <= -24) return 0;
    if (sh > 6) return 1 << 30;
    return sh >= 0 ? (int32_t)(m << sh) : (int32_t)(m >> -sh);
}

typedef int step_fn(void *, const uint32_t *, uint32_t, hdz_acq_out_t *);
static step_fn step_agc, step_cpacc, step_eval, step_search, step_decide;

hdz_acq_t *hdz_acq_init(const hdz_acq_mem_t *m, uint32_t n27, int32_t k)
{
    hdz_acq_t *a = (hdz_acq_t *)m->home;
    uint32_t *z = (uint32_t *)&a->phase, i;
    a->w[0] = 1.0f; a->w[1] = 0.25f; a->w[2] = 0.5f; a->w[3] = 0.5f;   // constant stores, no float arithmetic
    HDZ_ACQ_TAB_INIT(a);
    for (i = 0; i < (uint32_t)(sizeof(hdz_acq_t) - offsetof(hdz_acq_t, phase)) / 4u; i++) z[i] = 0;   // state, T = 0
    a->x33 = m->x33; a->z32 = m->z32; a->e0 = m->e[0];
    a->fn[0] = step_agc; a->fn[1] = step_cpacc; a->fn[2] = step_eval; a->fn[3] = step_search; a->fn[4] = step_decide;
    a->a = n27 & ~15u;
    a->k = k;
    set_taps(a, k);
    return a;
}

void hdz_acq_rebase(hdz_acq_t *a, uint32_t d27)
{   // a (AGC/CPACC block), t0 and w0 (SEARCH, handover) are the only absolute indices; blk is ring-relative
    a->a -= d27;
    a->t0 -= d27;
    a->w0 -= d27;
}

uint32_t hdz_acq_need(const hdz_acq_t *a)
{
    // EVAL and DECIDE read no ring: EVAL keeps the last CPACC need, DECIDE waits one more symbol period (ns = S)
    const uint32_t last = a->phase >= HDZ_ACQ_SEARCH ? a->w0 + 1056u * a->ns + 1023u
                        : a->phase == HDZ_ACQ_EVAL ? a->a - 1u : a->a + 1055u;
    return 2u * last + 1u;
}

static NOINL int32_t clampi(int32_t v, int32_t lo, int32_t hi) { return v < lo ? lo : v > hi ? hi : v; }

static NOINL uint32_t *rl(const hdz_acq_t *a, uint32_t i)
{   // ring slot i (0..71, taken mod 36): slots 0..29 = z32, 30..35 = e0 0..5
    if (i >= RING_LINES) i -= RING_LINES;
    return i < 30u ? a->z32 + 32u * i : a->e0 + 32u * (i - 30u);
}

static NOINL void decim(const uint32_t *ring, uint32_t ring_w, uint32_t n27, uint32_t *dst, uint32_t nl)
{   // 27 MS/s lines n27 .. from the 54 MS/s ring (n27 even line start: 2 n27 is a multiple of 32)
    decimator_2x_x32hf((cfixed16_t *)(ring + (2u * n27) % ring_w), (cfixed16_t *)dst, (cfixed16_t *)ring, ring_w * 2, nl);
}


static int step_agc(void *v, const uint32_t *ring, uint32_t ring_w, hdz_acq_out_t *out)
{
    hdz_acq_t *a = (hdz_acq_t *)v;
    (void)out;
    uint32_t *A = a->x33, p[2], l;
    int32_t dk, nk = a->k;
    decim(ring, ring_w, a->a, A, 33);
    TRACE("DEC", A, 1056);
    a->a += 1056u;
    dot_prod_line_x32chf_csp_asm(A, A, p, 33);
    a->p_bits = p[0];
    dk = agc_dk(a, p[0]);
    if ((uint32_t)(dk + 1) > 2u) nk = clampi(nk + clampi(dk, -32, 32), KMIN, KMAX);   // |dk| >= 2
    l = nk == a->k;                                  // settled
    if (!l) {
        a->k = nk;
        set_taps(a, nk);
    }
    l |= ++a->nagc >= HDZ_ACQ_AGC_MAX;
#ifdef HDZ_ACQ_TRACE
    {
        uint32_t r[2];
        r[0] = a->p_bits; r[1] = (uint32_t)a->k;
        TRACE("AGC", r, 2);
    }
#endif
    if (l) {   // this block is the first "prev": lines 1..32 -> ring slots 1..32 (block 0)
        line_copy(a->z32 + 32, A + 32, 29);          // slots 1..29 = z32 lines 1..29
        line_copy(a->e0, A + 32 * 30, 3);            // slots 30..32 = e0 lines 0..2
        a->phase = HDZ_ACQ_CPACC;
        a->blk = 1;
    }
    return 0;
}

static int step_cpacc(void *v, const uint32_t *ring, uint32_t ring_w, hdz_acq_out_t *out)
{
    hdz_acq_t *a = (hdz_acq_t *)v;
    (void)out;   // 11 chunks of 3 lines into the 36-line ring; chunk c overwrites the previous block's lines 3c-3 .. 3c-1 (used)
    // slot of line L of block b = (33 b + L) mod 36: s for this block, s + 3 for the previous one (33 = -3 mod 36);
    // chunks are 3 slots from a multiple of 3, so a chunk never straddles z32 / e0 or the wrap: 3 contiguous lines
    uint32_t *A = a->x33, c, l, s = (33u * a->blk) % RING_LINES, sp = s + 3u;
    const int first = a->nacc == 0;
    for (c = 0; c < 33; c += 3) {
        uint32_t *dst = rl(a, s + c);
        decim(ring, ring_w, a->a + 32u * c, dst, 3);
        TRACE("DEC", dst, 96);
        for (l = c; l < c + 3 && l < 32; l++)
            hdz_acq_cpup(rl(a, sp + l + 1u), dst + 32u * (l - c), A + 32 * (l + 1), a->w, first);
    }
    hdz_acq_cpup(rl(a, s), rl(a, s + 32u), A, a->w, first);
    TRACE("AC", A, 1056);
    a->a += 1056u;
    a->blk++;
    if (++a->nacc >= HDZ_ACQ_CPACC_SYMS) a->phase = HDZ_ACQ_EVAL;
    return 0;
}

static int step_eval(void *v, const uint32_t *ring, uint32_t ring_w, hdz_acq_out_t *out)
{
    hdz_acq_t *a = (hdz_acq_t *)v;
    (void)ring; (void)ring_w; (void)out;   // sliding sum of 32 = 5 doubling passes (the wrap line 32 -> 0 through 2 temp lines), |M|^2, argmax, angle
    uint32_t *A = a->x33, *T2 = a->z32 + 32 * 30, *tin = a->e0 + 32 * 3, *tout = a->e0 + 32 * 5, i1, i2, c;
    TRACE("A", A, 1056);
    for (c = 0; c < 5; c++) {
        line_copy(T2, A + 32 * 32, 1);
        line_copy(T2 + 32, A, 1);
        hdz_acq_pass(A, 1 << c, 32, a->w);
        hdz_acq_pass(T2, 1 << c, 1, a->w);
        line_copy(A + 32 * 32, T2, 1);
    }
    hdz_acq_pow(A, a->z32, 30);                      // metric lines 0..29 -> z32, 30..32 -> e0 0..2
    hdz_acq_pow(A + 32 * 30, a->e0, 3);
    TRACE("M", A, 1056);
    TRACE("MET", a->z32, 960);
    TRACE("MET", a->e0, 96);
    i1 = hdz_acq_argmax(a->z32, 30);
    i2 = hdz_acq_argmax(a->e0, 3);
    a->tpk = (int32_t)((a->e0[i2] & 0x7FFFu) > (a->z32[i1] & 0x7FFFu) ? 960u + i2 : i1);
    for (c = 0; c < 64; c++) tin[c] = 0;
    tin[0] = A[a->tpk];
    atan2_x64_chf_hf_asm(tin, tout, 1);
    a->phq = (int32_t)(tout[0] & 0x7FFFu);
    if (tout[0] & 0x8000u) a->phq = -a->phq;
    a->ffrac = (uint32_t)a->phq << 6;
    a->t0 = a->a + (uint32_t)a->tpk;
    a->w0 = (a->t0 + 24u) & ~15u;
    a->phase = HDZ_ACQ_SEARCH;
    a->ns = 0;
#ifdef HDZ_ACQ_TRACE
    {
        uint32_t r[4];
        r[0] = (uint32_t)a->tpk; r[1] = (uint32_t)a->phq; r[2] = a->ffrac; r[3] = a->t0;
        TRACE("EVAL", r, 4);
    }
#endif
    return 0;
}

static int step_search(void *v, const uint32_t *ring, uint32_t ring_w, hdz_acq_out_t *out)
{
    hdz_acq_t *a = (hdz_acq_t *)v;
    (void)out;
    const uint32_t w = a->w0 + 1056u * a->ns, first = a->ns == 0;
    uint32_t *B1 = a->x33, *B2 = a->z32, ls[2], l;
    decim(ring, ring_w, w, B1, 32);
    TRACE("SDEC", B1, 1024);
    mixerc_asm(B2, B1, B1, w, (int)a->ffrac, 32, 32 * 64);
    TRACE("MIX", B2, 1024);
    hdz_fft1024_sc128(B2, B1, B2, 2048);
    TRACE("Y", B1, 1024);
    for (l = 0; l < 32; l++) B2[l] = 0xFFFF0000u;      // J = (0, -32767): B2 is free after the FFT
    hdz_acq_energy(B1, a->e0, B2, 0, 16, (int)first);
    TRACE("E", a->e0, 512);
    for (l = 0; l < 32; l++) {
        const uint32_t u = ((l & 1u) << 1) | ((l & 2u) >> 1);   // bitrev2
        dot_prod_line_x32chf_csp_asm(B1 + 32 * l, B1 + 32 * l, ls, 1);
        TRACE("LS", ls, 2);
        a->T[l >> 2][(u - a->ns) & 3u] += f2i15(ls[0]);
    }
    TRACE("T", &a->T[0][0], 32);
    if (++a->ns >= HDZ_ACQ_SEARCH_SYMS) {
        a->phase = HDZ_ACQ_DECIDE;
        a->sub = 0;
    }
    return 0;
}

static int step_decide(void *v, const uint32_t *ring, uint32_t ring_w, hdz_acq_out_t *out)
{
    hdz_acq_t *a = (hdz_acq_t *)v;
    (void)ring; (void)ring_w;   // two calls (12 continual pilots each: 17 x 12 VCPU loads from the packed E). z32 is free here: words 0..16 C,
    // 32..63 E word pointer of residue r = x & 31 (line bitrev5(r) & 15), 64..95 its shift (16 for lines >= 16:
    // imaginary halfword), 96..127 bitrev5
    int32_t *C = (int32_t *)a->z32, be = -1, bd = 0, bh = 0, d, h, i;
    uint32_t **P = (uint32_t **)(a->z32 + 32), *S = a->z32 + 64, *B = a->z32 + 96;
    if (a->sub == 0) {          // first call: C = 0 and the tables (z32 keeps them for the second call)
        for (i = 0; i < 32; i++) {
            const uint32_t u = (uint32_t)i, L = ((u & 1u) << 4) | ((u & 2u) << 2) | (u & 4u) | ((u >> 2) & 2u) | (u >> 4);
            B[i] = L;
            P[i] = a->e0 + 32u * (L & 15u);
            S[i] = L & 16u;
            C[i >> 1] = 0;                                                  // words 0..15 (16 below)
        }
        C[16] = 0;
    }
    for (i = 12 * (int)a->sub; i < 12 * (int)a->sub + 12; i++) {
        // continual pilot i: carriers 12..23 stored, carrier 11 - j = -(carrier 12 + j)
        const uint32_t j = i < 12 ? 11u - (uint32_t)i : (uint32_t)i - 12u;
        const int32_t v = (int32_t)(a->cpilw[j >> 1] << ((~j & 1u) << 4)) >> 16;
        uint32_t x = (uint32_t)((i < 12 ? -v : v) - 8) & 1023u, cl = B[x >> 5];
        for (d = 0; d < 17; d++, x = (x + 1u) & 1023u) {
            const uint32_t r = x & 31u;
            if (r == 0) cl = B[x >> 5];                                     // bitrev10(x) = 32 bitrev5(r) + cl
            C[d] += (int32_t)((P[r][cl] >> S[r]) & 0x7FFFu);
        }
    }
    TRACE("C", C, 17);
    if (a->sub++ == 0) return 0;
    for (d = -8; d <= 8; d++) {
        const int32_t r = (4 + d) & 7, q = (4 + d) >= 0 ? (4 + d) >> 3 : -1;
        const int32_t a3 = ((r & 1) << 2) | (r & 2) | ((r >> 2) & 1);
        for (h = 0; h < 4; h++) {
            const int32_t s = C[d + 8] + a->T[a3][(h + q) & 3];
            if (s > be) { be = s; bd = d; bh = h; }
        }
    }
    out->t_int = a->t0 + 1056u * (HDZ_ACQ_SEARCH_SYMS + 1);      // the symbol after the DECIDE period
    out->t_frac = 0;
    out->f = a->ffrac + ((uint32_t)bd << 22);
    out->p0 = (uint32_t)(bh + HDZ_ACQ_SEARCH_SYMS + 1) & 3u;
    out->gain_k = a->k;
    out->d = bd;
    out->h = bh;
    out->tpk = a->tpk;
    out->phi_q15 = a->phq;
    a->phase = HDZ_ACQ_DONE;
    return 1;
}

int hdz_acq_step(hdz_acq_t *a, const uint32_t *ring, uint32_t ring_w, hdz_acq_out_t *out)
{
    // dispatch through the state's function table (a switch would put a jump table into DMEM; an if chain costs
    // ~40 VCPU instructions with the branch delay slots)
    return a->phase < HDZ_ACQ_DONE ? a->fn[a->phase](a, ring, ring_w, out) : 0;
}
