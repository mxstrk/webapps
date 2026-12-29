// SPDX-License-Identifier: MPL-2.0
// HDZ-B per-symbol TRACK chain on the VSPA = RxFx::track_symbol, model v3 (model/hdz_rx_fx.cpp):
//   S1  /2 decimator (54 -> 27 MS/s, 33 lines from the AXIQ ring) + mixerc CFO derotation, PhaseIn = w, FreqIn = f
//   S2  FFT sc128 of the window [w, w + 1024), output bit-reversed (no shift: the -8 samples live in b0q)
//   S3  continual pilots: e = (Y Q0[m']) c0_r, z_i = s_i e conj(R_i), Z = sum z_i (r_smad, AU single),
//       vendor atan2_x64_csp_hf -> phi (Q15 of pi), slope = (sum K_i th_i RK) >> 24 (VCPU integer)
//   S5  integer loops (kp = 1/2, ki / 1056 = KIN / 2^32), phase continuity D -= df w
//   S4  phasors from the vendor mixer on a constant 32767 line: Q[m'] = e^{-j 8 b m'} (PhaseIn -64, FreqIn bq << 3),
//       c_r = e^{-j(theta0 + bq r)} (PhaseIn theta0 (bq|1)^-1, FreqIn bq|1)
//   S6  R (24, 1/16) and comb H (alpha 1/4) as AU single IIRs on v = s (Y Q c_r) (/ (4/3) for the comb)
//   S7  comb H -> half_fixed (bitrev7), gp/gc/gn = H(m-1|m|m+1) conj(Q[m']), interpolation with the complex weights
//       w conj(c_r) (hdz_cint_sx), g = 1/h (csp_chf_rcpv), z = q15(y g) (hdz_ymul8_sx), 16QAM sign capture, T = 20724.
// Per-carrier/per-sample arithmetic runs on the AU; the VCPU does per-symbol scalars, 24-word gathers, 16 weights.
#include <stdint.h>
#include <vspa/intrinsics.h>
#include "vspa.h"
#include "vcpu.h"
#include "decimator.h"
#include "hdz_micro.h"
#include "hdz_chain.h"
#include "hdz_tables.h"

void hdz_fft1024_sc128(const void *pIn, void *pOut, const void *pBuff, unsigned int cbuffSize);
unsigned int mixerc_asm(void *py, void *px, void *px_cbuf_beg, uint32_t PhaseIn, int FreqIn, unsigned int L,
                        unsigned int sz_px_cbuf);
unsigned int mixer_asm(void *py, void *px, uint32_t PhaseIn, int FreqIn, unsigned int L);
void csp_chf_rcpv_asm(void *py, const void *px, unsigned int L);
void atan2_x64_csp_hf_asm(void *inp_p, void *out_p, uint32_t count);

#ifndef HDZ_ANCHOR
#define HDZ_ANCHOR 1        // absolute timing anchor (model RxFxConfig::anchor); 0 = plain loop
#endif
#ifndef HDZ_DATA
#define HDZ_DATA _VSPA_VECTOR_ALIGN
#endif
// VCPU DMEM (16 KB on silicon, shared with the image): persistent state + constants own buffers; the per-symbol scratch
// is aliased by lifetime. hdz_work is dead from the FFT (S2) until hdz_cint_sx (S7) writes h: the S3-S6 scratch lives
// there. hdz_u (8 lines, directly before hdz_work: one array hdz_uw) holds the S7 scratch in sequence: ptmp (perm)
// -> pl (two-pass cint) -> g of block 0 (with work block 0) -> bits (qam16). g of block i (16 lines) is written to
// the 16 lines ending with h block i itself (rcpv output line 2k + 1 <= input line k + 8: only consumed lines).
// Between two hdz_track calls nothing of hdz_dbuf, hdz_uw, hdz_qbr is live (the image may use them then).
// CONTRACT with the image (non-ACQ builds): rec may lie in the tail of hdz_uw (rec_stage = hdz_uw + 1120, rec =
// + 4). Therefore rec is written only at the very end (qam16 from hdz_dbuf into rec + 4 or via hdz_u, then rec[0..3]),
// after the last use of hdz_work, with no hdz_yield after it. Keep it so.
_VSPA_VECTOR_ALIGN uint32_t hdz_dbuf[33 * 32];        // decimated span -> FFT out Y (bitrev10) -> z
_VSPA_VECTOR_ALIGN uint32_t hdz_uw[8 * 32 + 32 * 32]; // hdz_u (8 lines) | hdz_work (32 lines): see hdz_chain.h
__attribute__((aligned(512))) uint32_t hdz_qbr[128];   // Q in bitrev7 order (st.w.br target)
HDZ_DATA uint32_t hdz_py[32], hdz_gq[32], hdz_gc[32];          // gathers: Y, Q[m'], c_r at the 24 continual pilots (pads 0)
HDZ_DATA uint32_t hdz_R[64];                // continual references R (24 complex single + pad)
HDZ_DATA uint32_t hdz_H[256];               // comb H, complex single, bitrev7 positions (line t = words 64 t ..)
HDZ_DATA uint32_t hdz_hq6[192];             // hq (4 lines half_fixed, bitrev7) | P0 | P3 (hdz_cint_sx input)
HDZ_DATA uint32_t hdz_cw[32];               // 16 complex single weights: block j -> (wa, wb) conj(c_bitrev3(j))
// in hdz_work (S2 .. S6), all line aligned
#define hdz_qa   (hdz_work + 0)             // Q (or Q0) in A' order: index m' & 127
#define hdz_z    (hdz_work + 128)           // atan2 input, 64 complex: z_i (lanes 0..23), D (32..47), Z (48..63)
#define hdz_e1   (hdz_work + 256)           // single, 32 complex
#define hdz_e    (hdz_work + 320)
#define hdz_v    (hdz_work + 384)
#define hdz_ang  (hdz_work + 480)           // 64 angles, half_fixed (Q15 of pi), lane k = halfword k
#define hdz_cr   (hdz_work + 512)           // c_r (or c0_r), r = 0..7 (mixer line, lanes 8.. unused)
#define hdz_cx   (hdz_work + 544)           // conj(c_bitrev3(j)) twice per j (hfx, hdz_wmul input)
#define hdz_cwb  (hdz_work + 576)           // comb weights of phase p (2 lines single, VCPU immediate stores)
#define hdz_one  (hdz_work + 640)           // constants (hdz_consts per call): 2 lines of 32767 (mixer input)
#define hdz_onel (hdz_work + 704)           // (1.0f, 0.0f) x 16
#define hdz_ka16 ((float *)(hdz_work + 736)) // -1, 1/16, 1, 0 (hdz_iir / hdz_s2h constants)
#define hdz_ka4  ((float *)(hdz_work + 768)) // -1, 1/4, 1, 0
// in hdz_u (S7)
#define hdz_ptmp (hdz_u + 0)
#define hdz_pl   (hdz_u + 0)                // two-pass cint pair-line scratch (8 lines: PLa, then PLb)
#define hdz_bits (hdz_u + 0)                // decisions if rec + 4 is not 8-word aligned (after the last ymul8)
#ifdef HDZ_PROFILE
#include <time.h>
int32_t hdz_prof[16];
#define PROF(i) do { clock_t _c = clock(); hdz_prof[i] += (int32_t)(_c - _pc); _pc = _c; } while (0)
#else
#define PROF(i) do {} while (0)
#endif
#ifdef HDZ_GATE    // model gate only: replace the vendor-mixer outputs by the model's (stage-local bit-exact gating)
void hdz_gate_fix(int id, uint32_t *a, uint32_t *b);
#define GATEFIX(id, a, b) hdz_gate_fix(id, a, b)
#else
#define GATEFIX(id, a, b) do {} while (0)
#endif
#ifdef HDZ_YIELD
#define YIELD() hdz_yield()
#else
#define YIELD() do {} while (0)
#endif
#ifdef HDZ_DUMP
void hdz_dump(const char *tag, const uint32_t *v, int n);     // test hook: print a buffer
#define DUMP(tag, v, n) hdz_dump(tag, (const uint32_t *)(v), n)
#else
#define DUMP(tag, v, n) do {} while (0)
#endif

#if HDZ_RK != 653088LL || HDZ_KIN != 203360
#error "slope / loop constants changed: re-derive the 32-bit splits in hdz_track (RK = 32 x 20409, KIN 1024 = 6355 2^15)"
#endif
static const uint8_t hdz_br3[8] = {0, 4, 2, 6, 1, 5, 3, 7};
static void tadd64(hdz_state_t *s, int32_t hi, uint32_t lo)     // t += hi 2^32 + lo
{
    const uint32_t n = s->t_frac + lo;
    s->t_int += (uint32_t)hi + (n < lo);
    s->t_frac = n;
}
static uint32_t inv32(uint32_t f)             // f^-1 mod 2^32, f odd (Newton). Keep the loop form: fsvspacc
{                                             // -O1..-O3 miscompiles the unrolled x *= 2 - f x chain (probe/hdz_probe_mul.c)
    uint32_t x = (3u * f) ^ 2u, i;            // 5 correct bits (Montgomery), then 10, 20, 40
    for (i = 0; i < 3; i++) {
        const uint32_t fx = f * x;
        x = (x << 1) - fx * x;
    }
    return x;
}
static int32_t sm16(uint32_t h) { return (h & 0x8000u) ? -(int32_t)(h & 0x7FFFu) : (int32_t)(h & 0x7FFFu); }
// the 128 Q[m'] (A' order) and the 8 c_r of one ramp: theta(K) = th + (b / 2^32) K turns, K = 8 m' + r
static void phasors(uint32_t th, uint32_t b)
{
    const uint32_t f1 = b | 1u;
    mixer_asm(hdz_qa, hdz_one, 0u, (int)(b << 3), 2);             // m' = 0 .. 63
    mixer_asm(hdz_qa + 64, hdz_one, (uint32_t)-64, (int)(b << 3), 2);   // m' = -64 .. -1
    mixer_asm(hdz_cr, hdz_one, th * inv32(f1), (int)f1, 1);
}
// hdz_e = (Y Q[m']) c_r at the 24 continual pilots (S3 with Q0/c0, S6 with Q/c_r). One function: the inlined gathers
// cost ~0.7 KB of PRAM per copy
static void pilots_derot(void)
{
    HDZ_GATHER_QA(hdz_gq, hdz_qa);
    HDZ_GATHER_R(hdz_gc, hdz_cr);
    hdz_hh2s(hdz_py, hdz_gq, hdz_e1);
    hdz_sh2s(hdz_e1, hdz_gc, hdz_e);
}

void hdz_init(hdz_state_t *s, uint32_t t_int, uint32_t t_frac, uint32_t f, uint32_t p0)
{
    int i;
    s->t_int = t_int; s->t_frac = t_frac; s->eps = 0; s->f = f; s->dlt = 0; s->sym = 0; s->p = p0; s->r_ok = 0; s->h_ok = 0;
    s->phi_q15 = 0; s->slope_q32 = 0; s->et_q16 = 0; s->w = 0; s->decided = 0;
    for (i = 0; i < 32; i++) { hdz_py[i] = 0; hdz_gq[i] = 0; hdz_gc[i] = 0; }
    for (i = 0; i < 192; i++) hdz_hq6[i] = 0;
}

void hdz_rebase(hdz_state_t *s, uint32_t n)
{   // t -= n samples (27 MS/s): the NCO phase at sample index k is dlt + f k, so dlt += f n keeps every phase
    // (Q32 mod 2^32) and b0q = ((w - 32) 2^32 - t) >> 10 is a difference. Phase-exact, not bit-exact: the split
    // between the mixer phase f w and dlt moves by f n, so the vendor LUT quantises at other points (LSB level).
    uint32_t prod = 0, a = s->f, b = n;
    while (b) { if (b & 1u) prod += a; a <<= 1; b >>= 1; }      // f n mod 2^32 (no hardware multiplier)
    s->t_int -= n;
    s->dlt += prod;
}

void hdz_track(hdz_state_t *s, const uint32_t *ring, uint32_t ring_w, uint32_t *rec)
{
    int i;
    const uint32_t tf = s->t_frac;
    const uint32_t w = s->t_int + (tf >= 0x80000000u) + 24;          // round(t) + FFT_OFFSET
    const uint32_t a27 = w & ~15u, o = w & 15u;
    // b0q = ((w - 32) 2^32 - t) >> 10: (w - 32 - t_int) is -8 or -7
    const int32_t b0q = (int32_t)((w - 32u - s->t_int) << 22) - (int32_t)((tf >> 10) + ((tf & 1023u) != 0));
    const uint32_t p = s->p, t = ((p & 1) << 1) | (p >> 1);   // comb line of phase p (bitrev2)
    const uint32_t d0 = s->dlt;
    int32_t phq = 0, slq = 0;
    uint32_t th0, bq;
    uint32_t *const bits = (((uint32_t)(rec + 4)) & 15u) ? hdz_bits : rec + 4;
#ifdef HDZ_PROFILE
    clock_t _pc = clock();
#endif
    // S1
    // ring index 2 a27 mod ring_w, computed without the 2 a27 overflow (for ring_w not a power of 2)
    decimator_2x_x32hf((cfixed16_t *)(ring + 2u * (a27 % (ring_w >> 1))), (cfixed16_t *)hdz_dbuf, (cfixed16_t *)ring,
                       ring_w * 2, 33);
    PROF(0);
    YIELD();                                                          // the ring span is free from here on
    DUMP("DEC", hdz_dbuf, 1056);
    mixerc_asm(hdz_work, hdz_dbuf + o, hdz_dbuf, w, (int)s->f, 32, 33 * 64);
    PROF(1);
    DUMP("MIX", hdz_work, 1024);
    GATEFIX(0, hdz_work, 0);
    // S2
    hdz_fft1024_sc128(hdz_work, hdz_dbuf, hdz_work, 2048);
    PROF(2);
    DUMP("Y", hdz_dbuf, 1024);
    HDZ_GATHER_Y(hdz_py, hdz_dbuf);
    DUMP("PY", hdz_py, 32);
    hdz_consts(hdz_one, hdz_onel, (uint32_t *)hdz_ka16, (uint32_t *)hdz_ka4);   // hdz_work is scratch from here
    YIELD();
    // S3
    if (s->r_ok) {
        int32_t S = 0;
        phasors(d0, (uint32_t)b0q);                                   // Q0, c0
        DUMP("Q0", hdz_qa, 128); DUMP("C0", hdz_cr, 32);
        GATEFIX(1, hdz_qa, hdz_cr);
        pilots_derot();
        hdz_ssc2s(hdz_e, hdz_R, hdz_e1);                             // e conj(R)
        hdz_rmul(HDZ_CPSGN, hdz_e1, hdz_z);                          // z_i = s_i e conj(R_i)
        hdz_csum24(hdz_z, hdz_z + 96, hdz_onel);                     // Z in lanes 48..63 of the atan2 input
#if HDZ_ANCHOR
        // D = sum H[m+1] conj(H[m]), 24 lanes q of comb lines 0 (phase 0) and 2 (phase 1): lanes 32..47
        hdz_ssc2s(hdz_H + 128, hdz_H, hdz_e1);
        hdz_csum24(hdz_e1, hdz_z + 64, hdz_onel);
#endif
        PROF(3);
        DUMP("Z3", hdz_z, 128);
        atan2_x64_csp_hf_asm(hdz_z, hdz_ang, 1);
        phq = sm16(hdz_ang[24] & 0xFFFFu);
        S = HDZ_SLOPE_SUM(hdz_ang, phq);                              // sum K_i int16(ang_i - phi)
        {   // slq = (S RK) >> 24 = floor(S 20409 / 2^19), RK = 32 x 20409, in 32-bit pieces (S = Sh 2^15 + Sl)
            const int32_t A = (S >> 15) * 20409, B = (int32_t)((uint32_t)(S & 0x7FFF) * 20409u);
            slq = (A + (B >> 15)) >> 4;
        }
#if HDZ_ANCHOR
        if (s->h_ok == 15) {   // absolute timing: 1/16 of the comb-H slope (Q15 of pi per 8 carriers = 512 per sample),
            int32_t a = sm16(hdz_ang[16] & 0xFFFFu);                  // limited to 1 sample; walks t back after a step
            if (a > 512) a = 512;
            if (a < -512) a = -512;
            slq += a << 9;
        }
#endif
        DUMP("ANG", hdz_ang, 32);
    }
    PROF(4);
    // S4 phasors of this symbol (loop values before the update, this symbol's phi and slope)
    th0 = d0 + ((uint32_t)phq << 16);
    bq = (uint32_t)(b0q + slq);
    // S5 loops
    {
        const int32_t df = 3 * phq + ((phq * HDZ_KIN_R) >> 16);       // (phi 2^16 KIN) >> 32, floor
        const int32_t x = -slq;                                       // eps += (-slq 1024 KIN) >> 32 = (x 6355) >> 17
        const int32_t de = (x >> 17) * 6355 + (int32_t)(((uint32_t)x & 0x1FFFFu) * 6355u >> 17);
        const int32_t et0 = x >> 6;                                   // (x 1024) >> 16
        int32_t et = et0;
        s->t_int += 1056;                                             // t += 1056 2^32 + 1056 eps + 512 x (64-bit)
        tadd64(s, s->eps >> 22, (uint32_t)s->eps << 10);
        tadd64(s, s->eps >> 27, (uint32_t)s->eps << 5);
        tadd64(s, x >> 23, (uint32_t)x << 9);
        s->dlt = d0 + ((uint32_t)phq << 15) - (uint32_t)df * w;
        s->f += (uint32_t)df;
        s->eps += de;
        if (et > 65535) et = 65535;
        if (et < -65535) et = -65535;
        s->phi_q15 = phq; s->slope_q32 = slq; s->et_q16 = et; s->w = w;
    }
    PROF(5);
    YIELD();
    phasors(th0, bq);
    DUMP("QA", hdz_qa, 128); DUMP("CR", hdz_cr, 32);
    GATEFIX(2, hdz_qa, hdz_cr);
    hdz_br128(hdz_qbr, hdz_qa);
    for (i = 0; i < 8; i++)                                           // weights w conj(c_r) (exact products)
        hdz_cx[2 * i] = hdz_cx[2 * i + 1] = hdz_cr[hdz_br3[i]] ^ 0x80000000u;
    hdz_wmul(HDZ_WI4, hdz_cx, hdz_cw);
    for (i = 0; i < 16; i++) {        // a zero product carries the IEEE sign of w x (w >= 0): the AU add of +0 drops -0
        if (!hdz_cw[2 * i]) hdz_cw[2 * i] = (hdz_cx[i] << 16) & 0x80000000u;
        if (!hdz_cw[2 * i + 1]) hdz_cw[2 * i + 1] = hdz_cx[i] & 0x80000000u;
    }
    PROF(6);
    // S6 references R
    pilots_derot();
    hdz_rmul(HDZ_CPSGN, hdz_e, hdz_v);
    if (s->r_ok) hdz_iir(hdz_R, hdz_v, hdz_ka16);
    else hdz_copy2(hdz_R, hdz_v);
    s->r_ok = 1;
    DUMP("R", hdz_R, 64);
    PROF(7);
    // S6 comb line of phase p
    hdz_hh2s(hdz_dbuf + 128 + 32 * t, hdz_qbr + 32 * t, hdz_e1);
    hdz_sh2s_c4(hdz_e1, hdz_cr, hdz_e);                              // x c_4 (K = 8 m + 4), broadcast
    switch (p) {
    case 0: HDZ_COMBW0(hdz_cwb); break;
    case 1: HDZ_COMBW1(hdz_cwb); break;
    case 2: HDZ_COMBW2(hdz_cwb); break;
    default: HDZ_COMBW3(hdz_cwb); break;
    }
    hdz_rmul(hdz_cwb, hdz_e, hdz_v);
    if ((s->h_ok >> p) & 1) hdz_iir(hdz_H + 64 * t, hdz_v, hdz_ka4);
    else hdz_copy2(hdz_H + 64 * t, hdz_v);
    s->h_ok |= 1u << p;
    hdz_s2h(hdz_H + 64 * t, hdz_hq6 + 32 * t, hdz_ka4);
    switch (p) {
    case 0: HDZ_HQZ0(hdz_hq6 + 32 * t); break;
    case 1: HDZ_HQZ1(hdz_hq6 + 32 * t); break;
    case 2: HDZ_HQZ2(hdz_hq6 + 32 * t); break;
    default: HDZ_HQZ3(hdz_hq6 + 32 * t); break;
    }
    PROF(8);
    DUMP("H", hdz_H, 256); DUMP("HQ", hdz_hq6, 128); DUMP("CW", hdz_cw, 32);
    s->decided = 0;
    if (s->h_ok == 15) {
        YIELD();
        // S7
        hdz_perm32(hdz_hq6 + 128, hdz_ptmp, hdz_hq6 + 96, 31);       // P0[br5(q)] = hq line 3[br5(q - 1)]
        hdz_perm32(hdz_hq6 + 160, hdz_ptmp, hdz_hq6, 1);             // P3[br5(q)] = hq line 0[br5(q + 1)]
        hdz_cinta_sx(hdz_work, hdz_hq6, 0, hdz_qbr, hdz_cw, hdz_pl);        // lines of j even (PLa)
        DUMP("PLA", hdz_pl, 256);
        hdz_cintb_sx(hdz_work + 128, hdz_hq6, 0, hdz_qbr, hdz_cw, hdz_pl);  // lines of j odd (PLb)
        DUMP("PLB", hdz_pl, 256);
        PROF(9);
        DUMP("HH", hdz_work, 1024);
        for (i = 0; i < 4; i++) {     // g (16 single lines) over the consumed h lines; z = q15(y g) in place over Y
            uint32_t *const g = hdz_work + 256 * i - 256;
            csp_chf_rcpv_asm(g, hdz_work + 256 * i, 8);
            DUMP("GS", g, 512);
            hdz_ymul8_sx(hdz_dbuf + 256 * i, hdz_dbuf + 256 * i, g);
        }
        PROF(10);
        DUMP("ZZ", hdz_dbuf, 1024);
        hdz_qam16_sx(hdz_dbuf, bits, HDZ_TQ);
        if (bits != rec + 4)          // st h needs an 8-word aligned target (probe/hdz_probe_qalign.c): copy
            for (i = 0; i < 128; i++) rec[4 + i] = bits[i];
        PROF(11);
        s->decided = 1;
    }
    rec[0] = 0x485A0000u | (p << 8) | (s->decided << 1) | 1u;
    rec[1] = s->sym;
    rec[2] = ((uint32_t)phq & 0xFFFFu) | ((uint32_t)s->et_q16 << 16);   // CPE Q15 of pi | timing error Q16 (low half)
    rec[3] = s->f;
    s->sym++;
    s->p = (p + 1) & 3;
    PROF(12);
}
