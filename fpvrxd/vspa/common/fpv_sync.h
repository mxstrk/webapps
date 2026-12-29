/* SPDX-License-Identifier: MPL-2.0 */
/* fpvrxd VSPA chain, stage 5: sync slicer, line PLL, field sync, levels, line records.
 * Mirrors src/rx.cpp: 0.6 us moving average (7 samples at 11.52 MS/s) for the slicer and the polarity
 * decision, hysteresis 0.12 of the sync depth, PLL gains 0.3 / 0.002, period clamp +-0.2 %, field sync from the
 * first broad pulse of a sequence, levels from sync tip (1..4 us) and porch (8.3..9.5 us).
 *
 * Split (SPEC.md stage 5):
 *  - per sample, once per push of FPV_PUSH = 64 samples: the 7-sample sums, four threshold masks and their
 *    popcount accumulators (fpv_slice_io.h). On the VSPA that is the AU kernel kernels/slice/src/fpv_slice_au.sx; on the host it is
 *    fpv_slice_ref(). Same outputs, bit for bit.
 *  - sparse, scalar C shared by both: the event walker over the masks (hysteresis state machine, fractional
 *    crossing, edge queue), the acquisition bookkeeping, and the per-line work (PLL, levels, record header).
 * Integer only (no float, no 64-bit, no library calls but integer '/').
 *
 * Time is Q8 video samples in a uint32 (wraps every 2^24 samples = 1.46 s; all comparisons are wrap-safe int32
 * differences). Input: SM16 video (Q15 units of dphi/pi), 11.52 MS/s. The ring holds the raw SM16 words (the
 * record payload is SM16, see fpv_rec.h); the sparse readers convert on read. */
#ifndef FPV_SYNC_H
#define FPV_SYNC_H

#include <stdint.h>
#include "fpv_rec.h"
#include "fpv_slice_io.h"

#define FPV_RING 2048u                  /* video ring (SM16), power of two, a multiple of FPV_PUSH */
#define FPV_EDGES 32                    /* edge queue */
#define FPV_SL 7                        /* moving-average length: round(0.6 us * 11.52 MS/s) */
#define FPV_US_Q8 2949                  /* Q8 samples per microsecond at 11.52 MS/s */
#define FPV_NOMINAL_Q16 48318382        /* 64 us * 11.52 MS/s in Q16 */
#define FPV_ACQ_ROUNDS 6                /* acquisition phase 0: counted ternary search for the 1 % / 99 % points */
#ifndef FPV_ACQ_EV_CAP
#define FPV_ACQ_EV_CAP 8                /* acquisition phase 1: at most this many threshold events walked per push.
                                         * Video has <= 6 (model input; 99 % of pushes <= 8 down to CNR 0 dB), noise
                                         * 10.5 mean, 70 % of pushes > 8 (Gaussian and the run-10 board capture with
                                         * TX parked); the rest of a capped push is dropped (scalar walk only) */
#endif
#ifndef FPV_SLICE_EV_CAP
#define FPV_SLICE_EV_CAP 24             /* locked: at most this many slicer events per push (model video <= 2; board
                                         * run 3/4 records: bursts up to 23 per 64 samples; noise up to 64, each a
                                         * walk of up to 128 samples) */
#endif
#ifndef FPV_RELOCK_N
#define FPV_RELOCK_N 11520000u          /* samples (1 s) without a line lock after a track loss: reacquire. Slow on
                                         * purpose: levels only follow found pulses, so the edge relock with the held
                                         * levels is the normal path; this is for a level or polarity change */
#endif
#ifndef FPV_JUMP
#define FPV_JUMP 1                      /* re-anchor the PLL on a line sync pulse up to half a line off (dropped
                                         * samples) instead of coasting into a track loss; 0 = the run-11 behaviour */
#endif
#ifndef FPV_ACQ_NOISE_N
#define FPV_ACQ_NOISE_N 16              /* > 0: phase 1 restarts acquisition when this many of the last 32 pushes were
                                         * capped (noise: within ~20 pushes; video, CNR 0 dB: at most 3 of 32; a Wi-Fi
                                         * frame on video that sets in after >= 4 line pulses were counted does not
                                         * restart; one at the window start does). Phase 1 on noise costs
                                         * ~1600 cycles/push, phase 0 ~130: overran in acquisition on a board */
#endif

typedef struct { uint32_t tf; int32_t w; } fpv_edge;

typedef struct {
	/* video ring, SM16 words; line aligned on the VSPA (the AU kernel stores whole lines) */
	uint16_t ring[FPV_RING] FPV_LINE_ALIGN;
	fpv_slice_io io FPV_LINE_ALIGN;     /* per-push masks and counts (AU kernel in/out) */
	int32_t c2[4];                      /* thresholds of io (2c + 1 form, see fpv_slice_io.h) */
	uint32_t inv;                       /* bit q: threshold q's mask is the complement of the H bits */
	int c2_set;                         /* io.k holds the constants of c2 (VSPA) */
	/* config */
	int pol_cfg;                        /* 0 = auto, +1/-1 forced */
	uint32_t vn;                        /* absolute index of the next sample (a multiple of FPV_PUSH) */
	/* polarity acquisition */
	int pol;
	int acq_phase;                      /* 0 quantile search, 1 pulse count */
	uint32_t acq_n;
	int acq_round;                      /* phase 0: round 0..FPV_ACQ_ROUNDS-1 */
	int32_t acq_br[4];                  /* phase 0 brackets (S7): q1 in (br[0], br[1]], q99 in (br[2], br[3]] */
	int32_t acq_lo, acq_hi;
	int acq_low[2], acq_cnt[2];
	uint32_t acq_tf[2], acq_last[2];
	int acq_have_last[2];
	uint32_t acq_capped;                /* phase 1 pushes cut at FPV_ACQ_EV_CAP events (noise; diagnostic) */
	uint32_t acq_capw;                  /* capped-push flags of the last 32 phase-1 pushes (bit 0 = newest) */
	uint32_t acq_capn;                  /* number of set bits in acq_capw */
	uint32_t acq_noise_restarts;        /* phase-1 windows ended early by FPV_ACQ_NOISE_N (diagnostic) */
	/* slicer (S7 units: Q15 * 7) */
	int low;
	uint32_t fall;
	int32_t thr, hyst;
	fpv_edge eq[FPV_EDGES];
	int eh, en;                         /* head, count */
	/* line PLL */
	int track;
	uint32_t next0h;                    /* Q8 */
	uint32_t nfrac;                     /* low 8 bits of the Q16 phase */
	int32_t period_q16;
	int run_hits, run_miss;
	int line;                           /* 1..625, 0 = field unknown */
	uint32_t last_broad;
	int have_broad;
	/* levels (polarity corrected, S7 units * 16) */
	int32_t sync16, blank16;
	int levels;
	/* status */
	int line_lock, field_lock;
	uint32_t lost_vn;                   /* vn at the last track loss (or acquisition end), pol_cfg 0 only */
	uint32_t slice_capped;              /* locked pushes cut at FPV_SLICE_EV_CAP events (diagnostic) */
	uint32_t reacqs;                    /* track losses that went back to acquisition (diagnostic) */
	uint32_t jumps;                     /* PLL re-anchored on a sync pulse outside the hit window (dropped samples) */
	uint32_t lines, hits, missed, relocks, vsyncs, field_resyncs, frames, seq;
} fpv_sync;

/* record hook: hdr is complete; the FPV_REC_N SM16 samples are ring[(hdr->s0 + k) & (FPV_RING - 1)] */
typedef void (*fpv_emit_fn)(const fpv_rec_hdr *hdr, const uint16_t *ring, void *ctx);

void fpv_sync_init(fpv_sync *s, int pol_cfg);
/* push FPV_PUSH (64) video samples as SM16 words (VSPA half_fixed: sign-magnitude; vector aligned on the VSPA);
 * handles every complete line */
void fpv_sync_push(fpv_sync *s, const uint16_t *v, fpv_emit_fn emit, void *ctx);

/* the host reference of the AU slice kernel: stores x into ring[l..l+63], fills io->h, adds the popcounts to io->cnt */
void fpv_slice_ref(const uint16_t *x, uint16_t *ring, uint32_t l, const int32_t c2[4], fpv_slice_io *io);

int fpv_row_of_line(int line);
int fpv_has_burst(int line);

#endif
