/* SPDX-License-Identifier: MPL-2.0 */
/* fpvrxd VSPA chain, stage 5 (see fpv_sync.h). Integer only. The per-sample part is the AU kernel on the VSPA
 * (kernels/slice/src/fpv_slice_au.sx) and fpv_slice_ref() on the host; everything else is shared. */
#include "fpv_sync.h"
#ifdef __VSPA__
#include <vspa/intrinsics.h>
#include "fpv_slice.h"
#endif

#define MASK (FPV_RING - 1u)
#define US(x10) ((int32_t)((x10) * FPV_US_Q8 / 10))   /* tenths of a microsecond -> Q8 samples */
#define D(a, b) ((int32_t)((uint32_t)(a) - (uint32_t)(b)))
#define S7MAX (7 * 32768)

static int iabs(int32_t x) { return x < 0 ? -x : x; }

int fpv_row_of_line(int line)
{
	if (line >= 23 && line <= 310) return 2 * (line - 23);
	if (line >= 336 && line <= 623) return 2 * (line - 336) + 1;
	return -1;
}

int fpv_has_burst(int line) { return (line >= 7 && line <= 310) || (line >= 320 && line <= 622); }

/* first-half pulse of a line is a normal line sync (pal_pulse(line, 0) == PULSE_H) */
static int h_pulse(int line) { return !(line <= 5 || (line >= 311 && line <= 318) || line >= 624); }

static void set_c2(fpv_sync *s, int32_t a, int32_t b, int32_t c, int32_t d, uint32_t inv);
static void set_locked_c2(fpv_sync *s);
static void acq_restart(fpv_sync *s);

void fpv_sync_init(fpv_sync *s, int pol_cfg)
{
	unsigned i;
	unsigned char *p = (unsigned char *)s;
	for (i = 0; i < sizeof(*s); i++) p[i] = 0;
	s->pol_cfg = pol_cfg;
	s->pol = pol_cfg;
	s->period_q16 = FPV_NOMINAL_Q16;
#ifdef __VSPA__
	fpv_slice_init(&s->io);
#endif
	if (s->pol) set_locked_c2(s);
	else acq_restart(s);
}

/* smoothed, polarity-corrected value at absolute sample j (sparse: only around an edge) */
static int32_t sv(const fpv_sync *s, uint32_t j)
{
	int32_t a = 0;
	int k;
	for (k = 0; k < FPV_SL; k++) a += fpv_sm16i(s->ring[(j - (uint32_t)k) & MASK]);
	return s->pol < 0 ? -a : a;
}

/* thresholds of the per-sample part (fpv_slice_io.h); applied to the AU constants at the next push */
static void set_c2(fpv_sync *s, int32_t a, int32_t b, int32_t c, int32_t d, uint32_t inv)
{
	s->c2[0] = a; s->c2[1] = b; s->c2[2] = c; s->c2[3] = d;
	s->inv = inv;
	s->c2_set = 0;
}

/* locked masks: q0 = a < lo, q1 = a > hi with a = pol * s7, lo/hi = thr -/+ hyst. pol = -1 turns a < lo into
 * s7 > -lo, the complement of 2 s7 < -2 lo + 1; "greater than" masks are complements (inv). */
static void set_locked_c2(fpv_sync *s)
{
	const int32_t lo = s->thr - s->hyst, hi = s->thr + s->hyst;
	if (s->pol > 0) set_c2(s, 2 * lo - 1, 2 * hi + 1, 2 * lo - 1, 2 * hi + 1, 0x2u);
	else set_c2(s, -2 * lo + 1, -2 * hi - 1, -2 * lo + 1, -2 * hi - 1, 0x1u);
}

static void set_thr(fpv_sync *s)
{
	int32_t depth = s->blank16 - s->sync16;
	if (depth < 16) depth = 16;
	s->thr = (s->sync16 + s->blank16) >> 5;           /* (sync + blank) / 2, S7 units */
	s->hyst = (depth * 123) >> 14;                    /* 0.12 * depth (123/1024) */
	set_locked_c2(s);
}

static void edge_push(fpv_sync *s, uint32_t tf, int32_t w)
{
	if (s->en == FPV_EDGES) { s->eh = (s->eh + 1) % FPV_EDGES; s->en--; }
	s->eq[(s->eh + s->en) % FPV_EDGES].tf = tf;
	s->eq[(s->eh + s->en) % FPV_EDGES].w = w;
	s->en++;
}

/* ---- the per-sample part (fpv_slice_io.h): host reference of the AU kernel (not built for the VSPA) ---- */
#ifndef __VSPA__
void fpv_slice_ref(const uint16_t *x, uint16_t *ring, uint32_t l, const int32_t c2[4], fpv_slice_io *io)
{
	int n, k, q;
	for (n = 0; n < FPV_PUSH; n++) ring[l + (uint32_t)n] = x[n];
	for (q = 0; q < 32; q++) io->h[q] = 0;
	for (n = 0; n < FPV_PUSH; n++) {
		int32_t a = 0;
		for (k = 0; k < FPV_SL; k++) a += fpv_sm16i(ring[(l + (uint32_t)n - (uint32_t)k) & MASK]);
		for (q = 0; q < 4; q++)
			if (2 * a < c2[q]) { io->h[FPV_HW(q, n >> 5)] |= 1u << (n & 31); io->cnt[q]++; }
	}
}
#endif

/* run the per-sample part on one push with the thresholds s->c2 (set by set_c2 when they change) */
static void slice_push(fpv_sync *s, const uint16_t *v)
{
	const uint32_t l = s->vn & MASK;
#ifdef __VSPA__
	if (!s->c2_set) { fpv_slice_thr(&s->io, s->c2); s->c2_set = 1; }   /* per threshold change (<= once per line) */
	fpv_slice_sx(v, s->ring + l, s->ring + ((l - FPV_PUSH) & MASK), &s->io);
#else
	fpv_slice_ref(v, s->ring, l, s->c2, &s->io);
#endif
}

/* lowest set lane >= pos of a 64-lane mask (m[0] lanes 0..31, m[1] lanes 32..63), -1 if none */
static int ctz32(uint32_t x)
{
#ifdef __VSPA__
	int e;
	x &= 0u - x;
	__ff1(e, x);
	return e;
#else
	return __builtin_ctz(x);
#endif
}
static int first_lane(uint32_t m0, uint32_t m1, int pos)
{
	if (pos < 32) {
		uint32_t b = m0 & (0xFFFFFFFFu << pos);
		if (b) return ctz32(b);
		pos = 32;
	}
	if (pos < 64) {
		uint32_t b = m1 & (0xFFFFFFFFu << (pos - 32));
		if (b) return 32 + ctz32(b);
	}
	return -1;
}
/* mask of threshold q, complemented if inv bit q is set */
#define MW(s, q, w) ((s)->io.h[FPV_HW(q, w)] ^ (((s)->inv >> (q) & 1u) ? 0xFFFFFFFFu : 0u))

/* ---- polarity: the 1 % / 99 % points of S7 over 100 lines, then pulse counting over 100 lines (both signs) ----
 * Phase 0 is a counted ternary search of the S7 distribution: FPV_ACQ_ROUNDS rounds of ACQ_RN pushes. In a round the
 * four masks carry two trial thresholds per quantile (mask q = s7 < t_q) and the slice kernel adds their popcounts
 * to io.cnt (all 64 lanes, nothing per push on the VCPU). At the round end each bracket (lo, hi], kept with
 * C(lo) < target <= C(hi) for C(t) = #(s7 < t), shrinks to the third that holds the first t with C(t) >= target.
 * 6 rounds take the 458 752-wide start bracket to 630 (log3); the result is the bracket's midpoint. */
#define ACQ_N 73728u   /* 100 lines = 1152 pushes: phase boundaries fall on push boundaries */
#define ACQ_RN (ACQ_N / FPV_ACQ_ROUNDS)                        /* samples per round: 192 pushes */
#define ACQ_T1 (ACQ_RN / 100u)                                 /* round targets: 1 % and 99 % of the samples */
#define ACQ_T99 (ACQ_RN - ACQ_RN / 100u)

/* the masks of the current round: two trial thresholds per bracket at its thirds */
static void acq_round_start(fpv_sync *s)
{
	int32_t t[4];
	int k;
	for (k = 0; k < 2; k++) {
		const int32_t lo = s->acq_br[2 * k], w = s->acq_br[2 * k + 1] - lo;
		t[2 * k] = lo + w / 3;
		t[2 * k + 1] = lo + (2 * w) / 3;
	}
	set_c2(s, 2 * t[0] - 1, 2 * t[1] - 1, 2 * t[2] - 1, 2 * t[3] - 1, 0);   /* mask q: 2 s7 < 2 t - 1  <=>  s7 < t */
	for (k = 0; k < 4; k++) s->io.cnt[k] = 0;
}

static void acq_restart(fpv_sync *s)
{
	s->acq_phase = 0;
	s->acq_n = 0;
	s->acq_round = 0;
	s->acq_capw = 0;
	s->acq_capn = 0;
	s->acq_br[0] = s->acq_br[2] = -S7MAX;                  /* C(-S7MAX) = 0 (|s7| <= 7 * 32767) */
	s->acq_br[1] = s->acq_br[3] = S7MAX;                   /* C(S7MAX) = all samples */
	acq_round_start(s);
}

/* round end: narrow both brackets with the counts C(t_q) of the trial thresholds */
static void acq_round_end(fpv_sync *s)
{
	static const uint32_t target[2] = { ACQ_T1, ACQ_T99 };
	int k;
	for (k = 0; k < 2; k++) {
		int32_t *br = &s->acq_br[2 * k];
		const int32_t w = br[1] - br[0], ta = br[0] + w / 3, tb = br[0] + (2 * w) / 3;
		if (s->io.cnt[2 * k] >= target[k]) br[1] = ta;
		else if (s->io.cnt[2 * k + 1] >= target[k]) { br[0] = ta; br[1] = tb; }
		else br[0] = tb;
	}
}

/* phase 1, one event at sample i: lt[k] / gt[k] = (v < thr_k) / (v > thr_k) with v = a (k = 0), -a (k = 1) */
static void acq_pulses(fpv_sync *s, uint32_t i, const int lt[2], const int gt[2])
{
	int k;
	for (k = 0; k < 2; k++) {
		if (!s->acq_low[k] && lt[k]) { s->acq_low[k] = 1; s->acq_tf[k] = i; }
		else if (s->acq_low[k] && gt[k]) {
			int32_t w = D(i, s->acq_tf[k]);
			s->acq_low[k] = 0;
			if (iabs(w * 10 - 47 * 1152 / 100) < 12 * 1152 / 100) {   /* |w - 4.7 us| < 1.2 us, in samples*10 */
				if (s->acq_have_last[k] && D(s->acq_tf[k], s->acq_last[k]) < 4000) {
					int32_t g = (int32_t)(((uint32_t)D(s->acq_tf[k], s->acq_last[k]) << 16) / 188744u);   /* gap, 1/256 line */
					int32_t f = g & 255;
					if ((f < 10 || f > 246) && g < 896) s->acq_cnt[k]++;
				}
				s->acq_last[k] = s->acq_tf[k];
				s->acq_have_last[k] = 1;
			}
		}
	}
}

static void acq_push(fpv_sync *s, const uint16_t *v)
{
	if (s->acq_phase == 0) {
		slice_push(s, v);                             /* masks unused: only the counts */
		s->acq_n += FPV_PUSH;
		if (s->acq_n == ACQ_RN * (uint32_t)(s->acq_round + 1)) {
			acq_round_end(s);
			if (++s->acq_round < FPV_ACQ_ROUNDS) {
				acq_round_start(s);
				return;
			}
			s->acq_lo = s->acq_br[0] + ((s->acq_br[1] - s->acq_br[0]) >> 1);
			s->acq_hi = s->acq_br[2] + ((s->acq_br[3] - s->acq_br[2]) >> 1);
			{
				int b;
				for (b = 0; b < 2; b++) { s->acq_low[b] = 0; s->acq_cnt[b] = 0; s->acq_have_last[b] = 0; }
			}
			s->acq_phase = 1;
			s->acq_n = 0;
			{
				/* phase 1 masks: q0 = a < t0, q1 = a > t0, q2 = a < -t1, q3 = a > -t1 (a = s7, raw) */
				const int32_t t0 = s->acq_lo + ((s->acq_hi - s->acq_lo) >> 2), t1 = -s->acq_hi + ((s->acq_hi - s->acq_lo) >> 2);
				set_c2(s, 2 * t0 - 1, 2 * t0 + 1, -2 * t1 - 1, -2 * t1 + 1, 0xAu);
			}
		}
		return;
	}
	{
		/* phase 1 (masks set at the phase switch): q0 = a < t0, q1 = a > t0, q2 = a < -t1, q3 = a > -t1.
		 * k = 0 (v = a): lt = q0, gt = q1; k = 1 (v = -a): lt = (a > -t1) = q3, gt = (a < -t1) = q2 */
		const uint32_t i0 = s->vn;
		uint32_t m[8];
		int pos = 0, q, nev = 0;
		slice_push(s, v);
		for (q = 0; q < 8; q++) m[q] = MW(s, q >> 1, q & 1);
		for (;;) {
			const int a = s->acq_low[0] ? 2 : 0, b = s->acq_low[1] ? 4 : 6;
			int lane = first_lane(m[a] | m[b], m[a + 1] | m[b + 1], pos);
			int lt[2], gt[2], w;
			uint32_t bit;
			if (lane < 0) break;
			if (++nev > FPV_ACQ_EV_CAP) {   /* noise: a sync pulse train never has this many; keep the walk bounded */
				s->acq_capped++;
				break;
			}
			w = lane >> 5;
			bit = 1u << (lane & 31);
			lt[0] = (m[0 + w] & bit) != 0; gt[0] = (m[2 + w] & bit) != 0;
			lt[1] = (m[6 + w] & bit) != 0; gt[1] = (m[4 + w] & bit) != 0;
			acq_pulses(s, i0 + (uint32_t)lane, lt, gt);
			pos = lane + 1;
		}
		if (FPV_ACQ_NOISE_N) {
			/* sliding window of the last 32 pushes: mostly capped = no video here, phase 0 is 12x cheaper */
			const uint32_t capped = nev > FPV_ACQ_EV_CAP;
			s->acq_capn += capped - (s->acq_capw >> 31);
			s->acq_capw = (s->acq_capw << 1) | capped;
			if (s->acq_capn >= FPV_ACQ_NOISE_N && s->acq_cnt[0] + s->acq_cnt[1] < 4) {   /* video seen: keep going */
				s->acq_noise_restarts++;
				acq_restart(s);
				return;
			}
		}
	}
	s->acq_n += FPV_PUSH;
	if (s->acq_n == ACQ_N) {
		int best = s->acq_cnt[0] >= s->acq_cnt[1] ? 0 : 1;
		if (s->acq_cnt[best] < 25) {        /* no video: start over */
			acq_restart(s);
			return;
		}
		s->pol = best == 0 ? 1 : -1;
		{
			int32_t lo = best == 0 ? s->acq_lo : -s->acq_hi, hi = best == 0 ? s->acq_hi : -s->acq_lo;
			s->sync16 = lo * 16;
			s->blank16 = lo * 16 + (((hi - lo) * 16 * 77) >> 8);   /* lo + 0.3 (hi - lo) */
		}
		set_thr(s);
		s->levels = 1;
		s->low = 0;
		s->lost_vn = s->vn;
	}
}

/* ---- slicer: edge detector with hysteresis on the smoothed video, fractional crossings ---- */
#define DLY_Q8 (((FPV_SL - 1) * 256) / 2)
/* polarity-corrected raw sample j */
static int32_t px(const fpv_sync *s, uint32_t j)
{
	int32_t x = fpv_sm16i(s->ring[j & MASK]);
	return s->pol < 0 ? -x : x;
}

/* one event at sample i: a fall (a < thr - hyst while high) or a rise (a > thr + hyst while low).
 * Walk back to the threshold crossing; sv(j - 1) = sv(j) - x[j] + x[j - 7] (exact), so a step costs two ring reads. */
static void slice_one(fpv_sync *s, uint32_t i)
{
	const int32_t th = s->thr;
	uint32_t j = i;
	int lim = 128;
	int32_t pa = sv(s, i - 1), pb = pa + px(s, i) - px(s, i - FPV_SL), frac;   /* sv(j - 1), sv(j) */
	if (!s->low) {
		while (lim-- && pa < th) { j--; pb = pa; pa = pa - px(s, j) + px(s, j - FPV_SL); }
		frac = pb != pa ? ((pa - th) << 8) / (pa - pb) : 0;
		s->fall = ((j - 1u) << 8) + (uint32_t)frac - DLY_Q8;
		s->low = 1;
	} else {
		uint32_t rise;
		int32_t w;
		while (lim-- && pa > th) { j--; pb = pa; pa = pa - px(s, j) + px(s, j - FPV_SL); }
		frac = pb != pa ? ((th - pa) << 8) / (pb - pa) : 0;
		rise = ((j - 1u) << 8) + (uint32_t)frac - DLY_Q8;
		s->low = 0;
		w = D(rise, s->fall);
		if (w > US(12)) edge_push(s, s->fall, w);
	}
}

/* mean of the polarity-corrected raw video over [t + a, t + b) (Q8 times), in S7 units * 16 */
static int32_t mean16(const fpv_sync *s, uint32_t t, int32_t a, int32_t b)
{
	/* Q8 times are sample indices modulo 2^24 (vn << 8 wraps every 2^24 video samples = 1.456 s): count the span
	 * modulo 2^24 too. A window straddling the wrap gave i0 ~ 2^24, i1 ~ 0 and a 2^32-iteration
	 * "i != i1" loop: the core froze at exactly vn = 3 * 2^24 (4.37 s) and never saw park_req again */
	const uint32_t i0 = (t + (uint32_t)a + 255u) >> 8;
	const uint32_t n = (((t + (uint32_t)b + 255u) >> 8) - i0) & 0xFFFFFFu;
	uint32_t i;
	int32_t sum = 0;
	for (i = 0; i < n; i++) sum += fpv_sm16i(s->ring[(i0 + i) & MASK]);   /* per line, ~49 samples */
	if (s->pol < 0) sum = -sum;
	return n ? (sum * 112) / (int32_t)n : 0;   /* * 7 (S7 units) * 16 */
}

static void run_lines(fpv_sync *s, fpv_emit_fn emit, void *ctx)
{
	const uint32_t end = s->vn << 8;
	for (;;) {
		int32_t period_q8, win;
		int hit = -1, k, jk;
		int32_t jbd;
		uint32_t jtf = 0;
		if (!s->track) {
			while (s->en && iabs(s->eq[s->eh].w - US(47)) > US(10)) { s->eh = (s->eh + 1) % FPV_EDGES; s->en--; }
			if (!s->en) break;
			s->next0h = s->eq[s->eh].tf;
			s->nfrac = 0;
			s->period_q16 = FPV_NOMINAL_Q16;
			s->track = 1;
			s->run_hits = s->run_miss = 0;
			s->line = 0;
			s->relocks++;
		}
		period_q8 = s->period_q16 >> 8;
		if (D(end, s->next0h + (uint32_t)period_q8 + (uint32_t)US(30)) < 0) break;
		win = s->run_hits >= 10 ? US(10) : US(25);
		/* jump candidate (FPV_JUMP): the nearest line sync pulse within half a line, from the edges the pop drops
		 * (early: samples lost) and the ones the window scan passes over */
		jk = FPV_JUMP && s->run_hits >= 10 && h_pulse(s->line) ? 0 : -2;
		jbd = period_q8 >> 1;
		while (s->en && D(s->eq[s->eh].tf, s->next0h - (uint32_t)win) < 0) {
			if (jk > -2) {
				const int32_t d = D(s->eq[s->eh].tf, s->next0h);
				if (-d < jbd && iabs(s->eq[s->eh].w - US(47)) <= US(10)) { jbd = -d; jk = 1; jtf = s->eq[s->eh].tf; }
			}
			s->eh = (s->eh + 1) % FPV_EDGES;
			s->en--;
		}
		for (k = 0; k < s->en; k++) {
			const fpv_edge *e = &s->eq[(s->eh + k) % FPV_EDGES];
			int32_t d = D(e->tf, s->next0h);
			if (d > period_q8) break;
			if (iabs(d) <= win && hit < 0) hit = k;
			if (jk > -2 && d > win && d < jbd && iabs(e->w - US(47)) <= US(10)) { jbd = d; jk = 1; jtf = e->tf; }
			if (e->w > US(150) && (!s->have_broad || D(e->tf, s->last_broad + (uint32_t)(period_q8 >> 2)) > 0)) {
				if (!s->have_broad || D(e->tf, s->last_broad) > 4 * period_q8) {
					int want = 0;
					if (iabs(d) * 10 < period_q8) want = 1;
					else if (iabs(d - (period_q8 >> 1)) * 10 < period_q8) want = 313;
					if (want) {
						s->vsyncs++;
						if (s->line != want) {
							if (s->line) s->field_resyncs++;
							s->line = want;
						}
					}
				}
				s->last_broad = e->tf;
				s->have_broad = 1;
			}
		}
		if (hit < 0 && jk > 0) {
			/* no pulse in the window but a line sync pulse within half a line: the stream lost samples:
			 * an RX overrun drops >= 512 input samples = 5.6 us; the PLL then missed 40 lines and the relock
			 * waited up to a field for the vertical sync. Re-anchor on it at once and keep the line count. It
			 * still counts as a miss: only a hit on the next line keeps the lock, which noise cannot do */
			s->next0h = jtf;
			s->jumps++;
		}
		if (hit >= 0) {
			int32_t err = D(s->eq[(s->eh + hit) % FPV_EDGES].tf, s->next0h);
			s->next0h += (uint32_t)((err * 77) >> 8);          /* 0.3 * err */
			s->period_q16 += (err * 131) >> 8;                  /* 0.002 * err, Q8 -> Q16 */
			if (s->period_q16 > FPV_NOMINAL_Q16 + 96637) s->period_q16 = FPV_NOMINAL_Q16 + 96637;
			if (s->period_q16 < FPV_NOMINAL_Q16 - 96637) s->period_q16 = FPV_NOMINAL_Q16 - 96637;
			s->run_hits++;
			s->run_miss = 0;
			s->hits++;
		} else {
			s->run_miss++;
			s->missed++;
			if (s->run_miss > 40) {
				s->lost_vn = s->vn;
				s->track = 0;
				s->run_hits = 0;
				s->line = 0;
				s->line_lock = s->field_lock = 0;
				continue;
			}
		}
		s->line_lock = s->run_hits >= 10 || (s->run_hits > 0 && s->run_miss < 3 && s->line_lock);
		s->field_lock = s->line_lock && s->line > 0;
		s->lines++;
		if (s->line > 0) {
			if (h_pulse(s->line) && s->line > 6 && hit >= 0) {   /* levels from found pulses only: a coasting
				                                                       * PLL must not walk them off */
				int32_t tip = mean16(s, s->next0h, US(10), US(40)), porch = mean16(s, s->next0h, US(83), US(95));
				if (s->levels) {
					s->sync16 += ((tip - s->sync16) * 13) >> 8;      /* 0.05 */
					s->blank16 += ((porch - s->blank16) * 13) >> 8;
				} else {
					s->sync16 = tip;
					s->blank16 = porch;
				}
				s->levels = 1;
				set_thr(s);
			}
			if (s->field_lock && emit) {
				int row = fpv_row_of_line(s->line);
				if (row >= 0 || fpv_has_burst(s->line)) {
					fpv_rec_hdr h;
					uint32_t dq = end - s->next0h;                         /* Q8, > 0 */
					uint32_t i0 = s->vn - ((dq + 255u) >> 8);              /* floor(0H), absolute */
					h.seq = s->seq++;
					h.line = (uint16_t)s->line;
					h.row = (int16_t)row;
					h.flags = (s->line_lock ? FPV_RF_LINE_LOCK : 0) | FPV_RF_FIELD_LOCK |
						  (fpv_has_burst(s->line) ? FPV_RF_BURST : 0) | (s->pol < 0 ? FPV_RF_POL_NEG : 0) |
						  (s->frames << FPV_RF_FRAME_SHIFT);
					h.s0 = i0 - FPV_REC_PRE;
					h.t0_q16 = (int32_t)(((s->next0h & 255u) << 8) | s->nfrac) + (FPV_REC_PRE << 16);
					h.period_q16 = s->period_q16;
					h.sync_q4 = s->sync16 / 7;
					h.blank_q4 = s->blank16 / 7;
					emit(&h, s->ring, ctx);
				}
			}
			if (s->line == 623) s->frames++;
			s->line = s->line % 625 + 1;
		}
		{
			uint32_t sum = s->nfrac + (uint32_t)s->period_q16;
			s->next0h += sum >> 8;
			s->nfrac = sum & 255u;
		}
	}
}

void fpv_sync_push(fpv_sync *s, const uint16_t *v, fpv_emit_fn emit, void *ctx)
{
	if (!s->pol) {
		acq_push(s, v);
	} else {
		/* locked: q0 = a < lo, q1 = a > hi (set_locked_c2; thr/hyst change only in run_lines, after the push) */
		const uint32_t i0 = s->vn;
		uint32_t x0, x1, m[4];
		int pos = 0, nev = 0;
		slice_push(s, v);
		x0 = (s->inv & 1u) ? 0xFFFFFFFFu : 0u;
		x1 = (s->inv & 2u) ? 0xFFFFFFFFu : 0u;
		m[0] = s->io.h[FPV_HW(0, 0)] ^ x0; m[1] = s->io.h[FPV_HW(0, 1)] ^ x0;   /* a < lo */
		m[2] = s->io.h[FPV_HW(1, 0)] ^ x1; m[3] = s->io.h[FPV_HW(1, 1)] ^ x1;   /* a > hi */
		for (;;) {
			const int q = s->low ? 2 : 0;
			int lane;
			if (!(m[q] | m[q + 1])) break;                 /* the common case: no event left in this push */
			lane = first_lane(m[q], m[q + 1], pos);
			if (lane < 0) break;
			if (++nev > FPV_SLICE_EV_CAP) {   /* not a sync pulse train: keep the scalar walk bounded */
				s->slice_capped++;
				break;
			}
			slice_one(s, i0 + (uint32_t)lane);
			pos = lane + 1;
		}
	}
	s->vn += FPV_PUSH;
	/* no line lock for FPV_RELOCK_N samples after a track loss (signal gone, level or polarity change, samples
	 * dropped): back to acquisition, which re-derives polarity and levels */
	if (s->pol && !s->pol_cfg && !s->track && D(s->vn, s->lost_vn) >= (int32_t)FPV_RELOCK_N) {
		s->pol = 0;
		s->levels = 0;
		s->low = 0;
		s->en = 0;
		s->line = 0;
		s->line_lock = s->field_lock = 0;
		s->reacqs++;
		acq_restart(s);
		return;
	}
	/* run_lines' own first test, inline: while tracking, nothing to do until the next line plus 3 us is in */
	if (s->pol && !(s->track && D(s->vn << 8, s->next0h + (uint32_t)(s->period_q16 >> 8) + (uint32_t)US(30)) < 0))
		run_lines(s, emit, ctx);
}
