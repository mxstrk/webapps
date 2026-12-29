/* SPDX-License-Identifier: MPL-2.0 */
/*
 * HDZ-B VSPA image: RX pump (AXIQ DMA ring at 54 MSps), one TRACK symbol per OFDM symbol (kernels/chain hdz_track),
 * record DMA into the host ring. See include/hdz_img.h for the data flow.
 *
 * Every register access goes through the vendor vspa-sdk inline functions (dmac.h, axiq.h, ccnt.h). On the ISS (-DHDZ_ISS) iss/hdz_iss_io.h turns __ip_read/__ip_write into calls of the peripheral model.
 */
#ifdef HDZ_ISS
#include "hdz_iss_io.h"
#endif
#include <stddef.h>
#include <stdint.h>
#include <vspa/intrinsics.h>
#include "vspa.h"
#include "chip.h"
#include "vcpu.h"
#include "gpio.h"
#include "iohw.h"
#include "dmac.h"
#include "axiq.h"
#include "ccnt.h"
#include "decimator.h"
#include "hdz_chain.h"
#include "hdz_hb54_taps.h"
#include "hdz_img.h"

#ifdef HDZ_ISS
#define SEC_IPPU
#define SEC_VCPU
#else
#define SEC_IPPU __attribute__((section(".ippu_dmem")))
#define SEC_VCPU __attribute__((section(".vcpu_dmem")))
#endif

_VSPA_VECTOR_ALIGN volatile hdz_img_t hdz_img SEC_VCPU;

/* RX landing ring: DMA destination, read only by the decimator inside hdz_track (rule 33: the decimator is A/B-clean
 * from IPPU DMEM). Stream sample n (counted from the first sample after the FIFO enable) is at ring[n % HDZ_RING_W]. */
uint32_t hdz_rx_ring[HDZ_RING_W] SEC_IPPU _VSPA_VECTOR_ALIGN;
#if HDZ_IMG_TX
/* DAC slots: AU destination (interpolator) and DMA source (both work from IPPU) */
uint32_t hdz_tx_slot[HDZ_TX_SLOTS * HDZ_TX_SEG] SEC_IPPU _VSPA_VECTOR_ALIGN;
#endif
#ifndef HDZ_ISS   /* the ISS has no 16-KB IPPU limit; the silicon build must fit */
typedef char hdz_ippu_fits[(sizeof(uint32_t) * (HDZ_RING_W
#if HDZ_IMG_TX
                                                + HDZ_TX_SLOTS * HDZ_TX_SEG
#endif
                                                ) <= HDZ_IPPU_BYTES) ? 1 : -1];
#endif
typedef char hdz_ring_ok[(HDZ_RING_W % 32 == 0) ? 1 : -1];
/* stream-index rebase (hdz_rebase): before 2 t_int (54 MS/s) passes 2^32. n (27 MS/s) is a multiple of HDZ_RING_W / 2
 * (so 2 n is a multiple of the ring and of the slot count x HDZ_RX_SEG) and of 16; ~2^29 = every 39.8 s at 27 MS/s */
#ifndef HDZ_REBASE_AT
#define HDZ_REBASE_AT 0x40000000u
#endif
#ifndef HDZ_REBASE_N
#define HDZ_REBASE_N ((0x20000000u / (HDZ_RING_W / 2u)) * (HDZ_RING_W / 2u))
#endif
typedef char hdz_rebase_ok[(HDZ_REBASE_N % 16u == 0 && (2u * HDZ_REBASE_N) % HDZ_RING_W == 0 &&
                            (2u * HDZ_REBASE_N) % HDZ_RX_SEG == 0) ? 1 : -1];

/* vendor decimator globals (as kernels/chain/tests/test_chain.c): hb54 taps. The scratch is only used by the 4x/8x
 * kernels (decimator_asm.sx: decimator_2x_x32hf never touches it); one line keeps the symbol for the link and saves
 * 896 B of VCPU DMEM against the header's 4-line size. */
/* non-const: ACQ writes G * hb54 here as its AGC and leaves it frozen for TRACK */
uint32_t DECIM_FLT_BUFF[DECIM_FLT_LEN] _VSPA_VECTOR_ALIGN = { HDZ_HB54_TAPS_U32 };
cfixed16_t DECIM_4X_SCRATCH_MEM[DECIM_SAMP_PER_LINE] _VSPA_VECTOR_ALIGN;

/* records: ONE staging record (5 DMEM lines; VCPU DMEM is at its limit with the chain's buffers).
 * hdz_track writes it directly; the previous record's slot DMA (~1 k cycles) has finished long before the next symbol
 * (16 896 cycles later), and track_poll waits for it if not. + the ring head */
#define STAGE_W 160u
/* HDZ_REC_OFF 4: rec = rec_stage + 4, so rec + 4 is 8-word (32 B) aligned and hdz_qam16_sx's `st h` stores straight
 * into the record (otherwise the chain copies 128 words on the VCPU, ~300-640 cycles). The slot DMA then
 * reads from rec_stage + 16 B: the VSPA DMA needs >= 16-B alignment (128-bit AXI; isa
 * 06_dma_controller 7.1.7), and 528 B = 33 x 16 B. STAGE_W 160 >= 4 + 132. */
/* DEFAULT 4 since chain final (2026-12-19 late; 5 520 vs 6 164 cycles). An earlier chain WIP diverged at symbol 6
 * with 4/12; re-test 0 with HDZ_IMG_DEFS="HDZ_REC_OFF=0". */
#ifndef HDZ_REC_OFF
#define HDZ_REC_OFF 4u
#endif
#ifdef HDZ_HAVE_ACQ
_VSPA_VECTOR_ALIGN static uint32_t rec_stage[STAGE_W];   /* also the ACQ home (5 lines, untouched between ACQ calls) */
#else
/* VCPU DMEM (INJECT / host-assisted ACQ builds): the staging record lives in the chain's hdz_uw, last 5 lines. That
 * is legal because (1) between hdz_track calls hdz_uw is dead (hdz_chain.h) and track_poll waits for the record DMA
 * before the next call, and (2) inside hdz_track the record is written only at the very end (hdz_chain.c: rec + 4 by
 * hdz_qam16_sx from hdz_dbuf, rec[0..3] last), when hdz_work is dead too (its last readers are the S7 ymul8 loop; the
 * unaligned-rec fallback hdz_bits is hdz_u + 0, not this tail). ISS gate: records bit-exact. */
#define rec_stage (hdz_uw + (8u * 32u + 32u * 32u) - STAGE_W)
typedef char hdz_stage_fits[((8u * 32u + 32u * 32u) - STAGE_W) % 32u == 0u ? 1 : -1];
#endif
/* (IPPU is full with 3 072 ring + 4 x 256 DAC words in the TX + YIELD build) */
_VSPA_VECTOR_ALIGN static hdz_ring_head rec_head;
static hdz_state_t st;

#if HDZ_IMG_TX
/* TX: fetch slot (AU source: VCPU DMEM), interpolator history (1 line) and taps (ip54 = 2 x hb54, kernel order) */
#if HDZ_IMG_TX_X2
#include "hdz_ip54_taps.h"
_VSPA_VECTOR_ALIGN static uint32_t tx_bb[HDZ_TX_BB];
_VSPA_VECTOR_ALIGN static uint32_t tx_hist[32];
_VSPA_VECTOR_ALIGN static uint32_t tx_taps[32] = { HDZ_IP54_TAPS_U32 };
extern void X2_interp_tap32_filter(void *out, void *in, unsigned n, void *hist, float *taps);
#define TX_READY s_interp          /* slots ready to play */
#else
#define TX_READY s_fetched
#endif
static int s_fetch_busy;
static uint32_t s_fetch, s_fetched, s_interp, s_played, s_tx_done, s_dacctrl;
static uint32_t s_fpost[HDZ_TX_SLOTS];      /* B: post time of each slot's fetch (fetch latency diag) */
#define DAC_MASK (1u << HDZ_CH_DAC)
#define FETCH_MASK (1u << HDZ_CH_FETCH)
#define FETCH2_MASK (1u << HDZ_CH_FETCH2)
#endif
static int s_tx_on;
/* raw dump (host-assisted acquisition) */
#define DUMP_MASK (1u << HDZ_CH_DUMP)
static int s_dump_on;
static uint32_t s_dump_k0;

/* ---- RX state ---- */
static const uint32_t rx_dma_chan[4] = { 0x2, 0x4, 0x1, 0x3 };
static const enum axiq_fifo_e rx_fifo[4] = { AXIQ_FIFO_RX1, AXIQ_FIFO_RX3, AXIQ_FIFO_RX0, AXIQ_FIFO_RX2 };
static const uint32_t rx_axi_addr[4] = { 0x44002000, 0x44004000, 0x44001000, 0x44003000 };
#define SEG_BYTES (HDZ_RX_SEG * 4)
#define ARM_SPIN_LIMIT 2000000u
#define REC_MASK (1u << HDZ_CH_REC)
#define HEAD_MASK (1u << HDZ_CH_HEAD)
#define OUR_WR_MASK (REC_MASK | HEAD_MASK | (1u << HDZ_CH_DUMP))

static uint32_t s_chan, s_mask, s_axi, s_rdctrl;
static enum axiq_fifo_e s_fifo;
static uint32_t s_posted, s_landed;          /* RX commands posted / landed since start (segments) */
static uint32_t s_need;                      /* lowest stream sample still needed (TRACK: next span start) */
static int s_need_valid;
static int s_rec_busy, s_head_busy, s_head_dirty;
static uint32_t s_prod, s_rec_seq;           /* head.prod = last written seq + 1; seq of the record in flight */

/* ---- cycle accounting ---- */
static uint32_t s_sym_busy;

static inline uint32_t now(void) { return (uint32_t)ccnt_read_lsb32(); }

/* ======================================================================================================== */
/* acquisition hook (stub until ACQ is built)                                                               */
/* ======================================================================================================== */

#ifdef HDZ_HAVE_ACQ
/* a step starts only in a pass that reaped a landing AND follows a short pass: then the landing is at most ACQ_FRESH
 * cycles old and the two queued RX commands still cover >= 8 192 - ACQ_FRESH cycles (DECIDE's two calls come back
 * to back: the second one, after the first's long pass, saw a stale latch and lost a segment, ISS --acq) */
#define ACQ_FRESH 1500u
static uint32_t s_prev_pass;
/* acquisition: no static data of its own; its memory aliases buffers that are dead in ACQ:
 * the chain's per-symbol scratch (hdz_chain.c: "between two hdz_track calls nothing of hdz_dbuf, hdz_work, hdz_u,
 * hdz_qbr is live") and, for home (5 lines), the record staging buffer (no records in ACQ; a re-acquisition must wait
 * for the record DMA first). */
#include "hdz_acq.h"
/* hdz_dbuf (33 lines) and hdz_work (32) come from hdz_chain.h. e must be 16 CONTIGUOUS lines (hdz_acq ignores
 * e[1]/ne0): hdz_u is only 8 lines and is followed by hdz_work (= z32), so e is an own buffer (2 KB VCPU, HDZ_HAVE_ACQ
 * builds only; the first silicon build has no on-VSPA ACQ). With e[0] = hdz_u, E overlapped z32 (C) -> wrong d/p0. */
_VSPA_VECTOR_ALIGN static uint32_t acq_e[16 * 32];
typedef char hdz_home_fits[(STAGE_W >= 32u * HDZ_ACQ_HOME_LINES) ? 1 : -1];
#define ACQ_LOW 2176u                        /* a call reads nothing below need - 2176 (54 MS/s words) */
static hdz_acq_t *s_acq;
static int32_t s_acq_k;                      /* AGC gain index, kept across re-acquisitions */
static void acq_begin(uint32_t n27)
{
	hdz_acq_mem_t m;
	m.x33 = hdz_dbuf;                        /* 33 lines */
	m.z32 = hdz_work;                        /* 32 lines */
	m.e[0] = acq_e;                          /* 16 contiguous lines */
	m.ne0 = 15;
	m.e[1] = acq_e + 15 * 32;
	m.home = rec_stage;                      /* 5 lines = STAGE_W 160 words */
	s_acq = hdz_acq_init(&m, n27, s_acq_k);
	hdz_img.state = HDZ_IMG_ACQ;
	s_need = hdz_acq_need(s_acq) - ACQ_LOW;
	s_need_valid = 1;
}
#else
int hdz_acq_poll(const uint32_t *ring, uint32_t ring_w, uint32_t landed, uint32_t *t_hi, uint32_t *t_lo, uint32_t *f,
                 uint32_t *p0)
{
	(void)ring; (void)ring_w; (void)landed; (void)t_hi; (void)t_lo; (void)f; (void)p0;
	return 0;
}
void hdz_acq_reset(void) {}
#endif

/* ======================================================================================================== */
/* records (slot write on 0xC, then the head on 0xD after the slot write completed)       */
/* ======================================================================================================== */


/* cold DMA posts (start, records, ring head, dump) share one copy of the four register writes: PRAM is full */
static __attribute__((noinline)) void dma_cold(uint32_t ctrl, uint32_t cnt, uint32_t axi, uint32_t dmem)
{
	dmac_enable(ctrl, cnt, axi, dmem);
}

static void head_post(void)
{
	rec_head.prod = s_prod;
	rec_head.lost = hdz_img.rec_lost;
	rec_head.rx_ovr = hdz_img.rx_ovr;
	rec_head.sym_lost = hdz_img.sym_lost;
	rec_head.state = hdz_img.state;
	rec_head.cyc_sym_max = hdz_img.cyc_sym_max;
	dma_cold(DMAC_WR | HDZ_CH_HEAD, sizeof(rec_head) * 2, hdz_img.rec_base, 2 * (uint32_t)&rec_head);
	s_head_busy = 1;
	s_head_dirty = 0;
}

static int rec_poll_c(uint32_t comp)
{
	int work = 0;
	if (s_rec_busy && (comp & REC_MASK)) {
		dmac_clear_complete(REC_MASK);
		s_rec_busy = 0;
		s_prod = s_rec_seq + 1;
		s_head_dirty = 1;
		work = 1;
	}
	if (s_head_busy && (comp & HEAD_MASK)) {
		dmac_clear_complete(HEAD_MASK);
		s_head_busy = 0;
	}
	if (s_head_dirty && !s_head_busy && !s_rec_busy) {
		head_post();
		work = 1;
	}
	return work;
}

static void rec_emit(const uint32_t *rec, uint32_t seq)
{
	uint32_t slot;
	if (s_rec_busy)
		rec_poll_c((uint32_t)dmac_is_complete(REC_MASK | HEAD_MASK));
	if (!hdz_img.rec_slots || s_rec_busy) {
		hdz_img.rec_lost++;
		return;
	}
	slot = seq & (hdz_img.rec_slots - 1);
	dma_cold(DMAC_WR | HDZ_CH_REC, HDZ_REC_BYTES,
	            hdz_img.rec_base + HDZ_RING_SLOT_OFF + slot * HDZ_REC_STRIDE, 2 * (uint32_t)rec);
	s_rec_busy = 1;
	s_rec_seq = seq;
	hdz_img.records++;
}

/* ======================================================================================================== */
/* RX                                                                                                       */
/* ======================================================================================================== */

/* post while fewer than HDZ_RX_AHEAD commands are in flight and the slot does not hold a sample still needed:
 * segment k covers stream samples [512 k, 512 k + 512) at ring slot k % 8; it may be written once
 * 512 (k + 1) <= need + HDZ_RING_W */
static void rx_post(void)
{
	while (s_posted - s_landed < HDZ_RX_AHEAD && dmac_is_available(s_mask)) {
		if (s_need_valid && (int32_t)((s_posted + 1) * HDZ_RX_SEG - (s_need + HDZ_RING_W)) > 0)
			break;
		dmac_enable(s_rdctrl, SEG_BYTES, s_axi, 2 * (uint32_t)&hdz_rx_ring[(s_posted % HDZ_RX_SLOTS) * HDZ_RX_SEG]);
		s_posted++;
	}
	hdz_img.rx_posted = s_posted;
}

/* landed = posted - in flight (DMA_FIFO_STAT bit clear: 2 in flight, else 1); the completion bit only says "look now"
 * (one latch per channel) */
static void rx_reap(void)
{
	uint32_t l;
	dmac_clear_complete(s_mask);
	dmac_clear_event(s_mask);
	l = s_posted - (dmac_is_available(s_mask) ? 1u : 2u);
	if ((int32_t)(l - s_landed) > 0)
		s_landed = l;
	hdz_img.rx_landed = s_landed;
	if (dmac_errxfr(s_mask)) {
		dmac_clear_errxfr(s_mask);
		hdz_img.dma_xfr_err++;
	}
}

/* span of the next TRACK symbol: [2 a27 - 32, 2 a27 + 2112) in 54 MS/s stream samples (hdz_track: w = round(t) + 24,
 * a27 = w & ~15, decimator input at 2 a27, 31 samples of history in front) */
static uint32_t span_a54(void)
{
	const uint32_t w = st.t_int + (st.t_frac >= 0x80000000u) + 24;   /* as hdz_track (model v3: (t + 2^31) >> 32) */
	return 2u * (w & ~15u);
}

/* shift the RX stream counters by 2 HDZ_REBASE_N samples (a multiple of the ring: slot mapping unchanged). Without it
 * s_landed * HDZ_RX_SEG wraps 2^32 after 79.5 s, and 2^32 is not a multiple of HDZ_RING_W (3 072): a stream index from
 * the counters would then name the wrong ring sample. TRACK calls it with hdz_rebase; ACQ/wait states on their own. */
static __attribute__((noinline)) void rx_rebase_n(uint32_t n27)
{
	const uint32_t segs = 2u * n27 / HDZ_RX_SEG;
	s_posted -= segs;
	s_landed -= segs;
	s_dump_k0 -= segs;                  /* (s_need: TRACK recomputes it, the ACQ wait state has none) */
	hdz_img.rebases++;
}

#define rx_rebase() rx_rebase_n(HDZ_REBASE_N)
#ifdef HDZ_HAVE_ACQ
/* on-VSPA ACQ rebase: default as TRACK (54 MS/s index >= 2^31, by 2 HDZ_REBASE_N); the ISS gate `--acq --acq-rebase`
 * forces small values (several rebases inside one acquisition) */
#ifndef HDZ_ACQ_REBASE_AT54
#define HDZ_ACQ_REBASE_AT54 (2u * HDZ_REBASE_AT)
#endif
#ifndef HDZ_ACQ_REBASE_N
#define HDZ_ACQ_REBASE_N HDZ_REBASE_N
#endif
typedef char hdz_acq_rebase_ok[(HDZ_ACQ_REBASE_N % 16u == 0 && (2u * HDZ_ACQ_REBASE_N) % HDZ_RING_W == 0) ? 1 : -1];
#endif

static void track_start(uint32_t t_hi, uint32_t t_lo, uint32_t f, uint32_t p0)
{
	hdz_init(&st, t_hi, t_lo, f, p0 & 3);
	hdz_img.state = HDZ_IMG_TRACK;
	s_need = span_a54() - HDZ_SPAN_PRE;
	s_need_valid = 1;
	s_sym_busy = 0;
}
/* TRACK from the control block's inj_* (start-time HDZ_CTRL_INJECT and the runtime inj_req handshake): one copy */
static __attribute__((noinline)) void track_inj(void)
{
	track_start(hdz_img.inj_t_hi, hdz_img.inj_t_lo, hdz_img.inj_f, hdz_img.inj_p0);
}

static void rx_start(void)
{
	uint32_t i, idx = hdz_img.rx_index & 0x3, spins = 0;

	s_chan = rx_dma_chan[idx];
	s_mask = 1u << s_chan;
	s_fifo = rx_fifo[idx];
	s_axi = rx_axi_addr[idx];
	s_rdctrl = DMAC_RDC | DMAC_FIFO | s_chan;
	for (i = 0; i < HDZ_RING_W; i++)
		hdz_rx_ring[i] = 0;
#ifdef HDZ_HAVE_ACQ
	/* acquisition init (state, tables, taps: several k cycles) BEFORE the FIFO is armed: a segment lost after the arm
	 * shifts the image's stream index against the ADC (ISS gate: stream index 0 = first ADC sample) */
	if (!(hdz_img.ctrl & HDZ_CTRL_INJECT)) {
		s_acq_k = 0;
		acq_begin(64u);                      /* 27 MS/s index 64 */
	}
#endif

	dmac_reset(s_mask | OUR_WR_MASK);
	axiq_fifo_rx_disable(AXIQ_BANK_0, s_fifo);
	dma_cold(DMAC_FIFO_RESET | DMAC_RD | DMAC_WRC | s_chan, SEG_BYTES, s_axi, 2 * (uint32_t)hdz_rx_ring);
	while ((!dmac_is_complete(s_mask) || !dmac_errxfr(s_mask)) && spins < ARM_SPIN_LIMIT)
		spins++;
	hdz_img.arm_spins = spins;
	dmac_clear_complete(s_mask);
	if (spins >= ARM_SPIN_LIMIT) {
		hdz_img.state = HDZ_IMG_ARM_FAILED;
		return;
	}
	axiq_fifo_rx_cr(AXIQ_BANK_0, s_fifo, AXIQ_CR_FIELD_IQ_SWAP,
	                (hdz_img.ctrl & HDZ_CTRL_IQSWAP) ? AXIQ_CR_IQ_SWAP_ON : AXIQ_CR_IQ_SWAP_OFF);
	axiq_fifo_rx_enable(AXIQ_BANK_0, s_fifo);
	axiq_fifo_rx_cr(AXIQ_BANK_0, s_fifo, AXIQ_CR_CLRERR, AXIQ_CR_CLRERR);
	axiq_fifo_rx_cr(AXIQ_BANK_0, s_fifo, AXIQ_CR_CLRERR, 0);
	dmac_clear_errxfr(s_mask | OUR_WR_MASK);

	s_posted = s_landed = 0;
	s_rec_busy = s_head_busy = s_head_dirty = 0;
	s_prod = 0;
	hdz_img.rx_posted = hdz_img.rx_landed = 0;
	hdz_img.rx_ovr = 0;
	hdz_img.rx_ovr_first = 0xFFFFFFFFu;
	hdz_img.symbols = hdz_img.decided = hdz_img.records = hdz_img.rec_lost = hdz_img.sym_lost = 0;
	hdz_img.acq_polls = hdz_img.backlog_max = hdz_img.rec_wait = hdz_img.cyc_acq_max = 0;
	hdz_img.cyc_pass_max = hdz_img.cyc_track_max = hdz_img.cyc_track_last = 0;
	hdz_img.cyc_sym_max = hdz_img.cyc_sym_last = hdz_img.cyc_busy_lo = 0;
	rec_head.magic = HDZ_RING_MAGIC;
	rec_head.version = HDZ_RING_VERSION;
	rec_head.slot_bytes = HDZ_REC_BYTES;
	rec_head.slot_stride = HDZ_REC_STRIDE;
	rec_head.slots = hdz_img.rec_slots;
	hdz_img.starts++;
	s_dump_on = 0;                          /* a pending dump_req starts with this run */
	hdz_img.inj_ack = hdz_img.inj_req;      /* injects count from here on (start-time inject: HDZ_CTRL_INJECT) */
	if (hdz_img.ctrl & HDZ_CTRL_INJECT) {
		track_inj();
	} else {
#ifdef HDZ_HAVE_ACQ
		hdz_img.state = HDZ_IMG_ACQ;         /* acq_begin ran before the arm */
#else
		hdz_acq_reset();
		hdz_img.state = HDZ_IMG_ACQ;
		s_need_valid = 0;
#endif
	}
	if (hdz_img.rec_slots)
		head_post();                    /* the host sees prod = 0 and the geometry before the first record */
	rx_post();
}

static void rx_stop(void)
{
	if (hdz_img.state == HDZ_IMG_ACQ || hdz_img.state == HDZ_IMG_TRACK) {
		dmac_abort(s_mask | OUR_WR_MASK);
		dmac_clear_complete(s_mask | OUR_WR_MASK);
		dmac_clear_event(s_mask);
		axiq_fifo_rx_disable(AXIQ_BANK_0, s_fifo);
	}
	s_rec_busy = s_head_busy = s_head_dirty = 0;
	hdz_img.state = HDZ_IMG_IDLE;
}

#ifdef HDZ_YIELD
/* called by hdz_track between its stages (VCPU only: DMA bookkeeping, no AU, no chain buffers). Keeps the RX queue
 * (and the DAC queue) full while one symbol is processed; s_need still protects the span being processed. */
#if HDZ_IMG_TX && !HDZ_IMG_TX_X2
static int tx_poll(uint32_t comp);
#endif
static int s_ytrack;                 /* 1: inside hdz_track before its first yield; 2: after it */
#undef DBG_CHECK
#ifdef HDZ_DBG    /* ISS-only RX-check trace (-DHDZ_DBG; costs image cycles, so not in the budget runs) */
uint32_t hdz_dbg_gap_max, hdz_dbg_gap_where, hdz_dbg_gap_t;   /* longest stretch between two RX checks (ISS only) */
static uint32_t dbg_last, dbg_last_id, dbg_yn;
uint32_t hdz_dbg_ring[32][4], hdz_dbg_n;
static void dbg_check(uint32_t id)
{
	const uint32_t t = now();
	{
		uint32_t *e = hdz_dbg_ring[hdz_dbg_n++ & 31u];
		e[0] = t;
		e[1] = id | ((uint32_t)dmac_is_complete(s_mask) ? 0x100u : 0u) | (dmac_is_available(s_mask) ? 0x200u : 0u);
		e[2] = s_posted;
		e[3] = s_landed;
	}
	if (dbg_last && t - dbg_last > hdz_dbg_gap_max) {
		hdz_dbg_gap_max = t - dbg_last;
		hdz_dbg_gap_where = dbg_last_id * 10u + id;
		hdz_dbg_gap_t = t;
	}
	dbg_last = t;
	dbg_last_id = id;
}
#define DBG_CHECK(id) dbg_check(id)
#else
#define DBG_CHECK(id) do {} while (0)
#endif
static uint32_t s_span_lo;
static void pump(void);
void hdz_yield(void)
{
#ifdef HDZ_DBG
	DBG_CHECK(1u + (dbg_yn++ & 7u));
#endif
	if (s_ytrack == 1) {
		/* the first yield comes after S1 decimation: the span is free from here on (hdz_chain.c). The next span
		 * starts at >= lo + 2 112 - 32 (a27 moves by 1 056 +- 16 per symbol): protect from lo + 2 048 instead, so RX
		 * can run on through the rest of hdz_track (a 3 072-word ring holds only 896 words past the span) */
		s_need = s_span_lo + 2048u;
		s_ytrack = 2;
	}
	pump();
	hdz_img.yields++;
}

/* RX reap + post and the DAC queue (VCPU only) */
static void pump(void)
{
	const uint32_t comp = (uint32_t)dmac_is_complete();
	if (comp & s_mask)
		rx_reap();
	rx_post();
#if HDZ_IMG_TX && !HDZ_IMG_TX_X2
	if (s_tx_on)
		tx_poll(comp);
#endif
}
#endif

#ifndef DBG_CHECK
#define DBG_CHECK(id) do {} while (0)
#endif

/* one TRACK symbol if its span has landed; returns 1 if it ran (or skipped a lost span) */
static int track_poll(void)
{
	const uint32_t a54 = span_a54();
	const uint32_t landed = s_landed * HDZ_RX_SEG;
	const uint32_t lo = a54 - HDZ_SPAN_PRE, hi = a54 + HDZ_SYM54;
	uint32_t seq, *rec;
	if ((int32_t)(landed - hi) < 0)
		return 0;
	seq = st.sym;
	if ((int32_t)(lo - (s_posted * HDZ_RX_SEG - HDZ_RING_W)) < 0) {
		/* (part of) the span was overwritten or is being written: the state is behind the stream. Skip one symbol
		 * (the loops keep their values; the host sees the missing sequence number). */
		hdz_img.sym_lost++;
		st.t_int += 1056;
		st.sym++;
		st.p = (st.p + 1) & 3;
	} else {
		uint32_t t0, d, i;
		if (landed - hi > hdz_img.backlog_max)
			hdz_img.backlog_max = landed - hi;
		rec = rec_stage + HDZ_REC_OFF;
		t0 = now();
		if (s_rec_busy) {               /* the staging record must not be rewritten under its DMA (expected never).
		                                 * No spin: a record DMA that never completes must not hang the core (park) */
			rec_poll_c((uint32_t)dmac_is_complete(REC_MASK | HEAD_MASK));
			if (s_rec_busy) {
				hdz_img.rec_wait++;
				return 0;
			}
		}
#ifdef HDZ_YIELD
		s_span_lo = lo;
		s_ytrack = 1;
#endif
#if defined(HDZ_DBG) && defined(HDZ_YIELD)
		dbg_yn = 0;
#endif
		DBG_CHECK(9u);
		hdz_track(&st, hdz_rx_ring, HDZ_RING_W, rec);
		DBG_CHECK(8u);
#ifdef HDZ_YIELD
		s_ytrack = 0;
		pump();                         /* right away: the last stretch + record emit would exceed one segment */
#endif
		d = now() - t0;
		hdz_img.cyc_track_last = d;
		if (d > hdz_img.cyc_track_max)
			hdz_img.cyc_track_max = d;
		hdz_img.symbols++;
		if (st.decided)
			hdz_img.decided++;
		else
			for (i = 4; i < HDZ_REC_WORDS; i++)   /* no decisions yet: a defined payload */
				rec[i] = 0;
		rec_emit(rec, seq);
	}
	if (st.t_int >= HDZ_REBASE_AT) {    /* keep all 54 MS/s indices far from 2^32 (ring slot mapping unchanged) */
		hdz_rebase(&st, HDZ_REBASE_N);
		rx_rebase();
	}
	s_need = span_a54() - HDZ_SPAN_PRE;
	hdz_img.t_int = st.t_int;
	hdz_img.f = st.f;
	return 1;
}

/* ======================================================================================================== */
/* main-loop interface                                                                                      */
/* ======================================================================================================== */

/* ======================================================================================================== */
/* TX playback (fetch -> interpolate into a free DAC slot -> keep two DAC commands queued)    */
/* ======================================================================================================== */

#if HDZ_IMG_TX
static void tx_clrerr(void)
{
	axiq_fifo_tx_cr(AXIQ_BANK_0, AXIQ_FIFO_TX0, AXIQ_CR_CLRERR, AXIQ_CR_CLRERR);
	axiq_fifo_tx_cr(AXIQ_BANK_0, AXIQ_FIFO_TX0, AXIQ_CR_CLRERR, 0);
}

/* vendor sequence (iqmod_tx.c): enable -> disable flushes the FIFO, FIFO_RESET, enable */
static void tx_start(void)
{
	uint32_t i, spins = 0;
	dmac_abort(DAC_MASK | FETCH_MASK | FETCH2_MASK);
	dmac_clear_complete(DAC_MASK | FETCH_MASK | FETCH2_MASK);
	dmac_clear_event(DAC_MASK);
	for (i = 0; i < HDZ_TX_SLOTS * HDZ_TX_SEG; i++)
		hdz_tx_slot[i] = 0;
#if HDZ_IMG_TX_X2
	for (i = 0; i < 32; i++)
		tx_hist[i] = 0;
#endif
	axiq_tx_enable();
	axiq_tx_disable();
	dma_cold(DMAC_FIFO_RESET | DMAC_WRC | HDZ_CH_DAC, HDZ_TX_SEG * 4, HDZ_DAC_AXI, 2 * (uint32_t)hdz_tx_slot);
	while (!dmac_is_complete(DAC_MASK) && spins < ARM_SPIN_LIMIT)
		spins++;
	dmac_clear_complete(DAC_MASK);
	axiq_fifo_tx_cr(AXIQ_BANK_0, AXIQ_FIFO_TX0, AXIQ_CR_FIELD_IQ_SWAP,
	                (hdz_img.ctrl & HDZ_CTRL_TXIQSWAP) ? AXIQ_CR_IQ_SWAP_ON : AXIQ_CR_IQ_SWAP_OFF);
	axiq_fifo_tx_enable(AXIQ_BANK_0, AXIQ_FIFO_TX0);
	tx_clrerr();
	dmac_clear_errxfr(DAC_MASK | FETCH_MASK | FETCH2_MASK);
#if HDZ_IMG_TX_X2
	s_dacctrl = DMAC_FIFO | DMAC_WRC | HDZ_CH_DAC;
#else
	s_dacctrl = DMAC_FIFO | DMAC_WR | HDZ_CH_DAC;    /* B: loop words are already DAC words (two's complement) */
#endif
	s_fetch = s_fetched = s_interp = s_played = s_tx_done = 0;
	s_fetch_busy = 0;
	hdz_img.tx_fetched = hdz_img.tx_played = hdz_img.tx_done = hdz_img.tx_under = hdz_img.tx_late = 0;
	hdz_img.fetch_lat_max = hdz_img.fetch_lat_last = 0;
	s_tx_on = 1;
}

static void tx_stop(void)
{
	axiq_tx_disable();
	dmac_abort(DAC_MASK | FETCH_MASK | FETCH2_MASK);
	dmac_clear_complete(DAC_MASK | FETCH_MASK | FETCH2_MASK);
	dmac_clear_event(DAC_MASK);
	s_tx_on = 0;
}

/* commands of a channel still in the DMA (running + queued). The busy bit (DMA_STAT_ABORT read) is valid for the DAC
 * (FIFO write) and the fetch (plain AXI read); NOT for the RX FIFO reads, which sit PENDING */
static uint32_t dma_inflight(uint32_t m)
{
	if (!dmac_is_enabled(m))
		return 0;
	return dmac_is_available(m) ? 1u : 2u;
}

#if !HDZ_IMG_TX_X2
/* B: driven by counts and the busy/available bits, not by the completion latches (no clears, no SR read per command):
 * a DAC retire costs one pass (post + next fetch) instead of two (retire, then fetch landing). Slot rule: DAC queue
 * depth 2, so posting command k with "available" means k - 2 has retired; after posting k the slots of k - 1 and k are
 * in use, so fetch j (slot j % SLOTS) may fly once j - SLOTS <= k - 2: j <= s_played + SLOTS - 3. 4 slots: a fetch
 * has two DAC commands (4 096 cycles at 256) to land; 3 slots (1 024-sample commands): one (8 192 cycles). */
static int tx_poll(uint32_t comp)
{
	const uint32_t segs = hdz_img.tx_segs ? hdz_img.tx_segs : 1;
	int work = 0;
	(void)comp;
	if (s_fetched != s_fetch) {         /* plain reads: the busy bit is valid; a slot has landed when both halves have */
		const uint32_t a = dma_inflight(FETCH_MASK), b = dma_inflight(FETCH2_MASK);
		const uint32_t t = now();
		uint32_t n = s_fetch - (a > b ? a : b) - s_fetched;   /* newly landed slots: 0..2, never a wrap-length loop */
		if (n - 1u < 2u) {              /* 1 or 2 (anything else: no change); latency of the newest landed slot */
			const uint32_t l = t - s_fpost[(s_fetched + n - 1u) % HDZ_TX_SLOTS];
			hdz_img.fetch_lat_last = l;
			if (l > hdz_img.fetch_lat_max)
				hdz_img.fetch_lat_max = l;
			s_fetched += n;
		}
	}
	/* start the DAC only with two slots ready (one fetch alone left the DAC dry at start: 1 underrun on the ISS) */
	while ((int32_t)(s_fetched - s_played) > 0 && (s_played | (s_fetched >> 1)) && dmac_is_available(DAC_MASK)) {
		if (s_played >= 2u && !dmac_is_enabled(DAC_MASK))
			hdz_img.tx_late++;                            /* the DAC had run dry */
		dmac_enable(s_dacctrl, HDZ_TX_SEG * 4, HDZ_DAC_AXI, 2 * (uint32_t)&hdz_tx_slot[(s_played % HDZ_TX_SLOTS) * HDZ_TX_SEG]);
		s_played++;
		hdz_img.tx_played = s_played;
		if ((s_played & 7u) == 0) {                       /* bookkeeping once per 8 commands */
			hdz_img.tx_fetched = s_fetched;
			hdz_img.tx_done = s_tx_done = s_played - dma_inflight(DAC_MASK);
			if (axiq_fifo_tx_sr(AXIQ_BANK_0, AXIQ_FIFO_TX0, AXIQ_SR_FIELD_ERRUNDER)) {
				hdz_img.tx_under++;
				tx_clrerr();
			}
		}
		work = 1;
	}
	/* each slot as two halves on two channels at once (per-channel reads are serial and too slow for 216 MB/s) */
	while ((int32_t)(s_played + (HDZ_TX_SLOTS - 3u) - s_fetch) >= 0 && s_fetch - s_fetched < 2u && dmac_is_available(FETCH_MASK) &&
	       dmac_is_available(FETCH2_MASK)) {
		const uint32_t src = hdz_img.tx_base + (s_fetch % segs) * (HDZ_TX_SEG * 4);
		uint32_t *const dst = &hdz_tx_slot[(s_fetch % HDZ_TX_SLOTS) * HDZ_TX_SEG];
		dmac_enable(DMAC_RD | HDZ_CH_FETCH, HDZ_TX_SEG * 2, src, 2 * (uint32_t)dst);
		dmac_enable(DMAC_RD | HDZ_CH_FETCH2, HDZ_TX_SEG * 2, src + HDZ_TX_SEG * 2, 2 * (uint32_t)(dst + HDZ_TX_SEG / 2));
		s_fpost[s_fetch % HDZ_TX_SLOTS] = now();
		s_fetch++;
		work = 1;
	}
	return work;
}
#else
static int tx_poll(uint32_t comp)
{
	int work = 0;
	const uint32_t segs = hdz_img.tx_segs ? hdz_img.tx_segs : 1;
	if (comp & DAC_MASK) {              /* DAC retire (in-flight rule as RX); underrun latch once per retire */
		uint32_t d, sr;
		dmac_clear_complete(DAC_MASK);
		d = s_played - dma_inflight(DAC_MASK);
		if ((int32_t)(d - s_tx_done) > 0)
			s_tx_done = d;
		hdz_img.tx_done = s_tx_done;
		sr = ((s_tx_done & 7u) <= 1u) ? axiq_fifo_tx_sr(AXIQ_BANK_0, AXIQ_FIFO_TX0, AXIQ_SR_FIELD_ERRUNDER) : 0u;
		if (sr) {                       /* (latched: checked >= once per 8 retires, the SR read is costly) */
			if (s_played)
				hdz_img.tx_under++;
			tx_clrerr();
		}
		work = 1;
	}
#if HDZ_IMG_TX_X2
	if (s_fetch_busy && (comp & FETCH_MASK)) {
		dmac_clear_complete(FETCH_MASK);
		s_fetch_busy = 0;
		s_fetched++;
		hdz_img.tx_fetched = s_fetched;
		work = 1;
	}
#else
	if (s_fetched != s_fetch && (comp & FETCH_MASK)) {   /* B: up to 2 fetches in flight, counted by the busy bit */
		dmac_clear_complete(FETCH_MASK);
		s_fetched = s_fetch - dma_inflight(FETCH_MASK);
		hdz_img.tx_fetched = s_fetched;
		work = 1;
	}
#endif
	/* x2 into a free DAC slot (slot k % SLOTS is free once command k - SLOTS retired) */
#if HDZ_IMG_TX_X2
	if (s_interp < s_fetched && s_interp - s_tx_done < HDZ_TX_SLOTS) {
		X2_interp_tap32_filter((void *)&hdz_tx_slot[(s_interp % HDZ_TX_SLOTS) * HDZ_TX_SEG], (void *)tx_bb, HDZ_TX_BB,
		                       (void *)tx_hist, (float *)tx_taps);
		s_interp++;
		work = 1;
	}
	if (!s_fetch_busy && s_fetch == s_interp && dmac_is_available(FETCH_MASK)) {
		dmac_enable(DMAC_RDC | HDZ_CH_FETCH, HDZ_TX_BB * 4, hdz_img.tx_base + (s_fetch % segs) * (HDZ_TX_BB * 4),
		            2 * (uint32_t)tx_bb);
#else
	/* B: fetch straight into the next slot once the command that used it last has retired; 2 fetches may fly */
	while (s_fetch - s_fetched < 2u && s_fetch - s_tx_done < HDZ_TX_SLOTS && dmac_is_available(FETCH_MASK)) {
		dmac_enable(DMAC_RD | HDZ_CH_FETCH, HDZ_TX_SEG * 4, hdz_img.tx_base + (s_fetch % segs) * (HDZ_TX_SEG * 4),
		            2 * (uint32_t)&hdz_tx_slot[(s_fetch % HDZ_TX_SLOTS) * HDZ_TX_SEG]);
#endif
		s_fetch++;
#if HDZ_IMG_TX_X2
		s_fetch_busy = 1;
#endif
		work = 1;
	}
	if (s_played < TX_READY && s_played - s_tx_done < 2u) {
		if (s_played == s_tx_done && s_played)
			hdz_img.tx_late++;
		while (s_played < TX_READY && s_played - s_tx_done < 2u && dmac_is_available(DAC_MASK)) {
			dmac_enable(s_dacctrl, HDZ_TX_SEG * 4, HDZ_DAC_AXI, 2 * (uint32_t)&hdz_tx_slot[(s_played % HDZ_TX_SLOTS) * HDZ_TX_SEG]);
			s_played++;
			work = 1;
		}
		hdz_img.tx_played = s_played;
	}
	return work;
}
#endif
#endif

/* ======================================================================================================== */
/* host-assisted acquisition: raw dump of the 54 MS/s ring + inject handshake                                 */
/* ======================================================================================================== */

/* dump_segs whole RX segments, starting with the next one to land, as cs16 two's complement (DMAC_WRC: the ring holds
 * SM16 from DMAC_RDC, so the host gets the AXIQ samples back, IQ swap as configured) to dump_base + 4 HDZ_RX_SEG k,
 * one write per poll (the polls outpace the landings while no TRACK runs). RX never waits for the dump: a segment
 * whose ring slot is about to be refilled before its write is counted in dump_lost. Kept small: PRAM is full. */
static __attribute__((noinline)) int dump_poll(void)
{
	uint32_t k;
	if (hdz_img.dump_req == hdz_img.dump_ack)
		return 0;
	if (!s_dump_on) {
		s_dump_on = 1;
		s_dump_k0 = s_landed;
		hdz_img.dump_n0 = s_landed * HDZ_RX_SEG;
		hdz_img.dump_done = hdz_img.dump_lost = 0;
	}
	k = hdz_img.dump_done;
	if (k < hdz_img.dump_segs) {
		if (s_dump_k0 + k >= s_landed || !dmac_is_available(DUMP_MASK))
			return 0;
		k += s_dump_k0;
		if ((int32_t)(s_posted - (k + HDZ_RX_SLOTS - 1u)) >= 0)
			hdz_img.dump_lost++;
		dma_cold(DMAC_WRC | HDZ_CH_DUMP, HDZ_RX_SEG * 4, hdz_img.dump_base + hdz_img.dump_done * (HDZ_RX_SEG * 4),
		            2 * (uint32_t)&hdz_rx_ring[(k % HDZ_RX_SLOTS) * HDZ_RX_SEG]);
		hdz_img.dump_done++;
		return 1;
	}
	if (dmac_is_enabled(DUMP_MASK))      /* plain AXI write: the busy bit is valid */
		return 0;
	s_dump_on = 0;
	hdz_img.dump_ack = hdz_img.dump_req;
	return 1;
}

/* inject handshake: the host writes inj_* (absolute 27 MS/s index t_int + Q32 t_frac in the image's current stream
 * frame, f, p0) and then increments inj_req; TRACK (re)starts there and waits until that span has landed */
static int inject_poll(void)
{
	if (hdz_img.inj_req == hdz_img.inj_ack)
		return 0;
	track_inj();
	if ((int32_t)(s_need - (s_posted * HDZ_RX_SEG - HDZ_RING_W)) < 0)
		hdz_img.inj_late++;              /* already overwritten: track_poll skips symbols until it is current */
	hdz_img.inj_ack = hdz_img.inj_req;
	return 1;
}

void hdz_img_init(void)
{
	hdz_img.version = HDZ_IMG_VERSION | (54u << 16);
	hdz_img.state = HDZ_IMG_IDLE;
	hdz_img.ctrl = 0;
	hdz_img.rx_index = 2;               /* card 1 (adc_id = 2 * daughterboard slot) */
	hdz_img.rec_base = 0;
	hdz_img.rec_slots = 0;
	hdz_img.inj_t_hi = hdz_img.inj_t_lo = hdz_img.inj_f = hdz_img.inj_p0 = 0;
	hdz_img.loops = 0;
	hdz_img.tx_base = hdz_img.tx_segs = 0;
	s_tx_on = 0;
	{
		volatile uint32_t *w = &hdz_img.inj_req;   /* words 48..58 */
		while (w != &hdz_img.dump_seg)
			*w++ = 0;
	}
	hdz_img.dump_seg = HDZ_RX_SEG;
	hdz_img.rebase_n54 = 2u * HDZ_REBASE_N;
	s_dump_on = 0;
	ccnt_enable();                      /* the counter reads 0 after a fast swap */
	{
		volatile uint32_t i;
		uint32_t a = now();
		for (i = 0; i < 16; i++)
			;
		hdz_img.ccnt_ok = (now() != a);
	}
	hdz_img.magic = HDZ_IMG_MAGIC;      /* last */
}

void hdz_img_stop(void)
{
#if HDZ_IMG_TX
	if (s_tx_on)
		tx_stop();
#endif
	rx_stop();
	hdz_img.ctrl &= ~(uint32_t)(HDZ_CTRL_RUN | HDZ_CTRL_TX);
}

int hdz_img_poll(void)
{
	uint32_t t0, comp, ctrl = hdz_img.ctrl;
	int work = 0, sym = 0;

	hdz_img.loops++;
	if ((ctrl & HDZ_CTRL_RUN) && hdz_img.state == HDZ_IMG_IDLE)
		rx_start();
	else if (!(ctrl & HDZ_CTRL_RUN) && hdz_img.state != HDZ_IMG_IDLE)
		rx_stop();
#if HDZ_IMG_TX
	if ((ctrl & HDZ_CTRL_TX) && !s_tx_on)
		tx_start();
	else if (!(ctrl & HDZ_CTRL_TX) && s_tx_on)
		tx_stop();
#endif
	t0 = now();                         /* (start/stop are one-off and not in the cycle statistics) */
#if HDZ_IMG_TX
	if (s_tx_on)                        /* TX first: a long TRACK pass follows, the DAC queue must be full before it */
		work |= tx_poll((uint32_t)dmac_is_complete(DAC_MASK | FETCH_MASK));
#endif

	if (hdz_img.state == HDZ_IMG_ACQ || hdz_img.state == HDZ_IMG_TRACK) {
		comp = (uint32_t)dmac_is_complete();   /* one snapshot of the completion latches per pass */
		DBG_CHECK(0u);
		if (comp & s_mask) {
			rx_reap();
			work = 1;
			if ((s_landed & 7u) <= 1u) {   /* AXIQ overrun latch, DMA config errors: >= once per 8 landings (the
			                                 * latches hold; the SR read is costly; landed moves by <= 2) */
				uint32_t sr = axiq_fifo_rx_sr(AXIQ_BANK_0, s_fifo, AXIQ_SR_FIELD_ERROVER);
				if (sr) {
					if (!hdz_img.rx_ovr)
						hdz_img.rx_ovr_first = s_landed;
					hdz_img.rx_ovr++;
					axiq_fifo_rx_cr(AXIQ_BANK_0, s_fifo, AXIQ_CR_CLRERR, AXIQ_CR_CLRERR);
					axiq_fifo_rx_cr(AXIQ_BANK_0, s_fifo, AXIQ_CR_CLRERR, 0);
				}
				if (iord(DMA_CFGERR_STAT)) {
					hdz_img.dma_cfg_err++;
					dmac_clear_errcfg();
				}
			}
		}
		/* top up the read-ahead BEFORE a long TRACK pass: the queued commands cover it */
		rx_post();
		if (hdz_img.state == HDZ_IMG_TRACK) {
			if (track_poll()) {
				sym = 1;
				work = 1;
				comp = (uint32_t)dmac_is_complete();
				rx_post();
			}
		} else {
#ifdef HDZ_HAVE_ACQ
			if (s_landed >= HDZ_ACQ_REBASE_AT54 / HDZ_RX_SEG) {   /* as TRACK: 2 n27 must not wrap */
				hdz_acq_rebase(s_acq, HDZ_ACQ_REBASE_N);
				rx_rebase_n(HDZ_ACQ_REBASE_N);
				s_need -= 2u * HDZ_ACQ_REBASE_N;
			}
			/* only in a pass that just reaped a landing: then the two queued RX commands cover ~8 192 cycles. A step
			 * started later in a segment (e.g. the DECIDE call right after the previous one) has less cover and lost
			 * segments at the handover (ISS --acq). */
			if ((comp & s_mask) && s_prev_pass < ACQ_FRESH && (int32_t)(s_landed * HDZ_RX_SEG - hdz_acq_need(s_acq)) >= 0) {
				hdz_acq_out_t o;
				uint32_t t1 = now();
				int r;
				hdz_img.acq_polls++;
				r = hdz_acq_step(s_acq, hdz_rx_ring, HDZ_RING_W, &o);
				t1 = now() - t1;
				if (t1 > hdz_img.cyc_acq_max)
					hdz_img.cyc_acq_max = t1;
				if (r) {
					s_acq_k = o.gain_k;
					hdz_img.acq_k = (uint32_t)o.gain_k;
					hdz_img.inj_t_hi = o.t_int;   /* handover written back: the host may log / re-inject it */
					hdz_img.inj_t_lo = o.t_frac;
					hdz_img.inj_f = o.f;
					hdz_img.inj_p0 = o.p0;
					track_start(o.t_int, o.t_frac, o.f, o.p0);
				} else if (s_acq->phase == HDZ_ACQ_EVAL || s_acq->phase == HDZ_ACQ_DECIDE) {
					/* the next call reads no ring (EVAL, DECIDE; the TRACK span after DECIDE lies beyond need), but
					 * DECIDE waits one symbol period: with need pinned, RX could run only 4 096 - 2 176 = 1 920 words
					 * ahead and the queue would run dry -> no ring protection until SEARCH / TRACK set it again */
					s_need_valid = 0;
				} else {
					s_need = hdz_acq_need(s_acq) - ACQ_LOW;
					s_need_valid = 1;
				}
				comp = (uint32_t)dmac_is_complete();
				rx_post();
				work = 1;
			}
#else
			uint32_t th, tl, f, p0;
			if (s_landed >= 2u * (HDZ_REBASE_AT / HDZ_RX_SEG))   /* waiting for an inject: same rebase as TRACK */
				rx_rebase();
			hdz_img.acq_polls++;
			if (hdz_acq_poll(hdz_rx_ring, HDZ_RING_W, s_landed * HDZ_RX_SEG, &th, &tl, &f, &p0)) {
				track_start(th, tl, f, p0);
				work = 1;
			}
#endif
		}
		if (s_rec_busy || s_head_busy || s_head_dirty)
			work |= rec_poll_c(comp);
		if (hdz_img.state == HDZ_IMG_ACQ || hdz_img.state == HDZ_IMG_TRACK) {
			work |= inject_poll();
			work |= dump_poll();
		}
	}
#if HDZ_IMG_TX
	if (s_tx_on && sym)                 /* refill right after the long pass */
		work |= tx_poll((uint32_t)dmac_is_complete(DAC_MASK | FETCH_MASK));
#endif
#ifdef HDZ_HAVE_ACQ
	s_prev_pass = now() - t0;
#endif
	if (work) {
		uint32_t d = now() - t0;
		if (d > hdz_img.cyc_pass_max)
			hdz_img.cyc_pass_max = d;
		hdz_img.cyc_busy_lo += d;
		if (sym) {                      /* symbol window = everything from this TRACK pass back to the previous one */
			s_sym_busy += d;
			if (hdz_img.symbols > 1) {
				hdz_img.cyc_sym_last = s_sym_busy;
				if (s_sym_busy > hdz_img.cyc_sym_max)
					hdz_img.cyc_sym_max = s_sym_busy;
			}
			s_sym_busy = 0;
		} else {
			s_sym_busy += d;
		}
	}
	return work;
}

/* for the ISS harness */
const hdz_state_t *hdz_img_state(void) { return &st; }
