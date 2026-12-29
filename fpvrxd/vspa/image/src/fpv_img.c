/* SPDX-License-Identifier: MPL-2.0 */
/*
 * fpvrxd VSPA image: RX pump (AXIQ DMA ring), the receive chain, record DMA into the host ring, TX playback.
 * See include/fpv_img.h for the data flow.
 *
 * Every register access goes through the vendor vspa-sdk inline functions (dmac.h, axiq.h, ccnt.h).
 * With -DFPV_ISS a simulator harness (not in this repository) replaces __ip_read/__ip_write.
 *
 * Per-sample work is on the AU only: the vendor decimator and interpolator, the chain kernels, the slice kernel,
 * and the record copy (vector line loads/stores, below). The VCPU does bookkeeping per DMA segment and per record.
 */
#ifdef FPV_ISS
#include "fpv_iss_io.h"
#endif
#include <limits.h>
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
#include "fpv_taps.h"
#include "fpv_interp_taps.h"
#include "fpv_dc.h"
#include "fpv_disc.h"
#include "fpv_vid.h"
#include "fpv_sync.h"
#include "fpv_img.h"
#if FPV_REC_FMT == 2
#include "fpv_chroma.h"
#endif

#ifdef FPV_ISS
#define SEC_IPPU
#else
#define SEC_IPPU __attribute__((section(".ippu_dmem")))   /* iqplayer LCF: .ippu_dmem -> .idram (0x4000..) */
#endif
#define SEC_VCPU                                            /* default .data/.bss: VCPU DMEM, host-readable over BAR2 */

_VSPA_VECTOR_ALIGN volatile fpv_img_t fpv_img SEC_VCPU;

/* ---- buffers ---- */
/* RX landing ring: DMA destination and decimator source (ring in IPPU, bit-exact on silicon) */
uint32_t fpv_rx_ring[FPV_RX_SLOTS * FPV_RX_SEG] SEC_IPPU _VSPA_VECTOR_ALIGN;
/* DAC slots: AU destination (interpolator) and DMA source (both work from IPPU) */
#if FPV_IMG_TX
uint32_t fpv_tx_slot[FPV_TX_SLOTS * FPV_TX_SEG] SEC_IPPU _VSPA_VECTOR_ALIGN;
#endif
/* IPPU DMEM is 16 KB (.idram 0x4000-0x7FFF; the probe project places nothing there). The image's
 * IPPU buffers must fit: checked here at compile time; the linker's .idram region (16 KB) fails the link beyond. */
/* format 2: the record (header + chroma kernel output) is built in IPPU DMEM: the kernel's luma/z/burst stores and
 * the slot DMA's source (as the DAC slots of the TX build: AU-written, DMA-read IPPU). The header
 * starts 48 halfwords in, so the payload (the kernel's out) is line aligned; the DMA source is then 96-B aligned
 * (the VSPA DMA needs 16). 23 lines = 2944 B. */
#if FPV_REC_FMT == 2
#define REC2_HW (FPV_REC2_SLOT / 2)
#define REC2_HDR 48                 /* halfword offset of the header in rec2 */
#define REC2_LINES ((REC2_HDR + REC2_HW + 63) / 64)
uint16_t fpv_rec2[REC2_LINES * 64] SEC_IPPU _VSPA_VECTOR_ALIGN;
#endif
/* sizeof counts chars, and a VSPA char is 16 bits: CHAR_BIT / 8 turns it into bytes (the check before stage 6 compared
 * halfwords with bytes and so allowed 32 KB) */
typedef char fpv_ippu_fits[((sizeof(uint32_t) * (FPV_RX_SLOTS * FPV_RX_SEG
#if FPV_IMG_TX
                                                 + FPV_TX_SLOTS * FPV_TX_SEG
#endif
                                                 )
#if FPV_REC_FMT == 2
                             + sizeof(fpv_rec2)
#endif
                             ) * (CHAR_BIT / 8) <= FPV_IPPU_BYTES) ? 1 : -1];

/* chain (as kernels/image/tests/test_image.c) */
_VSPA_VECTOR_ALIGN static uint32_t xd[128];
_VSPA_VECTOR_ALIGN static uint32_t xbuf[160];
_VSPA_VECTOR_ALIGN static uint32_t z[256];
_VSPA_VECTOR_ALIGN static uint16_t vb[192];
_VSPA_VECTOR_ALIGN static uint16_t v[64];
static fpv_dc_t dcs;
static fpv_sync syn;
const uint32_t DECIM_FLT_BUFF[DECIM_FLT_LEN] _VSPA_VECTOR_ALIGN = { FPV_DEC_TAPS_U32 };
#if FPV_IN_MSPS == 184
static DECIM_8X_PERSIST_MEM_T persist;
/* the vendor header sizes this for DECIM_MAX_OUT_LINES (4); the image calls with 2 output lines
 * (kernels/dec8: canary words untouched) */
uint32_t DECIM_8X_SCRATCH_MEM[2 * DECIM_SAMP_PER_LINE * DECIM_FACT_4X] _VSPA_VECTOR_ALIGN;
#else
static DECIM_4X_PERSIST_MEM_T persist;
cfixed16_t DECIM_4X_SCRATCH_MEM[DECIM_MAX_OUT_LINES * DECIM_SAMP_PER_LINE * DECIM_FACT_2X] _VSPA_VECTOR_ALIGN;
#endif

/* records: one staging record (a record is <= 1 per 64 us line; its DMA takes a few us) + the ring head.
 * Format 1: the staging record is the DMA source (header over its first 16 halfwords, samples from 16 on).
 * Format 2: the AU-copied video x (record samples r = 0 .. 767 at x[r], line aligned, + one line for the kernel's
 * unaligned loads) and the chroma scratch zs are AU sources, so both stay in VCPU DMEM; the record is fpv_rec2. */
_VSPA_VECTOR_ALIGN static fpv_ring_head rec_head;
#if FPV_REC_FMT == 2
_VSPA_VECTOR_ALIGN static uint16_t rec_x[FPV_CH_XN + 64];
_VSPA_VECTOR_ALIGN static uint16_t rec_zs[2 * FPV_CH_NC];
#else
#define REC_HW (FPV_REC_BYTES / 2)
_VSPA_VECTOR_ALIGN static uint16_t rec_stage[REC_HW];
#endif

#if FPV_IMG_TX
/* TX: fetch slots (AU source: VCPU DMEM), interpolator history and taps (line aligned) */
_VSPA_VECTOR_ALIGN static uint32_t tx_bb[FPV_TX_BBSLOTS * FPV_TX_BB];
_VSPA_VECTOR_ALIGN static uint32_t tx_hist[32];
_VSPA_VECTOR_ALIGN static const uint32_t tx_taps[128] = { FPV_INTERP_TAPS_U32 };
extern void X4_interp_tap64_filter(void *out, void *in, unsigned n, void *hist, float *taps);
#endif

/* ---- RX state ---- */
static const uint32_t rx_dma_chan[4] = { 0x2, 0x4, 0x1, 0x3 };
static const enum axiq_fifo_e rx_fifo[4] = { AXIQ_FIFO_RX1, AXIQ_FIFO_RX3, AXIQ_FIFO_RX0, AXIQ_FIFO_RX2 };
static const uint32_t rx_axi_addr[4] = { 0x44002000, 0x44004000, 0x44001000, 0x44003000 };
#define SEG_BYTES (FPV_RX_SEG * 4)
#define ARM_SPIN_LIMIT 2000000u
#define REC_MASK (1u << FPV_CH_REC)
#define HEAD_CH 0xDu
#define HEAD_MASK (1u << HEAD_CH)
#define DAC_MASK (1u << FPV_CH_DAC)
#define FETCH_MASK (((1u << FPV_TX_FETCHN) - 1u) << FPV_CH_FETCH)   /* channels 0x8 (.. 0x9) */
#define FETCH_CH(k) (FPV_CH_FETCH + ((k) % FPV_TX_FETCHN))
#define OUR_WR_MASK (REC_MASK | HEAD_MASK)

static uint32_t s_chan, s_mask, s_axi, s_rdctrl;
static enum axiq_fifo_e s_fifo;
static uint32_t s_posted, s_landed, s_done;
static int s_rec_busy, s_head_busy, s_head_dirty;

/* ---- TX state ---- */
static int s_tx_on;
#if FPV_IMG_TX
static uint32_t s_fetch, s_fetched, s_interp, s_played, s_tx_done;
static uint32_t s_fetch_t[FPV_TX_FETCHN], s_dac_t;
static uint32_t s_dacctrl;
#endif

/* ---- cycle accounting (cycle counter: ISS = the harness's image clock, silicon = CYC_CNTR) ---- */
static uint32_t s_line_busy, s_lines0, s_line_segs, s_line_passes, s_line_rx, s_line_pmax;

/* the MSB read latches the LSB on silicon: an LSB-only read returns a stale value (ccnt_ok 0, every cyc_* 0) */
static inline uint32_t now(void)
{
	(void)iord(CYC_CNTR_MSB);
	return iord(CYC_CNTR_LSB);
}

/* ======================================================================================================== */
/* records                                                                                                  */
/* ======================================================================================================== */

/* AU copy of the record payload out of the video ring: dst (line aligned, 12 lines) line i = ring[p0 + 64 i ...]
 * modulo FPV_RING, p0 = s0 - 16, so dst[16 + k] = ring[s0 + k]; the header then overwrites dst[0..15].
 * Unaligned line loads (ld.laddr + ld.h2l/l2h); the line that straddles the ring end is stored in two parts with
 * st.low (lanes 0..r-1) and st.high (lanes r..63) (ISS probe image/probe/probe_stpart.c). */
static void rec_copy(uint16_t *dst, const uint16_t *ring, uint32_t p0, uint32_t nl)
{
	uint32_t i, p = p0;
	__set_prec(single, half_fixed, half_fixed, single, half_fixed);   /* halfword lanes, no conversion */
	__set_VRAincr(0, 0, 0, 0, 0);
	__set_VRAptr_rSt(0);
	for (i = 0; i < nl; i++) {
		const uint16_t *src = ring + p;
		uint16_t *d = dst + 64 * i;
		__ld_Rx_mem_unaligned(0, src);
		if (p <= FPV_RING - 64) {
			__st_vec(d);
		} else {
			uint32_t r = FPV_RING - p;
			__st_vec_asm_low(d, 0, r - 1);
			src = ring + p - FPV_RING;
			__ld_Rx_mem_unaligned(0, src);
			d = dst + 64 * i;
			__st_vec_asm_high(d, 0, r);
		}
		p = (p + 64) & (FPV_RING - 1);
	}
}

static uint32_t sync_state(void)
{
	return ((uint32_t)syn.pol & 3u) | ((uint32_t)(syn.acq_phase & 1) << 2) | ((uint32_t)(syn.track != 0) << 3) |
	       ((uint32_t)(syn.line_lock != 0) << 4) | ((uint32_t)(syn.field_lock != 0) << 5);
}

static void head_post(void)
{
	rec_head.sync_state = sync_state();
	rec_head.reacqs = syn.reacqs;
	rec_head.relocks = syn.relocks;
	rec_head.acq_capped = syn.acq_capped;
	rec_head.slice_capped = syn.slice_capped;
	rec_head.rx_done = s_done;
	rec_head.prod = fpv_img.records;
	rec_head.lost = fpv_img.rec_lost;
	rec_head.rx_ovr = fpv_img.rx_ovr;
	rec_head.tx_under = fpv_img.tx_under;
	rec_head.lines = fpv_img.lines;
	rec_head.cyc_line_max = fpv_img.cyc_line_max;
	dmac_enable(DMAC_WR | HEAD_CH, sizeof(rec_head) * 2, fpv_img.rec_base, 2 * (uint32_t)&rec_head);
	s_head_busy = 1;
	s_head_dirty = 0;
}

/* per pass: retire the slot write, then publish the producer index (head write on its own channel, issued only
 * after the slot write completed: one command per channel in flight, so the one-bit completion latch is exact) */
static int rec_poll_c(uint32_t comp)
{
	int work = 0;
	if (s_rec_busy && (comp & REC_MASK)) {
		dmac_clear_complete(REC_MASK);
		s_rec_busy = 0;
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

static int rec_poll(void) { return rec_poll_c((uint32_t)dmac_is_complete(REC_MASK | HEAD_MASK)); }

static void rec_emit(const fpv_rec_hdr *h, const uint16_t *ring, void *ctx)
{
	uint32_t i, slot;
	const uint32_t *hs = (const uint32_t *)h;
#if FPV_REC_FMT == 2
	uint32_t *hd = (uint32_t *)(fpv_rec2 + REC2_HDR);
#else
	uint32_t *hd = (uint32_t *)rec_stage;
#endif
	(void)ctx;
	if (s_rec_busy)
		rec_poll();
	if (!fpv_img.rec_slots || s_rec_busy) {
		fpv_img.rec_lost++;
		return;
	}
#if FPV_REC_FMT == 2
	/* x[r] = ring[s0 + r] for r = 64 .. 767 (11 lines; the kernel reads nothing below r = 64), then the kernel
	 * writes the payload into the record and the VCPU the header (flags: format 2) in front of it */
	rec_copy(rec_x + FPV_CH_Y0, ring, (h->s0 + FPV_CH_Y0) & (FPV_RING - 1), FPV_CH_NYL);
	fpv_chroma_line_zs(rec_x, fpv_rec2_blank(h->flags, h->blank_q4), fpv_rec2 + REC2_HDR + 16, rec_zs);
	for (i = 0; i < sizeof(fpv_rec_hdr) / sizeof(uint32_t); i++)
		hd[i] = hs[i];
	hd[2] = (hs[2] & ~FPV_RF_FMT_MASK) | (2u << FPV_RF_FMT_SHIFT);   /* flags */
	slot = h->seq & (fpv_img.rec_slots - 1);
	dmac_enable(DMAC_WR | FPV_CH_REC, FPV_REC2_SLOT, fpv_img.rec_base + FPV_RING_SLOT_OFF + slot * FPV_REC2_SLOT,
	            2 * (uint32_t)(fpv_rec2 + REC2_HDR));
#else
	rec_copy(rec_stage, ring, (h->s0 - 16u) & (FPV_RING - 1), REC_HW / 64);
	for (i = 0; i < sizeof(fpv_rec_hdr) / sizeof(uint32_t); i++)
		hd[i] = hs[i];
	slot = h->seq & (fpv_img.rec_slots - 1);
	dmac_enable(DMAC_WR | FPV_CH_REC, FPV_REC_BYTES, fpv_img.rec_base + FPV_RING_SLOT_OFF + slot * FPV_REC_BYTES,
	            2 * (uint32_t)rec_stage);
#endif
	s_rec_busy = 1;
	fpv_img.records++;
}

/* ======================================================================================================== */
/* RX                                                                                                       */
/* ======================================================================================================== */

static void chain_reset(void)
{
	uint32_t i;
	int pol = (fpv_img.ctrl & FPV_CTRL_POL_POS) ? 1 : (fpv_img.ctrl & FPV_CTRL_POL_NEG) ? -1 : 0;
	for (i = 0; i < FPV_RX_SLOTS * FPV_RX_SEG; i++)
		fpv_rx_ring[i] = 0;
	for (i = 0; i < sizeof(persist) / sizeof(uint32_t); i++)
		((uint32_t *)persist)[i] = 0;
	for (i = 0; i < 160; i++)
		xbuf[i] = 0;
	for (i = 0; i < 192; i++)
		vb[i] = 0;
#if FPV_REC_FMT == 2
	for (i = 0; i < REC2_LINES * 64; i++)   /* the slot's 16 pad words stay 0 */
		fpv_rec2[i] = 0;
#endif
	fpv_dc_init(&dcs);
	fpv_sync_init(&syn, pol);
	fpv_img.pol_cfg_used = (uint32_t)pol;
	s_lines0 = 0;
	s_line_busy = s_line_segs = s_line_passes = s_line_rx = s_line_pmax = 0;
	for (i = 0; i < 16; i++)
		fpv_img.hist_pass[i] = fpv_img.hist_line[i] = 0;
	fpv_img.line_max_segs = fpv_img.line_max_passes = fpv_img.line_max_rx = fpv_img.line_max_pass = 0;
}

static void rx_post(void)
{
	/* slot (posted % 4) must be neither the one being processed (done) nor its history (done - 1) */
	while (s_posted - s_done < FPV_RX_AHEAD && dmac_is_available(s_mask)) {
		dmac_enable(s_rdctrl, SEG_BYTES, s_axi, 2 * (uint32_t)&fpv_rx_ring[(s_posted % FPV_RX_SLOTS) * FPV_RX_SEG]);
		s_posted++;
	}
	fpv_img.rx_posted = s_posted;
}

static void rx_start(void)
{
	uint32_t idx = fpv_img.rx_index & 0x3, spins = 0;

	s_chan = rx_dma_chan[idx];
	s_mask = 1u << s_chan;
	s_fifo = rx_fifo[idx];
	s_axi = rx_axi_addr[idx];
	s_rdctrl = DMAC_RDC | DMAC_FIFO | s_chan;
	chain_reset();

	dmac_reset(s_mask | OUR_WR_MASK);
	axiq_fifo_rx_disable(AXIQ_BANK_0, s_fifo);
	dmac_enable(DMAC_FIFO_RESET | DMAC_RD | DMAC_WRC | s_chan, SEG_BYTES, s_axi, 2 * (uint32_t)fpv_rx_ring);
	while ((!dmac_is_complete(s_mask) || !dmac_errxfr(s_mask)) && spins < ARM_SPIN_LIMIT)
		spins++;
	fpv_img.arm_spins = spins;
	dmac_clear_complete(s_mask);
	if (spins >= ARM_SPIN_LIMIT) {
		fpv_img.state = FPV_IMG_ARM_FAILED;
		return;
	}
	axiq_fifo_rx_cr(AXIQ_BANK_0, s_fifo, AXIQ_CR_FIELD_IQ_SWAP,
	                (fpv_img.ctrl & FPV_CTRL_IQSWAP) ? AXIQ_CR_IQ_SWAP_ON : AXIQ_CR_IQ_SWAP_OFF);
	axiq_fifo_rx_enable(AXIQ_BANK_0, s_fifo);
	axiq_fifo_rx_cr(AXIQ_BANK_0, s_fifo, AXIQ_CR_CLRERR, AXIQ_CR_CLRERR);
	axiq_fifo_rx_cr(AXIQ_BANK_0, s_fifo, AXIQ_CR_CLRERR, 0);
	dmac_clear_errxfr(s_mask | OUR_WR_MASK);

	s_posted = s_landed = s_done = 0;
	s_rec_busy = s_head_busy = s_head_dirty = 0;
	fpv_img.rx_posted = fpv_img.rx_landed = fpv_img.rx_done = 0;
	fpv_img.rx_ovr = 0;
	fpv_img.rx_ovr_first = 0xFFFFFFFFu;
	fpv_img.lines = fpv_img.records = fpv_img.rec_lost = 0;
	fpv_img.backlog_max = fpv_img.cyc_pass_max = fpv_img.cyc_line_max = fpv_img.cyc_line_last = 0;
	fpv_img.cyc_busy_lo = fpv_img.cyc_lines = 0;
	fpv_img.cyc_rx = fpv_img.cyc_tx = 0;
	rec_head.magic = FPV_RING_MAGIC;
	rec_head.version = FPV_RING_VER;
	rec_head.slot_bytes = FPV_REC_SLOT;
	rec_head.slots = fpv_img.rec_slots;
	if (fpv_img.rec_slots)
		head_post();                    /* the host sees prod = 0 and the geometry before the first record */
	fpv_img.starts++;
	fpv_img.state = FPV_IMG_RUNNING;
	rx_post();
}

static void rx_stop(void)
{
	if (fpv_img.state == FPV_IMG_RUNNING) {
		dmac_abort(s_mask | OUR_WR_MASK);
		dmac_clear_complete(s_mask | OUR_WR_MASK);
		dmac_clear_event(s_mask);
		axiq_fifo_rx_disable(AXIQ_BANK_0, s_fifo);
	}
	fpv_img.state = FPV_IMG_IDLE;
}

static void chain_step(void)
{
	fpv_dc_seg(&dcs, xd, xbuf + 32);
	fpv_disc_seg(xbuf, z, vb + 64);
	fpv_vid_seg(vb, v);
	fpv_sync_push(&syn, v, rec_emit, 0);
}

static void rx_process(uint32_t n)
{
	uint32_t *seg = &fpv_rx_ring[(n % FPV_RX_SLOTS) * FPV_RX_SEG];
#if FPV_IN_MSPS == 184
	decimator_8x_x32hf((cfixed16_t *)seg, (cfixed16_t *)(xd + 64 * (n & 1)), (cfixed16_t *)fpv_rx_ring, &persist,
	                   FPV_RX_SLOTS * FPV_RX_SEG * 2, 2);
	if (n & 1)
		chain_step();
#else
	decimator_4x_x32hf((cfixed16_t *)seg, (cfixed16_t *)xd, (cfixed16_t *)fpv_rx_ring, &persist,
	                   FPV_RX_SLOTS * FPV_RX_SEG * 2, 128 / DECIM_SAMP_PER_LINE);
	chain_step();
#endif
}

/* landed = posted - in flight (DMA_FIFO_STAT bit clear: 2 in flight, else 1); the completion bit only says
 * "look now" (one latch per channel: a landing under a set bit is merged) */
static void rx_reap(void)
{
	{
		uint32_t l;
		dmac_clear_complete(s_mask);
		dmac_clear_event(s_mask);
		if (dmac_errxfr(s_mask)) {
			dmac_clear_errxfr(s_mask);
			fpv_img.dma_xfr_err++;
		}
		/* the queue status a few cycles after the clear: right after it the freed command slot is not yet shown and
		 * the count comes out one short */
		l = s_posted - (dmac_is_available(s_mask) ? 1u : 2u);
		if ((int32_t)(l - s_landed) > 0)
			s_landed = l;
	}
}

/* ======================================================================================================== */
/* TX playback                                                                                              */
/* ======================================================================================================== */

#if FPV_IMG_TX
static void tx_clrerr(void)
{
	axiq_fifo_tx_cr(AXIQ_BANK_0, AXIQ_FIFO_TX0, AXIQ_CR_CLRERR, AXIQ_CR_CLRERR);
	axiq_fifo_tx_cr(AXIQ_BANK_0, AXIQ_FIFO_TX0, AXIQ_CR_CLRERR, 0);
}

/* the vendor sequence (iqmod_tx.c): enable -> disable flushes the AXIQ TX
 * FIFO, a DMAC_FIFO_RESET command resets its pointers, then enable */
static void tx_start(void)
{
	uint32_t i, spins = 0;
	dmac_abort(DAC_MASK | FETCH_MASK);
	dmac_clear_complete(DAC_MASK | FETCH_MASK);
	dmac_clear_event(DAC_MASK);
	for (i = 0; i < FPV_TX_SLOTS * FPV_TX_SEG; i++)
		fpv_tx_slot[i] = 0;
	for (i = 0; i < 32; i++)
		tx_hist[i] = 0;
	axiq_tx_enable();
	axiq_tx_disable();
	dmac_enable(DMAC_FIFO_RESET | DMAC_WRC | FPV_CH_DAC, FPV_TX_SEG * 4, FPV_DAC_AXI, 2 * (uint32_t)fpv_tx_slot);
	while (!dmac_is_complete(DAC_MASK) && spins < ARM_SPIN_LIMIT)
		spins++;
	dmac_clear_complete(DAC_MASK);
	axiq_fifo_tx_cr(AXIQ_BANK_0, AXIQ_FIFO_TX0, AXIQ_CR_FIELD_IQ_SWAP,
	                (fpv_img.ctrl & FPV_CTRL_TXIQSWAP) ? AXIQ_CR_IQ_SWAP_ON : AXIQ_CR_IQ_SWAP_OFF);
	axiq_fifo_tx_enable(AXIQ_BANK_0, AXIQ_FIFO_TX0);
	tx_clrerr();
	dmac_clear_errxfr(DAC_MASK | FETCH_MASK);
	s_dacctrl = DMAC_FIFO | DMAC_WRC | FPV_CH_DAC;
	s_fetch = s_fetched = s_interp = s_played = s_tx_done = 0;
	s_dac_t = now();
	fpv_img.tx_fetched = fpv_img.tx_played = fpv_img.tx_done = 0;
	fpv_img.tx_under = fpv_img.tx_late = 0;
	s_tx_on = 1;
}

static void tx_stop(void)
{
	axiq_tx_disable();
	dmac_abort(DAC_MASK | FETCH_MASK);
	dmac_clear_complete(DAC_MASK | FETCH_MASK);
	dmac_clear_event(DAC_MASK);
	s_tx_on = 0;
}

static int tx_poll(uint32_t comp)
{
	int work = 0;
	uint32_t segs = fpv_img.tx_segs ? fpv_img.tx_segs : 1;

	/* DAC retire (same in-flight rule as RX); the underrun latch is looked at here, once per retire */
	if (comp & DAC_MASK) {
		uint32_t d, sr;
		uint32_t t = now();
		dmac_clear_complete(DAC_MASK);
		if (s_tx_done && t - s_dac_t > fpv_img.dbg_dac_iv_max)
			fpv_img.dbg_dac_iv_max = t - s_dac_t;
		s_dac_t = t;
		fpv_img.dbg_dma_fifo = iord(DMA_FIFO_STAT);
		fpv_img.dbg_tx_sr |= iord(AXIQ_SR1) & 0xF0000u;
		d = s_played - (dmac_is_available(DAC_MASK) ? 1u : 2u);
		if ((int32_t)(d - s_tx_done) > 0)
			s_tx_done = d;
		fpv_img.tx_done = s_tx_done;
		sr = axiq_fifo_tx_sr(AXIQ_BANK_0, AXIQ_FIFO_TX0, AXIQ_SR_FIELD_ERRUNDER);
		if (sr) {
			if (s_played)
				fpv_img.tx_under++;
			tx_clrerr();
		}
		work = 1;
	}
	/* fetch landing, in order: fetch k runs alone on channel FETCH_CH(k), so its completion latch is exact */
	while (s_fetched != s_fetch && (comp & (1u << FETCH_CH(s_fetched)))) {
		uint32_t lat = now() - s_fetch_t[s_fetched % FPV_TX_FETCHN];
		dmac_clear_complete(1u << FETCH_CH(s_fetched));
		fpv_img.dbg_fetch_lat_last = lat;
		if (lat > fpv_img.dbg_fetch_lat_max)
			fpv_img.dbg_fetch_lat_max = lat;
		s_fetched++;
		fpv_img.tx_fetched = s_fetched;
		work = 1;
	}
	/* x4 interpolation into a free DAC slot (slot k % 3 is free once command k - 3 retired) */
	if (s_interp - s_tx_done < FPV_TX_SLOTS && s_interp == s_fetched)
		fpv_img.dbg_fetch_wait++;
	else if (s_interp < s_fetched && s_interp - s_tx_done >= FPV_TX_SLOTS)
		fpv_img.dbg_slot_wait++;
	if (s_interp < s_fetched && s_interp - s_tx_done < FPV_TX_SLOTS) {
		X4_interp_tap64_filter((void *)&fpv_tx_slot[(s_interp % FPV_TX_SLOTS) * FPV_TX_SEG],
		                       (void *)&tx_bb[(s_interp % FPV_TX_BBSLOTS) * FPV_TX_BB], FPV_TX_BB, (void *)tx_hist,
		                       (float *)tx_taps);
		s_interp++;
		work = 1;
	}
	/* next fetch, once its slot is consumed by the interpolator */
	while (s_fetch - s_interp < FPV_TX_BBSLOTS && dmac_is_available(1u << FETCH_CH(s_fetch))) {
		s_fetch_t[s_fetch % FPV_TX_FETCHN] = now();
		dmac_enable(DMAC_RDC | FETCH_CH(s_fetch), FPV_TX_BB * 4, fpv_img.tx_base + (s_fetch % segs) * (FPV_TX_BB * 4),
		            2 * (uint32_t)&tx_bb[(s_fetch % FPV_TX_BBSLOTS) * FPV_TX_BB]);
		s_fetch++;
		work = 1;
	}
	/* DAC: keep two commands queued */
	if (s_played < s_interp && s_played - s_tx_done < 2u) {
		if (s_played == s_tx_done && s_played)
			fpv_img.tx_late++;          /* queue ran dry while playing: the DAC holds its last sample */
		while (s_played < s_interp && s_played - s_tx_done < 2u && dmac_is_available(DAC_MASK)) {
			dmac_enable(s_dacctrl, FPV_TX_SEG * 4, FPV_DAC_AXI, 2 * (uint32_t)&fpv_tx_slot[(s_played % FPV_TX_SLOTS) * FPV_TX_SEG]);
			s_played++;
			work = 1;
		}
		fpv_img.tx_played = s_played;
	}
	return work;
}

#endif /* FPV_IMG_TX */

/* ======================================================================================================== */
/* main-loop interface                                                                                      */
/* ======================================================================================================== */

void fpv_img_init(void)
{
	fpv_img.version = FPV_IMG_VERSION | (FPV_REC_FMT << 8) | (FPV_IN_MSPS << 16);
	fpv_img.state = FPV_IMG_IDLE;
	fpv_img.ctrl = 0;
	fpv_img.rx_index = 2;               /* card 1 (adc_id = 2 * daughterboard slot) */
	fpv_img.rec_base = 0;
	fpv_img.rec_slots = 0;
	fpv_img.tx_base = 0;
	fpv_img.tx_segs = 0;
	fpv_img.loops = 0;
	s_tx_on = 0;
	/* the vendor ccnt_enable() sets only the enable bit and the counter never ticks: enable and load it here */
	iowr(CYC_CNTR_MSB, 0x80000000u);
	iowr(CYC_CNTR_LSB, 0u);
	fpv_img.dbg_ccnt_msb = iord(CYC_CNTR_MSB);
	{
		volatile uint32_t i;
		uint32_t a = now();
		for (i = 0; i < 16; i++)
			;
		fpv_img.ccnt_ok = (now() != a);
	}
	fpv_img.magic = FPV_IMG_MAGIC;      /* last */
}

/* the board main calls this before it parks (host park_req) */
void fpv_img_stop(void)
{
#if FPV_IMG_TX
	if (s_tx_on)
		tx_stop();
#endif
	rx_stop();
	if (s_rec_busy || s_head_busy) {
		dmac_abort(OUR_WR_MASK);
		dmac_clear_complete(OUR_WR_MASK);
		s_rec_busy = s_head_busy = 0;
	}
	fpv_img.ctrl &= ~(uint32_t)(FPV_CTRL_RUN | FPV_CTRL_TX);
}

int fpv_img_poll(void)
{
	uint32_t t0, comp, ctrl = fpv_img.ctrl;
	int work = 0;

	fpv_img.loops++;
	if ((ctrl & FPV_CTRL_RUN) && fpv_img.state == FPV_IMG_IDLE)
		rx_start();
	else if (!(ctrl & FPV_CTRL_RUN) && fpv_img.state != FPV_IMG_IDLE)
		rx_stop();
#if FPV_IMG_TX
	if ((ctrl & FPV_CTRL_TX) && !s_tx_on)
		tx_start();
	else if (!(ctrl & FPV_CTRL_TX) && s_tx_on)
		tx_stop();
#endif
	t0 = now();                         /* (start/stop are one-off and not in the cycle statistics) */

	comp = (uint32_t)dmac_is_complete();   /* one snapshot of the completion latches per pass */
	if (fpv_img.state == FPV_IMG_RUNNING) {
		if (comp & s_mask)
			rx_reap();
		if (!s_landed) {                    /* diagnostics until the first segment lands */
			fpv_img.dbg_rx_sr = iord(AXIQ_SR0);
			fpv_img.dbg_rx_fifo = iord(DMA_FIFO_STAT);
		}
		if (s_landed - s_done > fpv_img.backlog_max)
			fpv_img.backlog_max = s_landed - s_done;
		/* one segment per pass, then the read-ahead is topped up before the next */
		if (s_done != s_landed) {
			uint32_t sr;
			uint32_t tp = now();
			rx_process(s_done);
			tp = now() - tp;
			s_line_rx += tp;
			s_line_segs++;
#ifdef FPV_IMG_SPLIT
			fpv_img.cyc_rx += tp;
#endif
			s_done++;
			fpv_img.rx_done = s_done;
			if (!(s_done & 8191u)) {        /* heartbeat: the head also moves without records (sync lost) */
				fpv_img.sync_state = sync_state() | (syn.reacqs << 16);
				if (fpv_img.rec_slots)
					s_head_dirty = 1;
			}
			fpv_img.rx_landed = s_landed;
			/* per-segment housekeeping: AXIQ overrun latch, DMA configuration errors */
			sr = axiq_fifo_rx_sr(AXIQ_BANK_0, s_fifo, AXIQ_SR_FIELD_ERROVER);
			if (sr) {
				if (!fpv_img.rx_ovr)
					fpv_img.rx_ovr_first = s_done;
				fpv_img.rx_ovr++;
				axiq_fifo_rx_cr(AXIQ_BANK_0, s_fifo, AXIQ_CR_CLRERR, AXIQ_CR_CLRERR);
				axiq_fifo_rx_cr(AXIQ_BANK_0, s_fifo, AXIQ_CR_CLRERR, 0);
			}
			if (iord(DMA_CFGERR_STAT)) {
				fpv_img.dma_cfg_err++;
				dmac_clear_errcfg();
			}
			comp = (uint32_t)dmac_is_complete();   /* fresh: a record emitted in the chain may have retired one */
			work = 1;
		}
		rx_post();
		if (s_rec_busy || s_head_busy || s_head_dirty)
			work |= rec_poll_c(comp);
	}
#if FPV_IMG_TX
	if (s_tx_on) {
#ifdef FPV_IMG_SPLIT
		uint32_t tp = now();
		int w = tx_poll(comp);
		if (w)
			fpv_img.cyc_tx += now() - tp;
		work |= w;
#else
		work |= tx_poll(comp);
#endif
	}
#endif
	if (work) {
		uint32_t d = now() - t0;
		if (d > fpv_img.cyc_pass_max)
			fpv_img.cyc_pass_max = d;
		fpv_img.cyc_busy_lo += d;
		s_line_busy += d;
		s_line_passes++;
		if (d > s_line_pmax)
			s_line_pmax = d;
		fpv_img.hist_pass[(d >> FPV_HIST_PASS_SH) < 15u ? d >> FPV_HIST_PASS_SH : 15u]++;
		if (syn.lines != s_lines0) {    /* busy cycles of everything since the previous line start */
			/* one line since the last start, PLL locked: a relock or a stretch without lines (once the
			 * sync stalled for 2.7 s and the next "line" read 1 973 863 751 cycles) is not a line time */
			if (syn.lines > 2 && syn.pol && syn.line_lock && syn.lines - s_lines0 == 1u) {
				fpv_img.cyc_line_last = s_line_busy;
				if (s_line_busy > fpv_img.cyc_line_max) {
					fpv_img.cyc_line_max = s_line_busy;
					fpv_img.line_max_segs = s_line_segs;
					fpv_img.line_max_passes = s_line_passes;
					fpv_img.line_max_rx = s_line_rx;
					fpv_img.line_max_pass = s_line_pmax;
				}
				fpv_img.hist_line[(s_line_busy >> FPV_HIST_LINE_SH) < 15u ? s_line_busy >> FPV_HIST_LINE_SH : 15u]++;
				fpv_img.cyc_lines++;
			}
			s_lines0 = syn.lines;
			s_line_busy = s_line_segs = s_line_passes = s_line_rx = s_line_pmax = 0;
		}
		fpv_img.lines = syn.lines;
	}
	return work;
}

/* for the ISS harness: sync state of the running chain */
const fpv_sync *fpv_img_sync(void) { return &syn; }
