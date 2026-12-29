/* SPDX-License-Identifier: MPL-2.0 */
/*
 * fpvrxd VSPA image: the receive chain fed by the AXIQ RX DMA of card 1, line records DMA'd into a host ring,
 * and the TX playback of a host-resident test-card loop on card 0.
 *
 *   AXIQ RX FIFO (card 1: rx index 2 = DMA ch 1, FIFO RX0, 0x44001000), DMAC_RDC -> 4 x 512-sample ring (IPPU)
 *     FPV_IN_MSPS 92  (default): AXIQ at 92.16 MSps (DCS 184.32 with the ADC divide-by-2, rx_dcs 1: the host applies
 *                     RX at 11.52 MS/s) -> vendor decimator_4x_x32hf, the chain runs every segment
 *     FPV_IN_MSPS 184:           AXIQ at 184.32 MSps (rx_dcs 0, the 23.04 MS/s apply) -> vendor decimator_8x_x32hf,
 *                     64 samples per segment, the chain runs every second segment
 *   -> DC -> DISC -> VID -> sync (unchanged kernels) -> records: AU copy of the ring slice into a staging record
 *   -> DMA channel 0xC (DMAC_WR) into the host ring slot, then the 32-byte ring head (producer index) behind it.
 *
 *   TX: host loop of 23.04 MS/s cs16 (two's complement) -> read DMA ch 0x8 (DMAC_RDC), 128 samples per fetch
 *   -> vendor X4_interp_tap64_filter (2 calls of 64) -> 3 x 512-sample DAC slots (IPPU) -> DMA ch 0xB
 *   (DMAC_FIFO | DMAC_WRC) -> AXIQ TX FIFO (0x4400B000) -> DAC at 92.16 MSps (DCS/2).
 *
 * The control block fpv_img (VCPU DMEM, host-visible over BAR2 at 0x1f400000 + 2 * &fpv_img) carries the host's
 * parameters and the image's counters. The host never reads it in steady state: records, the producer index and
 * the counters it needs arrive by DMA in its own DDR (fpv_rec.h, "host ring").
 *
 * No main() here: the board main (boot handshake, park on the quiesce word: vspa/probe) calls fpv_img_init() once
 * and fpv_img_poll() in its loop.
 */
#ifndef FPV_IMG_H
#define FPV_IMG_H

#include <stdint.h>
#include "fpv_rec.h"

#ifndef FPV_IN_MSPS
#define FPV_IN_MSPS 92
#endif
#if FPV_IN_MSPS != 92 && FPV_IN_MSPS != 184
#error "FPV_IN_MSPS must be 92 or 184"
#endif

#define FPV_IMG_MAGIC 0x474D5046u   /* LE bytes "FPMG" */
#define FPV_IMG_VERSION 1u

#define FPV_RX_SEG 512u             /* samples per RX DMA command (2 KB) */
#define FPV_RX_SLOTS 4u             /* n-1 (decimator history), n (being processed), n+1, n+2 (posted ahead) */
#ifndef FPV_RX_AHEAD
#define FPV_RX_AHEAD 3u             /* posted - done at most: n (landed, being processed) + n+1, n+2 queued = the
                                     * DMA channel queue depth of 2. Was 2 (n+1 only: ~1 segment = 4 k cycles of
                                     * slack, silicon passes reach 9.4 k) */
#endif
#if FPV_IN_MSPS == 184
#define FPV_SEG_PER_STEP 2u         /* RX segments per chain step (128 decimated samples) */
#else
#define FPV_SEG_PER_STEP 1u
#endif

/* TX playback is a TEST feature (plan 4.5 T2: the receiver's own test card). The product image is RX-only:
 * FPV_IMG_TX defaults to 0 (no TX code, no DAC slots, FPV_CTRL_TX ignored). Build with -DFPV_IMG_TX=1 for the test. */
#ifndef FPV_IMG_TX
#define FPV_IMG_TX 0
#endif
#define FPV_IPPU_BYTES 16384u       /* IPPU DMEM (.idram 0x4000-0x7FFF) */

/* Record format (fpv_rec.h). 2 = stage 6: the AU separates luma and demodulates the chroma (kernels/chroma) and the
 * host gets 2752-B slots; only the RX-only product build has the memory for it (record + scratch: IPPU 2.9 KB + VCPU
 * 3.8 KB). 1 = the raw video samples (1536-B slots), the default of the TX test build (IPPU and VCPU DMEM full). */
#ifndef FPV_REC_FMT
#define FPV_REC_FMT (FPV_IMG_TX ? 1 : 2)
#endif
#if FPV_REC_FMT == 2
#define FPV_REC_SLOT FPV_REC2_SLOT
#define FPV_RING_VER FPV_RING_VERSION2
#elif FPV_REC_FMT == 1
#define FPV_REC_SLOT FPV_REC_BYTES
#define FPV_RING_VER FPV_RING_VERSION
#else
#error "FPV_REC_FMT must be 1 or 2"
#endif
#define FPV_TX_BB 256u              /* 23.04 MS/s samples per fetch (1 KB) */
#define FPV_TX_SEG 1024u            /* DAC samples per DAC DMA command (4 KB, 11.1 us = 8192 cycles) */
#define FPV_TX_SLOTS 2u             /* DAC slots (IPPU, 8 KB): one plays while the other is refilled + queued */
/* TX host fetches in flight: 1 = one read on channel 0x8 (ISS-gated default); 2 = two reads alternating on channels
 * 0x8 and 0x9 (one command per channel, so each completion latch is exact). With one fetch the board plays
 * 64.0 MSps instead of 92.16: with one fetch in flight the PCIe read latency must stay below one DAC command (11.1 us). */
#ifndef FPV_TX_FETCHN
#define FPV_TX_FETCHN 1u
#endif
#define FPV_TX_BBSLOTS FPV_TX_FETCHN /* fetch slots (VCPU DMEM, 1 KB each): a fetch goes out once its slot is read */

/* ctrl (host) */
#define FPV_CTRL_RUN 0x1u           /* RX stream + chain + records on */
#define FPV_CTRL_IQSWAP 0x2u        /* AXIQ RX IQ-swap bit (low half = I, as SPEC.md expects) */
#define FPV_CTRL_TX 0x4u            /* TX playback on (starts muted: 0 after init) */
#define FPV_CTRL_TXIQSWAP 0x8u      /* AXIQ TX IQ-swap bit */
#define FPV_CTRL_POL_POS 0x10u      /* force sync polarity +1 (with RUN: applied at the next start) */
#define FPV_CTRL_POL_NEG 0x20u      /* force sync polarity -1 */

/* state */
#define FPV_IMG_IDLE 0u
#define FPV_IMG_RUNNING 1u
#define FPV_IMG_ARM_FAILED 2u

/* DMA channels and AXI addresses (iqplayer _main.c table) */
#define FPV_CH_FETCH 0x8u
#define FPV_CH_DAC 0xBu
#define FPV_CH_REC 0xCu
#define FPV_DAC_AXI 0x4400B000u

typedef struct {
	/* 0..15: identity and host parameters */
	uint32_t magic;          /*  0 FPV_IMG_MAGIC (written last by fpv_img_init) */
	uint32_t version;        /*  1 FPV_IMG_VERSION | FPV_REC_FMT << 8 | FPV_IN_MSPS << 16 */
	uint32_t state;          /*  2 FPV_IMG_* */
	uint32_t ctrl;           /*  3 host: FPV_CTRL_* */
	uint32_t rx_index;       /*  4 host: iqplayer rx index 0..3 (default 2 = card 1: adc_id = 2 * slot) */
	uint32_t rec_base;       /*  5 host: LA9310-side AXI byte address of the host ring (fpv_rec.h), 4 KB aligned */
	uint32_t rec_slots;      /*  6 host: slots in the ring, a power of two (0 = records not written) */
	uint32_t tx_base;        /*  7 host: AXI byte address of the TX loop (cs16, two's complement, 23.04 MS/s) */
	uint32_t tx_segs;        /*  8 host: loop length in fetches of FPV_TX_BB samples (1 KB each), >= 1 */
	uint32_t pol_cfg_used;   /*  9 fw: sync polarity the running chain was started with */
	uint32_t ccnt_ok;        /* 10 fw: 1 = the cycle counter advanced after fpv_img_init enabled it (cyc_* valid) */
	/* 11..15 diagnostics: cycles need a ticking counter (ccnt_ok) */
	uint32_t dbg_fetch_lat_max;  /* 11 TX fetch: cycles from post to the pass that saw it landed, max */
	uint32_t dbg_fetch_lat_last; /* 12 same, last fetch */
	uint32_t dbg_dac_iv_max;     /* 13 cycles between two DAC retires, max (8192 = 92.16 MSps for 1024 samples at 737 MHz) */
	uint32_t dbg_tx_sr;          /* 14 AXIQ SR1 (TX0 field, bits 16..19) OR-ed over all DAC retires */
	uint32_t dbg_rx_sr;          /* 15 AXIQ SR0 raw, sampled every pass while the RX stream has nothing landed */
	/* 16..47: counters (fw) */
	uint32_t starts;         /* 16 */
	uint32_t loops;          /* 17 poll passes */
	uint32_t rx_posted;      /* 18 RX read commands posted since start */
	uint32_t rx_landed;      /* 19 RX segments landed (posted - in flight) */
	uint32_t rx_done;        /* 20 RX segments processed */
	uint32_t rx_ovr;         /* 21 AXIQ RX overrun latches seen */
	uint32_t rx_ovr_first;   /* 22 rx_done at the first overrun */
	uint32_t dma_xfr_err;    /* 23 transfer-error latches (any of our channels) */
	uint32_t dma_cfg_err;    /* 24 */
	uint32_t arm_spins;      /* 25 FIFO-reset spins at the last RX start */
	uint32_t lines;          /* 26 sync: lines handled */
	uint32_t records;        /* 27 records handed to the DMA (= the host ring's producer index) */
	uint32_t rec_lost;       /* 28 records dropped: the previous record's DMA was still busy, or no ring */
	uint32_t tx_fetched;     /* 29 fetches landed */
	uint32_t tx_played;      /* 30 DAC commands posted */
	uint32_t tx_done;        /* 31 DAC commands retired */
	uint32_t tx_under;       /* 32 AXIQ TX underrun latches seen while playing */
	uint32_t tx_late;        /* 33 passes where the DAC queue was empty while playing (starved) */
	uint32_t backlog_max;    /* 34 largest RX backlog seen (segments landed, not yet processed) */
	uint32_t cyc_pass_max;   /* 35 longest work pass, cycles (cycle counter) */
	uint32_t cyc_line_max;   /* 36 largest busy cycles in one video line (all work between two line starts) */
	uint32_t cyc_line_last;  /* 37 busy cycles of the last completed line */
	uint32_t cyc_busy_lo;    /* 38 busy cycles since start (wraps) */
	uint32_t cyc_lines;      /* 39 lines counted in cyc_line_* */
	uint32_t cyc_rx;         /* 40 (-DFPV_IMG_SPLIT) cycles in segment processing (decimator + chain + sync + records), wraps */
	uint32_t cyc_tx;         /* 41 (-DFPV_IMG_SPLIT) cycles in the TX state machine (incl. the x4 interpolation), wraps */
	uint32_t dbg_fetch_wait;     /* 42 TX passes where a DAC slot was free but the next fetch had not landed */
	uint32_t dbg_slot_wait;      /* 43 TX passes where a fetch had landed but no DAC slot was free */
	uint32_t dbg_dma_fifo;       /* 44 DMA_FIFO_STAT raw at the last DAC retire */
	uint32_t dbg_rx_fifo;        /* 45 DMA_FIFO_STAT raw, sampled with dbg_rx_sr */
	uint32_t dbg_ccnt_msb;       /* 46 CYC_CNTR_MSB raw after fpv_img_init (bit 31 = enabled) */
	uint32_t sync_state;         /* 47 bits 0-1 pol (1 +, 3 -, 0 acquiring), 2 acq phase, 3 tracking, 4 line lock,
	                             *    5 field lock, 16-31 reacqs (fpv_ring_head has them in full) */
	/* profile (line max 115.6 % on silicon, 61 % on the ISS): where the time goes */
	uint32_t hist_pass[16];      /* 48 work passes by cycles, FPV_HIST_PASS_SH bins (1024 cycles; 15 = the rest) */
	uint32_t hist_line[16];      /* 64 lines counted in cyc_line_* by busy cycles, FPV_HIST_LINE_SH bins (4096; the line
	                             *    budget 47 186 = bin 11.5; 15 = the rest) */
	uint32_t line_max_segs;      /* 80 RX segments processed in the line that set cyc_line_max (11.5 nominal at 92 MSps) */
	uint32_t line_max_passes;    /* 81 work passes in it */
	uint32_t line_max_rx;        /* 82 cycles of it spent in segment processing (the rest: TX, records, DMA upkeep) */
	uint32_t line_max_pass;      /* 83 its longest pass */
} fpv_img_t;

#define FPV_HIST_PASS_SH 10u
#define FPV_HIST_LINE_SH 12u

extern _VSPA_VECTOR_ALIGN volatile fpv_img_t fpv_img;

/* Contract with the board main (probe/fw overlay _main.c; the boot handshake and park logic stay THERE, not here):
 *   fpv_img_init() once after the handshake; then loop { if park requested: fpv_img_stop(); park; } fpv_img_poll(); }
 *   fpv_img_stop() aborts every DMA channel the image owns (RX, 0x8, 0xB, 0xC, 0xD) and disables the AXIQ FIFOs, so
 *   a host park + swap_back never races an image DMA. fpv_img_poll() returns after at most one segment of work
 *   (worst ~6.4 k ISS cycles), so the park_req poll latency stays < 10 us.
 * The cycle counter reads 0 after a fast swap, so fpv_img_init
 *   enables it itself and reports ccnt_ok. NOT with the vendor ccnt_enable(): it sets only the enable bit and the counter
 *   never ticks . fpv_img_init writes
 *   CYC_CNTR_MSB = 0x80000000 (enable) and CYC_CNTR_LSB = 0.
 * rfnm_qec (host driver) MUST be unloaded while this image runs: it programs the VSPA's ONE
 *   set of DMA command registers (DMEM/AXI/BCNT/XFR_CTRL, channel 0) from the host at any time (revive retry every
 *   2 s after each VSPA boot), which can corrupt a command the image is writing, and once its layout check passes
 *   it DMA-writes 60 B into DMEM bytes 0x2580 and 0x2600 (+ 0x2400/0x2480 with tx_write). */

void fpv_img_init(void);
/* one main-loop pass; returns nonzero if it did work (the ISS harness fast-forwards idle passes) */
int fpv_img_poll(void);
void fpv_img_stop(void);

#endif
