/* SPDX-License-Identifier: MPL-2.0 */
/*
 * HDZ-B VSPA image: AXIQ RX pump at 54 MSps, one TRACK symbol (kernels/chain hdz_track) per OFDM symbol as soon as its
 * span has landed, 528-B symbol records DMA'd into a host ring (hdz_rec.h).
 *
 *   AXIQ RX FIFO (card 1: rx index 2 = DMA ch 1, FIFO RX0, 0x44001000) at 54 MSps (DCS 108, rx_dcs 1: the host applies
 *   TX+RX 54 MS/s or RX-only 6.75 MS/s), DMAC_RDC 512-sample commands -> 8-slot ring in IPPU DMEM
 *   (4 096 words = 16 KB, stream sample n at ring[n % 4096]) -> hdz_track() reads its 2 143-sample span (decimator
 *   history 31 + 2 112) straight from the ring (line-aligned start 2 a27) -> record (VCPU, double-buffered)
 *   -> DMA channel 0xC into the host ring slot, then the 64-B ring head behind it on 0xD.
 *
 * VSPA 432 MHz: one 512-sample command = 4 096 cycles, one symbol (2 112 samples at 54 MSps) = 16 896 cycles.
 *
 * TRACK starts from a state injected by the host (inj_t_hi/lo, inj_f, inj_p0: the values
 * ACQ will hand over, absolute 27 MS/s stream index counted from the first sample after the FIFO enable) when
 * HDZ_CTRL_INJECT is set with RUN; without it the image acquires (HDZ_HAVE_ACQ builds) or stays in HDZ_IMG_ACQ.
 *
 * Contract with the board main: hdz_img_init() once after the handshake; then
 *   loop { if park requested: hdz_img_stop(); park; } hdz_img_poll(); }
 * hdz_img_poll() returns after at most one hdz_track() (one symbol) or one RX reap; hdz_img_stop() aborts every DMA
 * channel the image owns and disables the AXIQ FIFO. rfnm_qec must be unloaded while it runs.
 */
#ifndef HDZ_IMG_H
#define HDZ_IMG_H

#include <stdint.h>
#include "hdz_rec.h"

#define HDZ_IMG_MAGIC 0x475A4448u   /* LE bytes "HDZG" */
#define HDZ_IMG_VERSION 3u          /* 2: inject handshake + raw dump (48..59); 3: split TX fetch + fetch latency (60, 61) */

/* RX layout. Default: 512-sample commands (4 096 cycles each), 8 slots = 4 096 words (16 KB, all of IPPU): the two
 * queued commands cover one whole hdz_track call (<= ~7 k ISS). With -DHDZ_YIELD (hdz_track calls
 * hdz_yield() so that no stretch exceeds ~1.6 k ISS) the image pumps inside hdz_track and uses 256-sample commands,
 * 12 slots = 3 072 words (12 KB), which leaves IPPU room for the TX DAC slots. Rule: the RX latch / avail count cannot
 * see 0 in flight, so two landings must never fall between two pump checks -> every stretch without a pump check
 * must stay < one RX command (2 048 cycles); 2.4 k stretches lost segments on the ISS. */
#ifdef HDZ_YIELD
#define HDZ_RX_SEG 256u             /* 2 048 cycles: the chain's yield stretches are <= 1 605 ISS */
#define HDZ_RX_SLOTS 12u
#else
#define HDZ_RX_SEG 512u
#define HDZ_RX_SLOTS 8u
#endif
#define HDZ_RING_W (HDZ_RX_SEG * HDZ_RX_SLOTS)
#define HDZ_RX_AHEAD 2u             /* read commands in flight at most (the DMA channel queue depth) */
#define HDZ_SYM54 2112u             /* 54 MS/s samples per OFDM symbol */
#define HDZ_SPAN_PRE 32u            /* line-aligned history in front of 2 a27 (the decimator reads 31) */
#define HDZ_IPPU_BYTES 16384u

/* TX playback (test feature for the board self-loop). Default 0 = RX-only product build.
 * Plan B (default with HDZ_IMG_TX=1): the host loop is cs16 two's complement I,Q at
 *   54 MS/s, already x2-interpolated (tools/hdz_txloop.cpp, 7 frames); read DMA ch 0x8 (DMAC_RD, no conversion)
 *   straight into an IPPU DAC slot -> DMA ch 0xB (DMAC_FIFO, no conversion) -> AXIQ TX0 -> DAC 54 MSps
 *   (tx_dcs 1 at DCS 108). The DAC words equal the loop file words.
 * Plan C (fallback, HDZ_IMG_TX_X2=1, if PCIe cannot sustain 216 MB/s): 27 MS/s cs16 loop (cs8 content << 7) ->
 *   DMAC_RDC (-> SM16) into a VCPU slot -> vendor X2_interp_tap32_filter (ip54 = 2 x hb54) -> DAC slot ->
 *   DMAC_FIFO | DMAC_WRC. Needs X2_interp_tap32_filter.sx + include/hdz_ip54_taps.h.
 * tx_segs (word 13) counts DAC commands of HDZ_TX_SEG samples: B 4 * HDZ_TX_SEG loop bytes each, C 2 * HDZ_TX_SEG. */
#ifndef HDZ_IMG_TX
#define HDZ_IMG_TX 0
#endif
#ifndef HDZ_IMG_TX_X2
#define HDZ_IMG_TX_X2 0
#endif
#ifndef HDZ_TX_SEG
#ifdef HDZ_YIELD
#define HDZ_TX_SEG 256u             /* B with yield: 3 x 256 words of IPPU next to the 3 072-word ring */
#else
#define HDZ_TX_SEG 1024u            /* DAC samples per DAC command (1 024 = 8 192 cycles at 54 MSps / 432 MHz) */
#endif
#endif
#define HDZ_TX_BB (HDZ_TX_SEG / 2u) /* C only: 27 MS/s samples per fetch */
#ifndef HDZ_TX_SLOTS
#if HDZ_IMG_TX_X2
#define HDZ_TX_SLOTS 2u             /* C: two queued; the x2 writes a slot once its command retired */
#else
#ifdef HDZ_YIELD
#define HDZ_TX_SLOTS 4u             /* B with yield: 2 at the DAC + 2 fetches (3 slots: 61 underruns per 434 on the ISS, 4: 6); 3 072 + 1 024 words = IPPU */
#else
#define HDZ_TX_SLOTS 3u             /* B: two queued at the DAC + one being fetched */
#endif
#endif
#endif
#define HDZ_CH_FETCH 0x8u           /* B: first half of each slot */
#define HDZ_CH_FETCH2 0x9u          /* B: second half, concurrently (measured: one channel reads 1 KB from
                                     * host DDR in ~5.7 us = 175 MB/s < 216: ~1.2 us + 4.5 us/KB
                                     * per channel, serial; channels in parallel add up) */
#define HDZ_CH_DAC 0xBu
#define HDZ_DAC_AXI 0x4400B000u

/* ctrl (host) */
#define HDZ_CTRL_RUN 0x1u           /* RX stream + receiver + records on */
#define HDZ_CTRL_IQSWAP 0x2u        /* AXIQ RX IQ-swap bit */
#define HDZ_CTRL_INJECT 0x4u        /* start TRACK from inj_* (until ACQ exists) instead of ACQ */
#define HDZ_CTRL_TX 0x8u            /* TX playback on (HDZ_IMG_TX builds only) */
#define HDZ_CTRL_TXIQSWAP 0x10u     /* AXIQ TX IQ-swap bit */

/* state */
#define HDZ_IMG_IDLE 0u
#define HDZ_IMG_ACQ 1u              /* running, no TRACK yet: on-VSPA acquisition (HDZ_HAVE_ACQ) or waiting for an inject */
#define HDZ_IMG_TRACK 2u            /* running, one hdz_track per symbol */
#define HDZ_IMG_ARM_FAILED 3u

#define HDZ_CH_REC 0xCu
#define HDZ_CH_HEAD 0xDu
#define HDZ_CH_DUMP 0xEu            /* raw dump writes */

typedef struct {
	/* 0..15: identity and host parameters */
	uint32_t magic;          /*  0 HDZ_IMG_MAGIC (written last by hdz_img_init) */
	uint32_t version;        /*  1 HDZ_IMG_VERSION | 54 << 16 (input MSps) */
	uint32_t state;          /*  2 HDZ_IMG_* */
	uint32_t ctrl;           /*  3 host: HDZ_CTRL_* */
	uint32_t rx_index;       /*  4 host: iqplayer rx index 0..3 (default 2 = card 1) */
	uint32_t rec_base;       /*  5 host: LA9310-side AXI byte address of the host ring (hdz_rec.h), 4 KB aligned */
	uint32_t rec_slots;      /*  6 host: slots, a power of two (0 = records not written) */
	uint32_t inj_t_hi;       /*  7 host: injected TRACK start t, integer part (27 MS/s stream index) */
	uint32_t inj_t_lo;       /*  8 host: fractional part, Q32 */
	uint32_t inj_f;          /*  9 host: carrier frequency, Q32 turns per 27 MS/s sample */
	uint32_t inj_p0;         /* 10 host: pilot phase of the first TRACK symbol (0..3) */
	uint32_t ccnt_ok;        /* 11 fw: the cycle counter advanced after hdz_img_init enabled it */
	uint32_t tx_base;        /* 12 host: AXI byte address of the TX loop (cs16 two's complement, 27 MS/s) */
	uint32_t tx_segs;        /* 13 host: loop length in DAC commands of HDZ_TX_SEG samples (see above), >= 1 */
	uint32_t rebases;        /* 14 stream-index rebases (t_int, rx_posted/landed drop by 2 HDZ_REBASE_N / HDZ_RX_SEG) */
	uint32_t yields;         /* 15 hdz_yield calls (HDZ_YIELD builds) */
	/* 16..47: counters (fw) */
	uint32_t starts;         /* 16 */
	uint32_t loops;          /* 17 poll passes */
	uint32_t rx_posted;      /* 18 RX read commands posted since start */
	uint32_t rx_landed;      /* 19 RX segments landed */
	uint32_t rx_ovr;         /* 20 AXIQ RX overrun latches seen */
	uint32_t rx_ovr_first;   /* 21 rx_landed at the first overrun */
	uint32_t dma_xfr_err;    /* 22 */
	uint32_t dma_cfg_err;    /* 23 */
	uint32_t arm_spins;      /* 24 */
	uint32_t symbols;        /* 25 hdz_track calls since start */
	uint32_t decided;        /* 26 symbols with decisions */
	uint32_t records;        /* 27 records handed to the DMA (= the host ring's producer index) */
	uint32_t rec_lost;       /* 28 records dropped (previous slot write busy, or no ring) */
	uint32_t sym_lost;       /* 29 spans overwritten before TRACK ran (symbol skipped, state advanced by 1056) */
	uint32_t acq_polls;      /* 30 passes in HDZ_IMG_ACQ (hook calls) */
	uint32_t backlog_max;    /* 31 largest (landed - span end) at a TRACK start, in samples */
	uint32_t cyc_pass_max;   /* 32 longest work pass (cycles) */
	uint32_t cyc_track_max;  /* 33 longest hdz_track call (cycles) */
	uint32_t cyc_track_last; /* 34 */
	uint32_t cyc_sym_max;    /* 35 largest busy cycles between two TRACK starts (one symbol window) */
	uint32_t cyc_sym_last;   /* 36 */
	uint32_t cyc_busy_lo;    /* 37 busy cycles since start (wraps) */
	uint32_t t_int;          /* 38 TRACK state: t integer part (next symbol), for the host's monitor */
	uint32_t f;              /* 39 TRACK state: f */
	uint32_t rec_wait;       /* 40 spins waiting for the previous record's slot DMA before hdz_track (expected 0) */
	uint32_t tx_fetched;     /* 41 fetches landed */
	uint32_t tx_played;      /* 42 DAC commands posted */
	uint32_t tx_done;        /* 43 DAC commands retired */
	uint32_t tx_under;       /* 44 AXIQ TX underrun latches seen while playing */
	uint32_t tx_late;        /* 45 a DAC post found the queue already empty (starved) */
	uint32_t acq_k;          /* 46 AGC gain index at the last handover (int32), G = 2^(k/16) */
	uint32_t cyc_acq_max;    /* 47 longest hdz_acq_step call */
	/* 48..63 (version 2): host-assisted acquisition */
	uint32_t inj_req;        /* 48 host: += 1 after writing inj_t_hi/lo, inj_f, inj_p0 (and DECIM_FLT_BUFF if wanted) */
	uint32_t inj_ack;        /* 49 fw: = inj_req once applied (TRACK restarted from inj_*) */
	uint32_t inj_late;       /* 50 fw: injects whose first span was already overwritten (TRACK then skips forward) */
	uint32_t dump_base;      /* 51 host: AXI byte address of the raw dump region, 16-B aligned */
	uint32_t dump_segs;      /* 52 host: RX segments to dump (HDZ_RX_SEG samples = 4 HDZ_RX_SEG bytes each) */
	uint32_t dump_req;       /* 53 host: += 1 to start a dump (with RUN set) */
	uint32_t dump_ack;       /* 54 fw: = dump_req when the dump is complete (all writes landed) */
	uint32_t dump_done;      /* 55 fw: segments written so far */
	uint32_t dump_n0;        /* 56 fw: 54 MS/s stream index of the first dumped sample (multiple of HDZ_RX_SEG) */
	uint32_t dump_lost;      /* 57 fw: dump segments overwritten in the ring before their write (dump is invalid if > 0) */
	uint32_t dump_seg;       /* 58 fw: HDZ_RX_SEG (samples per dump segment) */
	uint32_t rebase_n54;     /* 59 fw: 2 HDZ_REBASE_N, the 54 MS/s index shift per rebase (see rebases, word 14) */
	/* 60..61 (version 3): TX fetch margin (B). Latency = cycles from posting a slot fetch to the poll that sees it
	 * landed (includes poll latency). Budget: a fetch posted after DAC command k - 2 is needed for command k, i.e.
	 * about 2 HDZ_TX_SEG x 8 cycles (4 096 at 256) later. */
	uint32_t fetch_lat_max;  /* 60 fw */
	uint32_t fetch_lat_last; /* 61 fw */
} hdz_img_t;                 /* 62 words */

extern _VSPA_VECTOR_ALIGN volatile hdz_img_t hdz_img;

void hdz_img_init(void);
/* one main-loop pass; returns nonzero if it did work (the ISS harness fast-forwards idle passes) */
int hdz_img_poll(void);
void hdz_img_stop(void);

/* acquisition: with -DHDZ_HAVE_ACQ (+ kernels/acq/src/hdz_acq.c) the image runs the acquisition itself (hdz_img.c
 * acq_begin). Without it, this hook is called once per pass in HDZ_IMG_ACQ; return 1 and fill *t_hi/*t_lo/*f/*p0 to
 * hand over to TRACK. The stub in hdz_img.c returns 0. */
int hdz_acq_poll(const uint32_t *ring, uint32_t ring_w, uint32_t landed, uint32_t *t_hi, uint32_t *t_lo, uint32_t *f,
                 uint32_t *p0);
void hdz_acq_reset(void);

#endif
