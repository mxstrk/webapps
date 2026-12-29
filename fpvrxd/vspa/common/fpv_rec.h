/* SPDX-License-Identifier: MPL-2.0 */
/* fpvrxd VSPA -> host line record (format 1: video samples on the VSPA's 11.52 MS/s grid).
 * One record per line handled with field lock whose line has a picture row or a colour burst.
 * 32-byte header + FPV_REC_N SM16 samples = 1536 bytes, one cache-line-aligned slot.
 * Payload: the raw VSPA half_fixed words (sign-magnitude, bit 15 = sign, bits 14..0 = |x| in Q15 units of
 * dphi/pi; 0x8000 = -0), exactly as the video ring holds them. The host converts with fpv_sm16i().
 * (Format 0 carried two's complement int16; the VCPU converted every sample.) */
#ifndef FPV_REC_H
#define FPV_REC_H
/* Format 2 (stage 6, vspa/kernels/chroma, the RX-only product image): the VSPA has separated luma and demodulated the
 * chroma. Same 32-byte header (flags bits 8..11 = 2), then FPV_REC2_N SM16 words (the kernel's output, fpv_chroma.h):
 *   [FPV_REC2_LUMA, +640)  luma(r), r = 104 .. 743 (record-sample index r: r = 0 at s0, as format 1's samples[r])
 *   [FPV_REC2_ZR,   +320)  Re z(r), r = 104, 106 .. 742   z = U/V baseband, phase relative to r = 0
 *   [FPV_REC2_ZI,   +320)  Im z(r)
 *   [FPV_REC2_YB,   +64)   y(r) = x(r) - fpv_rec2_blank(hdr), r = 64 .. 127 (the burst window)
 * then 16 zero words: FPV_REC2_LEN = 2720 B of record in an FPV_REC2_SLOT = 2752-B slot (43 x 64 B); the image DMAs
 * the whole slot. Everything is linear in y = x - blank; polarity, AGC, burst phase, V switch and PAL-D stay on the
 * host. Burst-only lines (row -1) carry the same payload; the host reads only the burst window. */

#include <stdint.h>

#define FPV_REC_N 752          /* samples per record: 0H - 0.52 us .. 0H + 64.8 us */
#define FPV_REC_PRE 6          /* samples before floor(0H) */

#define FPV_RF_LINE_LOCK 0x1u
#define FPV_RF_FIELD_LOCK 0x2u
#define FPV_RF_BURST 0x4u      /* the line carries a colour burst (pal_has_burst) */
#define FPV_RF_POL_NEG 0x8u    /* polarity -1: the sync tip is the HIGH side of the raw video */
#define FPV_RF_FMT_SHIFT 8     /* bits 8..11: record format. 0 = format 1 (images before stage 6 write 0 there), */
#define FPV_RF_FMT_MASK 0xF00u /* 2 = format 2 (FPV_REC2_*, below) */
#define FPV_RF_FRAME_SHIFT 16  /* bits 16..31: frame counter (low 16 bits) */

/* record format of a header's flags: 1 or 2 (0 in the field = format 1) */
static inline uint32_t fpv_rec_fmt(uint32_t flags) { uint32_t f = (flags & FPV_RF_FMT_MASK) >> FPV_RF_FMT_SHIFT; return f ? f : 1u; }

/* SM16 payload word -> signed Q15 integer (-0 -> 0) */
static inline int32_t fpv_sm16i(uint32_t w) { int32_t m = (int32_t)(w & 0x7FFFu); return (w & 0x8000u) ? -m : m; }

typedef struct {
	uint32_t seq;       /* record sequence number (written last on silicon) */
	uint16_t line;      /* 1..625 */
	int16_t row;        /* 0..575, -1 = burst-only line */
	uint32_t flags;
	uint32_t s0;        /* absolute video-sample index of samples[0] (wraps at 2^32) */
	int32_t t0_q16;     /* 0H relative to s0, in samples, Q16 */
	int32_t period_q16; /* measured line period in samples, Q16 */
	int32_t sync_q4;    /* sync-tip level, polarity corrected (pol * raw), Q15 units * 16 */
	int32_t blank_q4;   /* blanking level, same units */
} fpv_rec_hdr;

/* ---- Host ring (VSPA -> host DDR by DMA; image/include/fpv_img.h) ----
 * The host allocates the ring in the iqflood carveout and writes its LA9310-side AXI base (4 KB aligned) and the slot
 * count (a power of two) into the image's control block. Layout from the base:
 *   +0                                   fpv_ring_head (64 B), rewritten after every record
 *   +FPV_RING_SLOT_OFF + k*slot_bytes    slot k: fpv_rec_hdr + FPV_REC_N SM16 samples (format 1: 1536 B), or
 *                                        + FPV_REC2_N words + pad (format 2: 2752 B); the head's version/slot_bytes say which
 * Record with sequence number q goes to slot q & (slots - 1). Per record the image issues
 *   1. the slot write (DMA channel 0xC; the payload is copied out of the video ring by the AU first, format 2: and
 *      run through the chroma kernel),
 *   2. after (1) has completed: the 64-B head write (channel 0xD), prod = records written, lost = records dropped.
 * seq also counts dropped records, and a head is only posted while no slot write is in flight: prod + lost is the next
 * seq (not prod alone), and PCIe posted writes stay in order, so every slot below it is final. The host keeps its own
 * seq r: while r < prod + lost, take slot r & (slots-1) and check its seq: == r is the record, older = the image dropped
 * r, newer = the host was lapped. Read prod and lost with one 64-bit load. The host never reads over the EP window.
 * Reader: src/ring_source.h.
 * All words little endian. */
#define FPV_RING_MAGIC 0x52565046u    /* LE bytes "FPVR" */
#define FPV_RING_VERSION 1u           /* format-1 ring: slot_bytes = FPV_REC_BYTES */
#define FPV_RING_VERSION2 2u          /* format-2 ring: slot_bytes = FPV_REC2_SLOT */
#define FPV_REC_BYTES 1536u           /* sizeof(fpv_rec_hdr) + 2 * FPV_REC_N */
#define FPV_RING_SLOT_OFF 4096u

/* format 2 (see the top of this file) */
#define FPV_REC2_N 1344u              /* payload words (= fpv_chroma.h FPV_CH_OUTN) */
#define FPV_REC2_LUMA 0u
#define FPV_REC2_ZR 640u
#define FPV_REC2_ZI 960u
#define FPV_REC2_YB 1280u
#define FPV_REC2_R0 104               /* r of luma[0] and z[0]; z[k] is at r = FPV_REC2_R0 + 2 k */
#define FPV_REC2_NL 640
#define FPV_REC2_NC 320
#define FPV_REC2_YB_R0 64             /* r of the burst window's first word */
#define FPV_REC2_LEN 2720u            /* header + payload */
#define FPV_REC2_SLOT 2752u           /* slot = DMA size = file stride: header + payload + 16 zero words */
/* the blank level the VSPA subtracts (raw Q15 units, rounded half away from zero): header blank_q4 is pol * raw * 16 */
static inline int32_t fpv_rec2_blank(uint32_t flags, int32_t blank_q4)
{
	const int32_t pb = (flags & FPV_RF_POL_NEG) ? -blank_q4 : blank_q4;
	return pb >= 0 ? (pb + 8) >> 4 : -((-pb + 8) >> 4);
}

typedef struct {
	uint32_t magic;          /* FPV_RING_MAGIC */
	uint32_t version;        /* FPV_RING_VERSION (format 1) or FPV_RING_VERSION2 (format 2) */
	uint32_t slot_bytes;     /* FPV_REC_BYTES or FPV_REC2_SLOT */
	uint32_t slots;          /* slot count (as configured) */
	uint32_t prod;           /* records written: slots 0..prod-1 (mod slots) are complete */
	uint32_t lost;           /* records the image dropped (previous slot write still busy, or no ring configured) */
	uint32_t rx_ovr;         /* AXIQ RX overruns since the stream start (samples lost: a time step in the records) */
	uint32_t tx_under;       /* AXIQ TX underruns while playing */
	uint32_t lines;          /* lines handled by the sync stage */
	uint32_t cyc_line_max;   /* worst busy VSPA cycles in one 64 us line since the start (budget 47 186) */
	uint32_t sync_state;     /* bits 0-1 pol (1 = +, 3 = -, 0 = acquiring), 2 acq phase, 3 PLL tracking, 4 line lock,
	                          * 5 field lock (fpv_sync.h); also published without records (every 8192 segments) */
	uint32_t reacqs;         /* track losses that went back to acquisition */
	uint32_t relocks;        /* PLL (re)starts from an edge */
	uint32_t acq_capped;     /* acquisition phase-1 pushes cut at FPV_ACQ_EV_CAP (high = noise) */
	uint32_t slice_capped;   /* locked pushes cut at FPV_SLICE_EV_CAP */
	uint32_t rx_done;        /* RX segments processed (the head heartbeat: 8192 segments = 45.5 ms at 92.16 MSps) */
} fpv_ring_head;

#endif
