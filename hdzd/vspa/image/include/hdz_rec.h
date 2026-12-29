/* SPDX-License-Identifier: MPL-2.0 */
/* HDZ-B VSPA -> host symbol record and host ring (SPEC.md §9, record v1).
 * Slot write, then the ring head behind it.
 *
 * Record (one per TRACK symbol, 528 B = 132 words, little endian), written by hdz_track() (kernels/chain):
 *   w0  0x485A0000 | p << 8 | decided << 1 | 1      ("ZH" magic in the high half; p = pilot phase of the symbol;
 *                                                   decided = 0: loops still settling, payload is NOT valid)
 *   w1  symbol sequence number = ring index q (the image keeps the chain's symbol counter equal to its record count)
 *   w2  CPE phi (Q15 of pi, low half) | timing error (samples Q16, low 16 bits, high half)
 *   w3  f: carrier frequency after this symbol's loop update, Q32 turns per 27 MS/s sample
 *   w4..w131  16QAM hard decisions of all 1024 bins, bit-reversed order, H-capture layout:
 *       per 64 cells [op1 L0, op1 L1, op2 L0, op2 L1] x 2 words; lane n -> bit n%32 of word n/32; lane 2c = I and
 *       2c+1 = Q of cell c; op1 bits = sign of z (b0 I, b1 Q), op2 bits = |z| > T (b2, b3).
 *
 * Host ring (host DDR, iqflood carveout; base 4 KB aligned, LA9310-side AXI address in hdz_img.rec_base):
 *   +0                                         hdz_ring_head (64 B), rewritten after every record
 *   +HDZ_RING_SLOT_OFF + k * HDZ_REC_STRIDE    slot k: the 528-B record (the last 48 B of the 576-B stride are unused)
 * Record q goes to slot q & (slots - 1). Per record the image issues
 *   1. the 528-B slot write (DMA channel 0xC), 2. after (1) has completed: the 64-B head write with prod = q + 1 (0xD).
 * PCIe posted writes stay in order: when the host sees head.prod > q, slot q & (slots-1) is complete. The host keeps its
 * own read index r: while r < prod, take slot r & (slots-1) and check w1 == r (w1 > r: lapped, records lost).
 * head.lost counts records the image itself dropped (previous slot write still busy, or no ring configured): those
 * sequence numbers never appear. */
#ifndef HDZ_REC_H
#define HDZ_REC_H

#include <stdint.h>

#define HDZ_REC_WORDS 132u
#define HDZ_REC_BYTES 528u            /* 16 B header + 512 B decisions */
#define HDZ_REC_STRIDE 576u           /* slot stride in the host ring: 9 x 64 B */
#define HDZ_RING_SLOT_OFF 4096u
#define HDZ_REC_MAGIC_HI 0x485Au      /* w0 >> 16 */
#define HDZ_RF_VALID 0x1u             /* w0 bit 0 */
#define HDZ_RF_DECIDED 0x2u           /* w0 bit 1: payload valid */

#define HDZ_RING_MAGIC 0x525A4448u    /* LE bytes "HDZR" */
#define HDZ_RING_VERSION 1u

typedef struct {
	uint32_t magic;          /* HDZ_RING_MAGIC */
	uint32_t version;        /* HDZ_RING_VERSION */
	uint32_t slot_bytes;     /* HDZ_REC_BYTES */
	uint32_t slot_stride;    /* HDZ_REC_STRIDE */
	uint32_t slots;          /* slot count (as configured, power of two) */
	uint32_t prod;           /* records written: slots 0..prod-1 (mod slots) are complete */
	uint32_t lost;           /* records the image dropped */
	uint32_t rx_ovr;         /* AXIQ RX overruns since the stream start (samples lost) */
	uint32_t sym_lost;       /* symbols whose 54 MS/s span was overwritten before TRACK could run (skipped) */
	uint32_t state;          /* hdz_img state (HDZ_IMG_*) */
	uint32_t cyc_sym_max;    /* worst busy VSPA cycles in one symbol window (budget 16 896 at 432 MHz) */
	uint32_t spare[5];
} hdz_ring_head;

#endif
