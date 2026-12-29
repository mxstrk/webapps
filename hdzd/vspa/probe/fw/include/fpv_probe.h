/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * fpv-probe: the probe block in VCPU DMEM.
 *
 * The host reads it over BAR2: host physical 0x1f400000 + the byte address of the
 * symbol _fpv_probe in the .eld symtab. vspa/board/tools/hdz_img.py reads and
 * decodes the block on the board. The block lives in .data (it
 * has an initialiser), so crt0 never clears it: counters survive a re-entry at the
 * image entry point (a GO after the park).
 *
 * Word layout is the contract with hdz_img.py. Keep FPV_PROBE_VERSION in step.
 */
#ifndef FPV_PROBE_H
#define FPV_PROBE_H

#include <stdint.h>

#define FPV_PROBE_MAGIC 0x50565046u   /* LE bytes "FPVP" */
#define FPV_PROBE_VERSION 1u
#define FPV_PROBE_SWVER 0xF9B00001u   /* written to the VSPA SWVERSION register */

/* one heartbeat every 2^FPV_BEAT_SHIFT VSPA cycles (cycle counter, not loop count):
 * 2^20 cycles = 1.42 ms at 737.28 MHz, ~700 beats/s; wraps after ~70 days */
#ifndef FPV_BEAT_SHIFT
#define FPV_BEAT_SHIFT 20
#endif

/* state */
#define FPV_ST_LOADED 0u    /* image loaded, main() not reached */
#define FPV_ST_BOOTWAIT 1u  /* Boot Complete posted, waiting for the SPM word */
#define FPV_ST_RUNNING 2u   /* handshake done, heartbeat ticking */
#define FPV_ST_PARKED 3u    /* parked in the done state (no reply sent) */

/* park_reason */
#define FPV_PARK_NONE 0u
#define FPV_PARK_MBOX0 1u   /* a word arrived on VCPU-IN mailbox 0 */
#define FPV_PARK_MBOX1 2u   /* a word arrived on VCPU-IN mailbox 1 */
#define FPV_PARK_HOST 3u    /* the host wrote FPV_PARK_REQ into park_req */

#define FPV_PARK_REQ 0x4B524150u      /* LE bytes "PARK": host -> park_req */

typedef struct {
    uint32_t magic;       /*  0 FPV_PROBE_MAGIC (load-time data: present as soon as the image is loaded) */
    uint32_t version;     /*  1 FPV_PROBE_VERSION */
    uint32_t state;       /*  2 FPV_ST_* */
    uint32_t beat;        /*  3 heartbeat, +1 per 2^FPV_BEAT_SHIFT cycles while RUNNING */
    uint32_t loops;       /*  4 main-loop passes while RUNNING (free running, wraps) */
    uint32_t ccnt_lo;     /*  5 cycle counter (low word) at the last beat: d(ccnt)/d(wall) = VSPA clock */
    uint32_t entries;     /*  6 times main() was entered (1 = normal; >1 = re-entered after the park) */
    uint32_t park_reason; /*  7 FPV_PARK_* */
    uint32_t park_beat;   /*  8 beat at the park */
    uint32_t mbox_status; /*  9 VCPU_MBOX_STATUS seen at the park (bit 2 = IN0 valid, bit 3 = IN1 valid) */
    uint32_t in0_msb;     /* 10 the parking word on mailbox 0 (if bit 2) */
    uint32_t in0_lsb;     /* 11 */
    uint32_t in1_msb;     /* 12 the parking word on mailbox 1 (if bit 3) */
    uint32_t in1_lsb;     /* 13 */
    uint32_t spm_msb;     /* 14 the boot-handshake word received (0x70 << 24 | spm bytes) */
    uint32_t spm_lsb;     /* 15 its LSB (SPM buffer address) */
    uint32_t park_req;    /* 16 host: write FPV_PARK_REQ to park the core without a mailbox word */
    uint32_t spare;       /* 17 */
} fpv_probe_t;

extern volatile fpv_probe_t fpv_probe;

#endif
