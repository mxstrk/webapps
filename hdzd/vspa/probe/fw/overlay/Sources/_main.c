/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * main() of a VSPA image that is swapped in under the stock M4 through rfnm_vspa_kernel_swap().
 *
 * Built as an overlay on NXP's la931x_iqplayer project. Kept from that main:
 *   - the A011455 poke (without it DMA status polling wedges),
 *   - the boot handshake startup() checks: post 0xF1000000 (LSB 0 = legacy DMA
 *     channels), wait for the host's SPM word (0x70 << 24 | bytes), answer 0xF0700000,
 *   - entry(start) + done to park, as the iqplayer's DONE_SWRESET opcode does.
 * Everything else of the iqplayer is linked but never called: no AXIQ, no DMA, no
 * DDR access, no stream word handling, no DAC.
 *
 * After the handshake the core:
 *   - increments fpv_probe.beat every 2^FPV_BEAT_SHIFT cycles (cycle counter),
 *   - on ANY word on VCPU-IN mailbox 0 or 1: records it (msb, lsb, status), consumes
 *     it, sends NO reply, and parks (done state, STATUS busy = 0),
 *   - on fpv_probe.park_req == FPV_PARK_REQ (written by the host over BAR2): parks
 *     the same way, so the swap back can take the parked-core path without any
 *     mailbox word.
 * A GO after the park re-enters crt0 -> main(); main() sees state PARKED, counts the
 * entry and parks again without touching the mailboxes (no second Boot Complete).
 *
 */
#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>
#include <vspa/intrinsics.h>

#include "chip.h"
#include "vcpu.h"
#include "host.h"
#include "iohw.h"
#include "dmac.h"
#include "ccnt.h"
#include "fpv_probe.h"

#define HOST_VCPU_A011455 (0x024 >> 2)

extern void start(void);

/* Board images that reuse this main (vspa/board: the fpv image) build with -DFPV_PROBE_HOOKS and provide these three;
 * the probe image itself is built without them and is unchanged. */
#ifdef FPV_PROBE_HOOKS
void fpv_hook_init(void);   /* once, after the handshake */
void fpv_hook_poll(void);   /* every main-loop pass */
void fpv_hook_stop(void);   /* before the park: stop every DMA of the image */
#endif

/* crt0's _init_bss runs `set.loop (__bss_end - __bss_start)`: with an EMPTY .bss that count is 0 and the
 * hardware loop runs 65536 times, zero-filling far past the image (seen on the ISS: crt0 took ~65k cycles
 * longer). This word keeps .bss non-empty; it also counts main-loop passes since the last entry. */
volatile uint32_t fpv_bss_guard;

volatile fpv_probe_t fpv_probe = {
    .magic = FPV_PROBE_MAGIC,
    .version = FPV_PROBE_VERSION,
    .state = FPV_ST_LOADED,
};

/* cycle counter low word. Silicon: the MSB read latches the LSB, an LSB-only read is stale, and the vendor
 * ccnt_enable() only sets the enable bit without starting the count: ccnt_start_lo() loads and enables it. */
static uint32_t ccnt_lo(void)
{
    (void)iord(CYC_CNTR_MSB);
    return iord(CYC_CNTR_LSB);
}

static void ccnt_start_lo(void)
{
    iowr(CYC_CNTR_MSB, 0x80000000u);
    iowr(CYC_CNTR_LSB, 0u);
}

static void park(uint32_t reason)
{
#ifdef FPV_PROBE_HOOKS
    fpv_hook_stop();
#endif
    fpv_probe.park_reason = reason;
    fpv_probe.park_beat = fpv_probe.beat;
    fpv_probe.state = FPV_ST_PARKED;
    entry(start); /* a later GO restarts at crt0 -> main() -> re-park */
    host_clear();
    for (;;)
        __idle(); /* done: STATUS busy (bit 8) drops, what the registry's park wait polls */
}

static void handshake(void)
{
    uint32_t status;
    uint64_t msg;

    vcpu_swver(FPV_PROBE_SWVER);
    ccnt_start_lo();
    fpv_probe.state = FPV_ST_BOOTWAIT;
    host_mbox0_post(MAKEDWORD(0xF1000000, 0)); /* Boot Complete, LSB 0 = legacy DMA channels */
    do {
        status = (vspa_mbox0_is_valid() | vspa_mbox1_is_valid());
    } while (status == 0);
    if (status & 0x4) {
        msg = host_mbox0_read();
        fpv_probe.spm_msb = HIWORD(msg);
        fpv_probe.spm_lsb = LOWORD(msg);
        if ((HIWORD(msg) >> 24) == 0x70)
            host_mbox0_post(MAKEDWORD(0xF0700000, 0x0)); /* SPM ack */
    }
    if (status & 0x8) {
        msg = host_mbox1_read();
        if ((HIWORD(msg) >> 24) == 0x70)
            host_mbox1_post(MAKEDWORD(0xF0700000, 0x0));
    }
    dmac_reset();
    host_clear();
    host_mbox0_enable();
    host_mbox1_enable();
}

__attribute__((noreturn)) void main(void)
{
    uint32_t status, last, now;
    uint64_t msg;

    fpv_probe.entries++;
    if (fpv_probe.state == FPV_ST_PARKED) {
        /* re-entered by a GO after the park: stay parked, never re-handshake */
        host_clear();
        for (;;)
            __idle();
    }

    /* board run 8: right after a swap_in the magic read garbage (01501470) while the image magic was fine. The
     * registry had loaded us over a core that was still busy (pre-GO STATUS 00001101), so the old kernel's stores can
     * land in our load-time .data. Write the identity words at run time too; the host tool's `verify` compares the
     * load-time tables (.rom) with the eld before it starts anything. */
    fpv_probe.magic = FPV_PROBE_MAGIC;
    fpv_probe.version = FPV_PROBE_VERSION;
    fpv_probe.park_req = 0;

    iowr(HOST_VCPU_A011455, 0x10, 0x10);
    handshake();

#ifdef FPV_PROBE_HOOKS
    fpv_hook_init();
#endif
    fpv_probe.state = FPV_ST_RUNNING;
    last = ccnt_lo();
    while (1) {
        status = iord(VCPU_MBOX_STATUS) & 0xC;
        if (status) {
            fpv_probe.mbox_status = status;
            if (status & 0x4) {
                msg = host_mbox0_read(); /* consume, no reply */
                fpv_probe.in0_msb = HIWORD(msg);
                fpv_probe.in0_lsb = LOWORD(msg);
            }
            if (status & 0x8) {
                msg = host_mbox1_read();
                fpv_probe.in1_msb = HIWORD(msg);
                fpv_probe.in1_lsb = LOWORD(msg);
            }
            park((status & 0x4) ? FPV_PARK_MBOX0 : FPV_PARK_MBOX1);
        }
        if (fpv_probe.park_req == FPV_PARK_REQ)
            park(FPV_PARK_HOST);

#ifdef FPV_PROBE_HOOKS
        fpv_hook_poll();
#endif
        fpv_probe.loops++;
        fpv_bss_guard++;
        now = ccnt_lo();
        if ((uint32_t)(now - last) >= (1u << FPV_BEAT_SHIFT)) {
            last += 1u << FPV_BEAT_SHIFT;
            fpv_probe.ccnt_lo = now;
            fpv_probe.beat++;
        }
    }
}
