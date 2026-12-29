#!/usr/bin/env python3
# SPDX-License-Identifier: MPL-2.0
"""fpv-img host tool: the board side of the fpvrxd VSPA image (vspa/board, image/include/fpv_img.h, common/fpv_rec.h).

  fpv_img.py addr    <eld>                          (anywhere) symbol addresses and host physical addresses
  fpv_img.py prep    <eld> [--card F.cs16] [--slots N]   (board, root) fill the iqflood TX loop with a 23.04 MS/s cs16
                                                    card, clear the record ring, write rec_base/rec_slots/tx_base/tx_segs
  fpv_img.py start   <eld> [--tx] [--iqswap] [--txiqswap] [--pol pos|neg] [--no-gate]   (board) open the RX (+TX) phy-timer gates, write ctrl
  fpv_img.py show    <eld> [--n 2] [--dt 1]         (board) image block + probe block + ring head + VSPA STATUS
  fpv_img.py records <eld> --out F [--seconds S]    (board) follow the ring, write complete records to F
                                                    (input of `fpvrxd --records F`)
  fpv_img.py records <eld> --out F --snapshot       (board, after stop) the last <slots> records, oldest first
  fpv_img.py stop    <eld>                          (board) ctrl = 0 (RX, TX and records off; the image stays up), gates restored
  fpv_img.py park    <eld>                          (board) ctrl = 0, the probe's park_req, gates restored; prints PARKED
  fpv_img.py verify  <eld>                          (board) DMEM load-time tables vs the eld + probe magic (prep runs it)
  fpv_img.py park    <eld> --force                  (board) park even with a bad probe magic if the image magic is OK
  fpv_img.py run     <eld> --out F --seconds S [start options] [--gates-low]
                     (board) start, live records for S s with a 1/s status from the ring head (host memory only,
                     no PCIe read of the VSPA while it runs), stop, one show, park
  fpv_img.py gate [rx0..rx3|tx] [on|off|0xVAL]       (board) phy-timer gates: read all, or force one (BAR0-checked)
  fpv_img.py regs [--n N --dt S]                     (board) read-only VSPA IP register snapshot (DMA, AXIQ, ccnt)

Memory used (host physical; the LA9310 sees the iqflood carveout at 0xC0000000, OUTBOUND_2, proven for VSPA DMA on a board):
    iqflood + 0x4000000  record ring: fpv_ring_head (64 B) + slots at +4096: format 1 (TX test build) 1536 B each,
                         default 4096 slots = 6 MB = 262 ms of lines; format 2 (stage 6, the RX-only build) 2752 B each,
                         default 2048 slots = 5.6 MB = 140 ms. The format comes from the image's version word (bits 8..11)
                         at prep, and from the ring head (version, slot_bytes) when reading records
    iqflood + 0x4800000  TX loop: cs16 (int16 I, int16 Q, little endian, two's complement) at 23.04 MS/s,
                         a whole number of 256-sample fetches (the image wraps at tx_segs * 256)
Both are clear of the stock stream rings (+0x100000 ADC, +0x1100000 DAC) and of rfnm_qec's staging (+0x3000000).

Writes over BAR2 (VCPU DMEM, host 0x1f400000 + byte address) go only to the fpv_img config words (rec_base, rec_slots,
tx_base, tx_segs, rx_index, ctrl) and to the probe's park_req; VSPA registers are only read. Over BAR0 only the phy-timer
gate comparators are written (`gate`, and start/stop/park: saved levels in /run/fpv_img_gates.json), after the BAR0
and VSPA HWVERSION check.
"""
import argparse
import collections
import json
import mmap
import os
import struct
import sys
import time

DMEM_HOST = 0x1F400000
VSPA_REGS = 0x19000000
REG_STATUS, REG_SWVERSION = 0x10, 0x04
FLOOD_HOST, FLOOD_EP = 0x96400000, 0xC0000000
OFF_REC, OFF_TX, MAX_TX = 0x4000000, 0x4800000, 0x2000000
SLOT_OFF = 4096
SLOT_BYTES = {1: 1536, 2: 2752}      # fpv_rec.h FPV_REC_BYTES (format 1), FPV_REC2_SLOT (format 2)


def img_fmt(version):
    """record format of an image's version word (fpv_img.h: bits 8..11; images before stage 6 have 0 there = 1)"""
    return (version >> 8) & 0xF or 1
TX_BB = 256                          # 23.04 MS/s samples per fetch

IMG_MAGIC, RING_MAGIC, PROBE_MAGIC, PARK_REQ = 0x474D5046, 0x52565046, 0x50565046, 0x4B524150
IMG = (["magic", "version", "state", "ctrl", "rx_index", "rec_base", "rec_slots", "tx_base", "tx_segs", "pol_cfg_used",
        "ccnt_ok", "dbg_fetch_lat_max", "dbg_fetch_lat_last", "dbg_dac_iv_max", "dbg_tx_sr", "dbg_rx_sr"] +
       ["starts", "loops", "rx_posted", "rx_landed", "rx_done", "rx_ovr", "rx_ovr_first", "dma_xfr_err", "dma_cfg_err",
        "arm_spins", "lines", "records", "rec_lost", "tx_fetched", "tx_played", "tx_done", "tx_under", "tx_late",
        "backlog_max", "cyc_pass_max", "cyc_line_max", "cyc_line_last", "cyc_busy_lo", "cyc_lines", "cyc_rx", "cyc_tx"]
       + ["dbg_fetch_wait", "dbg_slot_wait", "dbg_dma_fifo", "dbg_rx_fifo", "dbg_ccnt_msb", "sync_state"]
       + ["hist_pass%d" % i for i in range(16)] + ["hist_line%d" % i for i in range(16)]
       + ["line_max_segs", "line_max_passes", "line_max_rx", "line_max_pass"])
PROBE = ["magic", "version", "state", "beat", "loops", "ccnt_lo", "entries", "park_reason", "park_beat", "mbox_status",
         "in0_msb", "in0_lsb", "in1_msb", "in1_lsb", "spm_msb", "spm_lsb", "park_req", "spare"]
HEAD = ["magic", "version", "slot_bytes", "slots", "prod", "lost", "rx_ovr", "tx_under", "lines", "cyc_line_max",
        "sync_state", "reacqs", "relocks", "acq_capped", "slice_capped", "rx_done"]


def sync_str(v):
    """fpv_ring_head.sync_state / fpv_img.sync_state (low 16 bits)"""
    pol = {0: "acq", 1: "+", 3: "-"}.get(v & 3, "?")
    if v & 3 == 0:
        return "ACQ phase %d" % ((v >> 2) & 1)
    return "pol %s %s%s%s" % (pol, "track" if v & 8 else "no-track", " line-lock" if v & 16 else "",
                              " field-lock" if v & 32 else "")
CTRL = {"run": 1, "iqswap": 2, "tx": 4, "txiqswap": 8, "pos": 0x10, "neg": 0x20}
IMG_STATES = {0: "IDLE", 1: "RUNNING", 2: "ARM_FAILED"}
PROBE_STATES = {0: "LOADED", 1: "BOOTWAIT", 2: "RUNNING", 3: "PARKED"}
LINE_CYC = 47186                     # 64 us at 737.28 MHz

# phy timer (LA9310 CCSR + 0x1020000; CCSR = PCIe BAR0 of the LA9310, 0x18000000 on the RFNM Blue - la9310_modem_info prints
# no CCSR on the stock stack, and a guessed base hard-hangs the SoC). Comparator n control/status at
# +0x04 + 8 n (rfnm-la9310-freertos phytimer.h struct xPhyTimerRegs). Bit 31 of the readback = output level HIGH.
# Gates (rfnm_rx_gate_comp in rfic_cmd.c): AXIQ RX for rx_index i is gated by comparator {2, 4, 1, 3}[i]
# (CHn_RX_ALLOWED), the DAC by comparator 11 (CH5_TX_ALLOWED). Force high = 0xa, force low = 0x5.
LA_PCI = "/sys/bus/pci/devices/0000:01:00.0"
CCSR_EXPECT, VSPA_HWVER = 0x18000000, 0x02011500
PT_OFF = 0x1020000
RX_GATE_COMP = [2, 4, 1, 3]
TX_GATE_COMP = 11


def syms(path, names=("_fpv_img", "_fpv_probe")):
    d = open(path, "rb").read()
    shoff, = struct.unpack_from("<I", d, 32)
    shentsize, shnum, shstrndx = struct.unpack_from("<HHH", d, 46)
    secs = [struct.unpack_from("<10I", d, shoff + i * shentsize) for i in range(shnum)]
    stro = secs[shstrndx][4]

    def nm(o, base):
        return d[base + o:d.index(b"\0", base + o)].decode()

    symtab = next(s for s in secs if nm(s[0], stro) == ".symtab")
    strtab = next(s for s in secs if nm(s[0], stro) == ".strtab")
    out = {}
    for i in range(symtab[5] // 16):
        no, val, _sz, _info, _oth, _shn = struct.unpack_from("<3I2BH", d, symtab[4] + i * 16)
        n = nm(no, strtab[4])
        if n in names:
            out[n] = val
    miss = [n for n in names if n not in out]
    if miss:
        sys.exit("%s: no %s symbol - not an fpv-img image" % (path, ", ".join(miss)))
    return out


class Mem:
    def __init__(self, base, size):
        page = base & ~0xFFF
        self.off = base - page
        self.fd = os.open("/dev/mem", os.O_RDWR | os.O_SYNC)
        self.m = mmap.mmap(self.fd, self.off + size, mmap.MAP_SHARED, mmap.PROT_READ | mmap.PROT_WRITE, offset=page)

    def r32(self, o):
        return struct.unpack("<I", self.m[self.off + o:self.off + o + 4])[0]

    def w32(self, o, v):
        self.m[self.off + o:self.off + o + 4] = struct.pack("<I", v & 0xFFFFFFFF)

    def words(self, o, n):
        # word by word: a wide memcpy over the PCIe BAR (device memory) raises SIGBUS
        return [self.r32(o + 4 * i) for i in range(n)]

    def read(self, o, n):
        return self.m[self.off + o:self.off + o + n]

    def write(self, o, b):
        self.m[self.off + o:self.off + o + len(b)] = b


class Dev:
    def __init__(self, eld):
        s = syms(eld)
        self.a_img, self.a_probe = s["_fpv_img"], s["_fpv_probe"]
        self.img = Mem(DMEM_HOST + self.a_img, 4 * len(IMG))
        self.probe = Mem(DMEM_HOST + self.a_probe, 4 * len(PROBE))
        self.regs = Mem(VSPA_REGS, 0x100)
        self._flood = None

    def check(self):
        pm, im = self.probe.r32(0), self.img.r32(0)
        if pm != PROBE_MAGIC or im != IMG_MAGIC:
            sys.exit("the running image is not this fpv-img (probe magic %08x, image magic %08x at DMEM %#x/%#x): "
                     "refusing to write" % (pm, im, self.a_probe, self.a_img))

    def get(self, n):
        return self.img.r32(4 * IMG.index(n))

    def set(self, n, v):
        self.img.w32(4 * IMG.index(n), v)

    def flood(self):
        if self._flood is None:
            self._flood = Mem(FLOOD_HOST + OFF_REC, OFF_TX - OFF_REC + MAX_TX)
        return self._flood


def show(a, d=None):
    d = d or Dev(a.eld)
    prev = None
    for k in range(a.n):
        w = collections.defaultdict(int, zip(IMG, d.img.words(0, len(IMG))))   # a missing field reads 0
        p = collections.defaultdict(int, zip(PROBE, d.probe.words(0, len(PROBE))))
        st, sw = d.regs.r32(REG_STATUS), d.regs.r32(REG_SWVERSION)
        print("t=%d  VSPA STATUS %08x (busy %d)  SWVERSION %08x" % (k, st, (st >> 8) & 1, sw))
        print("  probe: magic %s state %s entries %u loops %u beat %u park_reason %u park_req %08x" % (
            "OK" if p["magic"] == PROBE_MAGIC else "%08x BAD" % p["magic"], PROBE_STATES.get(p["state"], p["state"]),
            p["entries"], p["loops"], p["beat"], p["park_reason"], p["park_req"]))
        print("  image: magic %s v%u@%u MSps record format %u state %s ctrl %x rx_index %u ccnt_ok %u starts %u loops %u" % (
            "OK" if w["magic"] == IMG_MAGIC else "%08x BAD" % w["magic"], w["version"] & 0xFF, w["version"] >> 16,
            img_fmt(w["version"]),
            IMG_STATES.get(w["state"], w["state"]), w["ctrl"], w["rx_index"], w["ccnt_ok"], w["starts"], w["loops"]))
        print("  rx: posted %u landed %u done %u ovr %u (first at seg %u) xfr_err %u cfg_err %u arm_spins %u backlog_max %u" % (
            w["rx_posted"], w["rx_landed"], w["rx_done"], w["rx_ovr"], w["rx_ovr_first"], w["dma_xfr_err"],
            w["dma_cfg_err"], w["arm_spins"], w["backlog_max"]))
        print("  sync: lines %u pol_cfg %d | %s, reacqs %u (every 8192 segs) | records %u lost %u | ring %#x x %u" % (
            w["lines"], struct.unpack("<i", struct.pack("<I", w["pol_cfg_used"]))[0], sync_str(w["sync_state"] & 0xFFFF),
            w["sync_state"] >> 16,
            w["records"], w["rec_lost"], w["rec_base"], w["rec_slots"]))
        print("  tx: base %#x segs %u fetched %u played %u done %u under %u late %u" % (
            w["tx_base"], w["tx_segs"], w["tx_fetched"], w["tx_played"], w["tx_done"], w["tx_under"], w["tx_late"]))
        print("  diag: ccnt_msb %08x fetch_lat max %u last %u (cycles; 8192 = one DAC command) dac_iv_max %u "
              "fetch_wait %u slot_wait %u tx_sr %05x dma_fifo %08x | rx_sr %08x rx_fifo %08x" % (
                  w["dbg_ccnt_msb"], w["dbg_fetch_lat_max"], w["dbg_fetch_lat_last"], w["dbg_dac_iv_max"],
                  w["dbg_fetch_wait"], w["dbg_slot_wait"], w["dbg_tx_sr"], w["dbg_dma_fifo"], w["dbg_rx_sr"],
                  w["dbg_rx_fifo"]))
        print("  cycles: line max %u (%.1f %%) last %u (%.1f %%) over %u lines, pass max %u" % (
            w["cyc_line_max"], 100.0 * w["cyc_line_max"] / LINE_CYC, w["cyc_line_last"],
            100.0 * w["cyc_line_last"] / LINE_CYC, w["cyc_lines"], w["cyc_pass_max"]))
        if any(w["hist_line%d" % i] for i in range(16)):
            print("  max line: %u segs (11.5 nominal at 92 MSps) in %u passes, %u cycles in segment processing, longest pass %u" % (
                w["line_max_segs"], w["line_max_passes"], w["line_max_rx"], w["line_max_pass"]))
            print("  hist pass (1024-cycle bins): " + " ".join("%u" % w["hist_pass%d" % i] for i in range(16)))
            print("  hist line (4096-cycle bins, budget = 11.5): " + " ".join("%u" % w["hist_line%d" % i] for i in range(16)))
        if w["rec_base"]:
            h = collections.defaultdict(int, zip(HEAD, d.flood().words(0, len(HEAD))))
            print("  ring head: magic %s v%u slot %u B slots %u prod %u lost %u rx_ovr %u tx_under %u lines %u cyc_line_max %u | %s "
                  "reacqs %u relocks %u acq_capped %u slice_capped %u rx_done %u" % (
                      "OK" if h["magic"] == RING_MAGIC else "%08x" % h["magic"], h["version"], h["slot_bytes"],
                      h["slots"], h["prod"], h["lost"],
                      h["rx_ovr"], h["tx_under"], h["lines"], h["cyc_line_max"], sync_str(h["sync_state"]), h["reacqs"],
                      h["relocks"], h["acq_capped"], h["slice_capped"], h["rx_done"]))
        if prev is not None:
            dt = time.monotonic() - prev[1]
            dl = (w["lines"] - prev[0]["lines"]) & 0xFFFFFFFF
            dr = (w["records"] - prev[0]["records"]) & 0xFFFFFFFF
            dx = (w["rx_done"] - prev[0]["rx_done"]) & 0xFFFFFFFF
            dp = (w["tx_played"] - prev[0]["tx_played"]) & 0xFFFFFFFF
            print("  -> per s: lines %.0f (PAL 15625)  records %.0f  RX segs %.0f (x512 = %.2f MSps)  DAC cmds %.0f "
                  "(x1024 = %.2f MSps)" % (dl / dt, dr / dt, dx / dt, dx * 512 / dt / 1e6, dp / dt, dp * 1024 / dt / 1e6))
        prev = (w, time.monotonic())
        if k + 1 < a.n:
            time.sleep(a.dt)


def eld_rom(path):
    """the load-time DMEM bytes of the eld's .vdram segment below _fpv_probe (the vendor and kernel tables: decimator,
    DC, video filter, atan coefficients), as little-endian words = the host view over BAR2"""
    d = open(path, "rb").read()
    shoff, = struct.unpack_from("<I", d, 32)
    shentsize, shnum, shstrndx = struct.unpack_from("<HHH", d, 46)
    sec = [struct.unpack_from("<IIIIIIIIII", d, shoff + i * shentsize) for i in range(shnum)]
    strs = sec[shstrndx][4]
    for sh in sec:
        name = d[strs + sh[0]:d.index(b"\0", strs + sh[0])].decode()
        if name == ".vdram":
            addr, off, size = sh[3], sh[4], sh[5]
            end = min(size, syms(path)["_fpv_probe"] - addr)
            return addr, list(struct.unpack_from("<%dI" % (end // 4), d, off))
    sys.exit("%s: no .vdram section" % path)


def verify(a, d=None, quiet=False):
    """compare the live DMEM tables with the eld (a swap over a busy core can leave the old kernel's
    stores in our load-time data). Read-only; meant for an idle image (before start)."""
    d = d or Dev(a.eld)
    addr, want = eld_rom(a.eld)
    live = Mem(DMEM_HOST + addr, 4 * len(want)).words(0, len(want))
    bad = [(4 * i, w, l) for i, (w, l) in enumerate(zip(want, live)) if w != l]
    pm = d.probe.r32(0)
    print("verify: DMEM %#x..%#x (%u words, load-time tables) %s; probe magic %08x %s" % (
        addr, addr + 4 * len(want), len(want), "MATCH" if not bad else "%u WORDS DIFFER" % len(bad), pm,
        "OK" if pm == PROBE_MAGIC else "BAD"))
    for o, w, l in bad[:8]:
        print("  DMEM %#06x: eld %08x live %08x" % (addr + o, w, l))
    return not bad and pm == PROBE_MAGIC


def ccsr():
    try:
        base = int(open(LA_PCI + "/resource").readline().split()[0], 16)
    except (OSError, ValueError, IndexError):
        sys.exit("cannot read %s/resource (LA9310 BAR0)" % LA_PCI)
    if base != CCSR_EXPECT:
        sys.exit("LA9310 BAR0 is %#x, not %#x: refusing to touch the phy timer" % (base, CCSR_EXPECT))
    hv = Mem(base + 0x1000000, 4).r32(0)               # VSPA HWVERSION, a harmless read inside the same BAR
    if hv != VSPA_HWVER:
        sys.exit("VSPA HWVERSION at %#x reads %08x, not %08x: refusing" % (base + 0x1000000, hv, VSPA_HWVER))
    return base


GATE_SAVE = "/run/fpv_img_gates.json"     # gate levels found before the first `start` (restored by stop / park)


def gate_mem():
    return Mem(ccsr() + PT_OFF, 0x100)


def gates_open(want):
    """force the comparators in `want` high (0xa); the level each had before the FIRST open is kept in GATE_SAVE"""
    pt = gate_mem()
    saved = {}
    if os.path.exists(GATE_SAVE):
        saved = {int(k): v for k, v in json.load(open(GATE_SAVE)).items()}
    for c in want:
        v = pt.r32(4 + 8 * c)
        if c not in saved:
            saved[c] = v
        if not v >> 31:
            pt.w32(4 + 8 * c, 0xA)
        print("gate comparator %2u: %08x -> %08x (saved %08x)" % (c, v, pt.r32(4 + 8 * c), saved[c]))
    json.dump({str(k): v for k, v in saved.items()}, open(GATE_SAVE, "w"))


def gates_restore(low=False):
    """put every comparator opened by gates_open back to the output level it had before the first start (forced:
    0xa high, 0x5 low), or low with low=True. After the RX-only session the M4 had already armed
    comparator 1 (fires high at its t0) and holds comparator 11 open (rfic_cmd.c HOLDOPEN) - so "restored" there is
    HIGH, as found; `park --gates-low` closes them instead."""
    if not os.path.exists(GATE_SAVE):
        print("gates: nothing saved (%s): not touched" % GATE_SAVE)
        return
    pt = gate_mem()
    for k, v in sorted(json.load(open(GATE_SAVE)).items()):
        c = int(k)
        hi = bool(v >> 31) and not low
        pt.w32(4 + 8 * c, 0xA if hi else 0x5)
        print("gate comparator %2u: found %08x at start -> %s: %08x" % (
            c, v, "HIGH (as found)" if hi else ("low (--gates-low)" if low else "low (as found)"), pt.r32(4 + 8 * c)))
    os.remove(GATE_SAVE)


def gate(a):
    pt = gate_mem()
    comps = {"rx%d" % i: c for i, c in enumerate(RX_GATE_COMP)}
    comps["tx"] = TX_GATE_COMP
    if a.which and a.which not in comps:
        sys.exit("gate: rx0..rx3 or tx")
    if a.which and a.val is not None:
        v = {"on": 0xA, "off": 0x5}.get(a.val)
        v = int(a.val, 0) if v is None else v
        before = pt.r32(4 + 8 * comps[a.which])
        pt.w32(4 + 8 * comps[a.which], v)
        print("%s (comparator %u, %#x): %08x -> wrote %#x" % (a.which, comps[a.which], CCSR_EXPECT + PT_OFF + 4 + 8 * comps[a.which],
                                                            before, v))
    for n, c in sorted(comps.items(), key=lambda x: x[1]):
        v = pt.r32(4 + 8 * c)
        print("  %-4s comparator %2u @%#x: %08x  output %s" % (n, c, CCSR_EXPECT + PT_OFF + 4 + 8 * c, v,
                                                              "HIGH" if v >> 31 else "low"))
    print("  phy timer ctrl %08x" % pt.r32(0))


def regs(a):
    """read-only snapshot of the VSPA IP registers the image depends on (host 0x19000000 + byte offset)"""
    r = Mem(VSPA_REGS, 0x600)
    names = [(0x10, "STATUS"), (0x98, "CYC_CNTR_MSB"), (0x9C, "CYC_CNTR_LSB"), (0x98, "CYC_CNTR_MSB"),
             (0x9C, "CYC_CNTR_LSB"), (0xC0, "DMA_STAT_ABORT"), (0xC8, "DMA_COMP_STAT"), (0xCC, "DMA_XFRERR_STAT"),
             (0xD0, "DMA_CFGERR_STAT"), (0xD4, "DMA_XRUN_STAT"), (0xD8, "DMA_GO_STAT"), (0xDC, "DMA_FIFO_STAT"),
             (0x500, "AXIQ_SR0 (RX0 b0-3, RX1 b4-7, RX2 b8-11, RX3 b12-15)"), (0x504, "AXIQ_SR1 (TX0 b16-19)"),
             (0x590, "AXIQ_CR0 (RX0 b0-4, RX1 b8-12, ...)"), (0x594, "AXIQ_CR1"), (0x598, "AXIQ_CR2"),
             (0x59C, "AXIQ_CR3 (TX0 b0-4)")]
    for k in range(a.n):
        print("t=%d" % k)
        for off, n in names:
            print("  %#010x %-52s %08x" % (VSPA_REGS + off, n, r.r32(off)))
        if k + 1 < a.n:
            time.sleep(a.dt)


def prep(a):
    d = Dev(a.eld)
    if not verify(a, d) and not a.force:
        sys.exit("prep: the loaded image differs from %s (swap over a busy core?): swap_back and swap_in again, "
                 "or --force" % a.eld)
    d.check()
    if d.get("ctrl") or d.get("state"):
        sys.exit("image running (ctrl %x state %u): stop first" % (d.get("ctrl"), d.get("state")))
    fmt = img_fmt(d.get("version"))
    if fmt not in SLOT_BYTES:
        sys.exit("image version %08x: unknown record format %u" % (d.get("version"), fmt))
    REC_BYTES = SLOT_BYTES[fmt]
    smax = (OFF_TX - OFF_REC - SLOT_OFF) // REC_BYTES
    if a.slots is None:                                # the largest power of two below the TX loop
        a.slots = 1 << (smax.bit_length() - 1)
    if a.slots & (a.slots - 1) or not 16 <= a.slots <= smax:
        sys.exit("--slots must be a power of two, 16..%u (format %u: %u-B slots)" % (smax, fmt, REC_BYTES))
    f = d.flood()
    f.write(0, b"\0" * SLOT_OFF)                       # head: the image writes it at the stream start
    for q in range(a.slots):                           # seq poison: a slot never written is recognisable
        f.w32(SLOT_OFF + q * REC_BYTES, 0xFFFFFFFF)
    segs = 0
    if a.card:
        raw = open(a.card, "rb").read()
        n = min(len(raw) // 4, MAX_TX // 4) // TX_BB * TX_BB
        if n == 0:
            sys.exit("%s: shorter than one 256-sample fetch" % a.card)
        f.write(OFF_TX - OFF_REC, raw[:4 * n])
        segs = n // TX_BB
        back = f.read(OFF_TX - OFF_REC, 4 * n)
        if back != raw[:4 * n]:
            sys.exit("TX loop read-back mismatch")
        print("TX loop: %u samples (%.2f ms at 23.04 MS/s) = %u fetches, host %#x, LA9310 %#x" % (
            n, n / 23.04e3, segs, FLOOD_HOST + OFF_TX, FLOOD_EP + OFF_TX))
    d.set("rec_base", FLOOD_EP + OFF_REC)
    d.set("rec_slots", a.slots)
    d.set("tx_base", FLOOD_EP + OFF_TX if segs else 0)
    d.set("tx_segs", segs)
    d.set("rx_index", a.rx_index)
    print("ring: record format %u, %u slots x %u B, host %#x, LA9310 %#x" % (fmt, a.slots, REC_BYTES, FLOOD_HOST + OFF_REC,
                                                                             FLOOD_EP + OFF_REC))


def start(a):
    d = Dev(a.eld)
    d.check()
    if a.tx and not d.get("tx_segs"):
        sys.exit("--tx without a TX loop (prep --card first)")
    if not d.get("rec_slots"):
        sys.exit("no record ring (prep first)")
    ctrl = CTRL["run"] | (CTRL["tx"] if a.tx else 0) | (CTRL["iqswap"] if a.iqswap else 0) | \
        (CTRL["txiqswap"] if a.txiqswap else 0) | (CTRL[a.pol] if a.pol else 0)
    if d.get("ctrl") and (d.get("ctrl") & ~CTRL["tx"]) != (ctrl & ~CTRL["tx"]):
        d.set("ctrl", 0)                               # a changed RX setting needs a restart of the stream
        time.sleep(0.05)
    if not a.no_gate:
        # Gates BEFORE the run bit: without a session nobody else opens them (rx2 = comparator 1 read
        # low in every state, nothing landed until it was forced high). The DAC FIFO latch arms only on an enable edge
        # with TX_ALLOWED already high, and toggling the gate under an enabled FIFO stalls it, so comparator 11 must be high before the image enables TX0.
        want = [RX_GATE_COMP[d.get("rx_index") & 3]] + ([TX_GATE_COMP] if a.tx else [])
        gates_open(want)
    d.set("ctrl", ctrl)
    if getattr(a, "quiet", False):
        return
    time.sleep(0.3)
    a.n = 1
    show(a, d)


def run(a):
    """start -> live records for --seconds (host memory only: no read of the VSPA over PCIe while it runs; it
    degraded at the 2nd/3rd `show` poll) -> stop -> one show -> park."""
    if not a.out:
        sys.exit("run needs --out")
    a.quiet = True
    try:
        start(a)
        time.sleep(0.05)
        records(a, check=False)
        a.n = 1
        try:
            stop(a)
        except Exception as e:                         # a show() problem must not leave the core running
            print("run: stop/show failed (%r): parking anyway" % (e,))
    finally:
        park(a)                                        # always: a running core cannot be swapped back


def stop(a):
    d = Dev(a.eld)
    d.check()
    d.set("ctrl", 0)
    time.sleep(0.05)
    gates_restore(a.gates_low)                         # after the image disabled its FIFOs
    a.n = 1
    show(a, d)


def park(a):
    d = Dev(a.eld)
    if d.probe.r32(0) != PROBE_MAGIC:
        if not (getattr(a, "force", False) and d.img.r32(0) == IMG_MAGIC):
            sys.exit("probe magic %08x: not this image - refusing to write (--force parks anyway if the image magic "
                     "at %#x is OK)" % (d.probe.r32(0), d.a_img))
        print("park --force: probe magic %08x is bad but the image magic is OK: writing park_req at the eld's "
              "_fpv_probe %#x + %u" % (d.probe.r32(0), d.a_probe, 4 * PROBE.index("park_req")))
    if d.img.r32(0) == IMG_MAGIC:
        d.set("ctrl", 0)
        time.sleep(0.05)
    d.probe.w32(4 * PROBE.index("park_req"), PARK_REQ)  # the probe main calls fpv_img_stop() and parks
    time.sleep(0.05)
    try:
        gates_restore(a.gates_low)
        a.n = 1
        show(a, d)
    except Exception as e:                             # the PARKED verdict below must always print
        print("park: gates/show failed (%r)" % (e,))
    p = d.probe.r32(4 * PROBE.index("state"))
    st = d.regs.r32(REG_STATUS)
    print("PARKED" if p == 3 and not (st >> 8) & 1 else "NOT PARKED (state %u, STATUS %08x)" % (p, st))


def records(a, check=True):
    """Records are placed by seq (slot = seq % slots); prod counts records that LANDED (the image publishes the head
    only after the slot write completed). seq also counts records the image dropped (rec_lost), so the host walks seq
    and uses prod only as the number of landed records it has not looked at yet."""
    d = Dev(a.eld)
    if check:
        d.check()
    f = d.flood()
    h = dict(zip(HEAD, f.words(0, len(HEAD))))
    if h["magic"] != RING_MAGIC:
        sys.exit("ring head magic %08x: the stream has not started (start first)" % h["magic"])
    slots = h["slots"]
    REC_BYTES = h["slot_bytes"]
    if (h["version"], REC_BYTES) not in ((1, SLOT_BYTES[1]), (2, SLOT_BYTES[2])):
        sys.exit("ring head version %u slot_bytes %u: unknown ring format" % (h["version"], REC_BYTES))

    def seq_at(q):
        return struct.unpack_from("<I", f.read(SLOT_OFF + (q % slots) * REC_BYTES, 4), 0)[0]

    if a.snapshot:                                     # stopped stream: the whole ring, oldest first
        recs = sorted((sq, q) for sq, q in ((seq_at(q), q) for q in range(slots))
                      if sq != 0xFFFFFFFF and sq % slots == q)
        with open(a.out, "ab" if a.append else "wb") as out:
            for _seq, q in recs:
                out.write(bytes(f.read(SLOT_OFF + q * REC_BYTES, REC_BYTES)))
        print("records: snapshot of %u format-%u records (seq %u..%u) written to %s (fpvrxd --records %s)" % (
            len(recs), h["version"], recs[0][0] if recs else 0, recs[-1][0] if recs else 0, a.out, a.out))
        return
    if h["prod"] < slots and not a.from_now:
        nseq, seen = 0, 0                              # seq restarts at 0 with every stream start
    else:                                              # joining late: start behind the newest record in the ring
        nseq = max(seq_at(q) for q in range(slots)) + 1
        seen = h["prod"]
    out = open(a.out, "ab" if a.append else "wb")
    got = lapped = dropped = 0
    t_end = time.monotonic() + a.seconds
    t_stat = time.monotonic() + 1.0
    while time.monotonic() < t_end:
        if time.monotonic() >= t_stat:                 # ring head = host memory, no PCIe read of the VSPA
            t_stat += 1.0
            hh = dict(zip(HEAD, f.words(0, len(HEAD))))
            print("  ring: rx_done %u prod %u lost %u rx_ovr %u tx_under %u lines %u cyc_line_max %.1f %% | %s reacqs %u "
                  "relocks %u acq_capped %u slice_capped %u | written %u" % (
                      hh["rx_done"], hh["prod"], hh["lost"], hh["rx_ovr"], hh["tx_under"], hh["lines"],
                      100.0 * hh["cyc_line_max"] / LINE_CYC, sync_str(hh["sync_state"]), hh["reacqs"], hh["relocks"],
                      hh["acq_capped"], hh["slice_capped"], got), flush=True)
        prod = f.r32(4 * HEAD.index("prod"))
        if prod == seen:
            time.sleep(0.002)
            continue
        if prod - seen >= slots:                       # the producer lapped the reader: resynchronise
            lapped += prod - seen
            nseq = max(seq_at(q) for q in range(slots)) + 1
            seen = prod
            continue
        guard = 4 * slots
        while seen != prod and guard:
            guard -= 1
            r = bytes(f.read(SLOT_OFF + (nseq % slots) * REC_BYTES, REC_BYTES))
            seq, = struct.unpack_from("<I", r, 0)
            dlt = (seq - nseq) & 0xFFFFFFFF
            if dlt == 0:
                out.write(r)
                got += 1
                seen += 1
            elif dlt >= 0x80000000:                    # older: the image dropped this seq (landed ones come later)
                dropped += 1
            else:                                      # newer: overwritten under us
                lapped += 1
                seen += 1
            nseq = (nseq + 1) & 0xFFFFFFFF
    out.close()
    h = dict(zip(HEAD, f.words(0, len(HEAD))))
    print("records: %u format-%u records written to %s (fpvrxd --records %s); %u lapped (host too slow), %u seq gaps (image rec_lost); "
          "ring prod %u lost %u rx_ovr %u tx_under %u lines %u cyc_line_max %u (%.1f %%)" % (
              got, h["version"], a.out, a.out, lapped, dropped, h["prod"], h["lost"], h["rx_ovr"], h["tx_under"], h["lines"],
              h["cyc_line_max"], 100.0 * h["cyc_line_max"] / LINE_CYC))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=["addr", "prep", "start", "show", "records", "stop", "park", "gate", "regs", "run", "verify"])
    ap.add_argument("eld", nargs="?")
    ap.add_argument("which", nargs="?", help="gate: rx0..rx3 | tx")
    ap.add_argument("val", nargs="?", help="gate: on | off | <hex value> (omit to only read)")
    ap.add_argument("--card", help="prep: cs16 TX loop at 23.04 MS/s (e.g. fpvrxd --gen F --seconds 0.08 --fs 23.04e6)")
    ap.add_argument("--slots", type=int, default=None, help="prep: ring slots, a power of two (default: the most that fit "
                    "below the TX loop: 4096 for format 1, 2048 for format 2)")
    ap.add_argument("--rx-index", type=int, default=2, help="AXIQ RX index (2 = card 1)")
    ap.add_argument("--tx", action="store_true")
    ap.add_argument("--iqswap", action="store_true")
    ap.add_argument("--txiqswap", action="store_true")
    ap.add_argument("--pol", choices=["pos", "neg"])
    ap.add_argument("--no-gate", action="store_true", help="start: leave the phy-timer gates alone")
    ap.add_argument("--force", action="store_true", help="park: even with a bad probe magic (image magic OK); "
                    "prep: even if verify fails")
    ap.add_argument("--quiet", action="store_true", help="start: no `show` afterwards (no PCIe read of the running VSPA)")
    ap.add_argument("--gates-low", action="store_true", help="stop/park/run: close the opened gates instead of restoring")
    ap.add_argument("--n", type=int, default=2)
    ap.add_argument("--dt", type=float, default=1.0)
    ap.add_argument("--out")
    ap.add_argument("--seconds", type=float, default=2.0)
    ap.add_argument("--append", action="store_true")
    ap.add_argument("--from-now", action="store_true", help="records: skip what is already in the ring")
    ap.add_argument("--snapshot", action="store_true", help="records: dump the ring as it is (after stop), oldest first")
    a = ap.parse_args()
    if a.cmd in ("gate", "regs"):
        if a.cmd == "gate" and a.eld and not a.eld.endswith(".eld"):   # `gate rx2 on` without an eld
            a.which, a.val, a.eld = a.eld, a.which, None
        return gate(a) if a.cmd == "gate" else regs(a)
    if not a.eld:
        ap.error("need <eld>")
    if a.cmd == "addr":
        s = syms(a.eld)
        for n, v in sorted(s.items()):
            print("%-11s DMEM byte %#06x -> host physical %#010x" % (n, v, DMEM_HOST + v))
        print("park_req   host physical %#010x" % (DMEM_HOST + s["_fpv_probe"] + 4 * PROBE.index("park_req")))
        print("ctrl       host physical %#010x" % (DMEM_HOST + s["_fpv_img"] + 4 * IMG.index("ctrl")))
        print("ring       host %#010x / LA9310 %#010x;  TX loop host %#010x / LA9310 %#010x" % (
            FLOOD_HOST + OFF_REC, FLOOD_EP + OFF_REC, FLOOD_HOST + OFF_TX, FLOOD_EP + OFF_TX))
    elif a.cmd == "records":
        if not a.out:
            ap.error("records needs --out")
        records(a)
    elif a.cmd == "run":
        run(a)
    else:
        {"prep": prep, "start": start, "show": show, "stop": stop, "park": park, "verify": verify}[a.cmd](a)


if __name__ == "__main__":
    main()
