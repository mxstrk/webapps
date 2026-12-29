#!/usr/bin/env python3
# SPDX-License-Identifier: MPL-2.0
"""hdz-img host tool: the board side of the HDZ-B VSPA image (vspa/image/include/hdz_img.h, hdz_rec.h).

  hdz_img.py addr    <eld>                          (anywhere) symbol addresses and host physical addresses
  hdz_img.py mem     <eld>                          (anywhere) PRAM / VCPU DMEM / IPPU DMEM use of the linked image
  hdz_img.py verify  <eld>                          (board) DMEM load-time tables vs the eld + probe magic. MANDATORY
                                                    after every swap_in (prep runs it too)
  hdz_img.py prep    <eld> [--loop F.cs16] [--slots N] [--inject T_HI:T_LO:F:P0]   (loop: plan B 54 / C 27 MS/s)
                                                    (board, root) TX loop into the iqflood carveout, clear the record
                                                    ring, write rec_base/rec_slots/tx_base/tx_segs/rx_index (+ inj_*)
  hdz_img.py start   <eld> [--tx] [--iqswap] [--txiqswap] [--inject] [--no-gate]
                                                    (board) open the RX (+TX) phy-timer gates, then write ctrl
  hdz_img.py show    <eld> [--n 2] [--dt 1]         (board) image block + probe block + ring head + VSPA STATUS/ccnt
  hdz_img.py records <eld> --out F [--seconds S] [--stride 528|576]
                                                    (board) follow the ring, write complete records to F
                                                    (input of `hdz_rxrec --rec F [--stride 576]`)
  hdz_img.py records <eld> --out F --snapshot       (board, after stop) the last <slots> records, oldest first
  hdz_img.py stop    <eld>                          (board) ctrl = 0 (RX, TX, records off; image stays up), gates restored
  hdz_img.py park    <eld> [--force]                (board) ctrl = 0, the probe's park_req, gates restored; PARKED
  hdz_img.py run     <eld> --out F --seconds S [start options] [--gates-low]
                     (board) start, live records for S s with a 1/s status from the ring head (host memory only, no
                     PCIe read of the VSPA while it runs), stop, one show, park (always, in finally)
  hdz_img.py rawdump <eld> --out F.cs16 [--samples 118800 | --segs N]
                                                    (board, running, v2 image) RAWDUMP: the next N RX segments as cs16
                                                    54 MS/s -> F + F.json (n0 = absolute 54 MS/s index of sample 0,
                                                    rebases); exit 1 if dump_lost / unwritten segments
  hdz_img.py inject  <eld> --inject T_HI:T_LO:F:P0  (board, running, v2 image) runtime INJECT: inj_* then inj_req += 1,
                                                    wait for inj_ack; T_HI = absolute 27 MS/s index (rebases are
                                                    subtracted here), inject >= ~20 ms ahead
  hdz_img.py inject  <eld> --from-json F.acq.json [--taps]   the same from hdz_acqdump's JSON (+ its 32 taps)
  hdz_img.py hostacq <eld> --out F.cs16 [--lat 300] [--taps] [--samples N] [--acqdump PATH]
                                                    (board, running) rawdump -> hdz_acqdump --s0 n0 --lat -> inject
  hdz_img.py gate [rx0..rx3|tx] [on|off|0xVAL]       (board) phy-timer gates: read all, or force one (BAR0-checked)
  hdz_img.py regs [--n N --dt S]                     (board) read-only VSPA IP register snapshot (DMA, AXIQ, ccnt)

Memory used (host physical; the LA9310 sees the iqflood carveout, host 0x96400000, 112 MB, at 0xC0000000 through
OUTBOUND_2, proven for VSPA DMA on a board):
    iqflood + 0x4000000  record ring: hdz_ring_head (64 B) + slots at +4096, 576 B stride (528 B used); default 8192
                         slots = 4.7 MB = 320 ms of symbols at 25 568 symbols/s (hdz_rec.h)
    iqflood + 0x4800000  TX loop, up to 32 MB (fits 7 frames cs16 at 54 MS/s = 25.2 MB). Format: tx_plan() below
    iqflood + 0x6800000  raw dump (v2 images), up to 8 MB: cs16 54 MS/s, filled with a poison word before each dump
All are clear of the stock stream rings (+0x100000 ADC, +0x1100000 DAC), of rfnm_qec's staging (+0x3000000) and end
at +0x7000000 = 112 MB (checked at import).

Writes over BAR2 (VCPU DMEM, host 0x1f400000 + byte address) go only to the hdz_img config words (ctrl, rx_index,
rec_base, rec_slots, inj_*, tx_base, tx_segs) and to the probe's park_req; VSPA registers are only read. Over BAR0 only
the phy-timer gate comparators are written (`gate`, start/stop/park: saved levels in /run/hdz_img_gates.json), after
the BAR0 = 0x18000000 and VSPA HWVERSION = 02011500 check. Every BAR read/write is one 32-bit word (wider: SIGBUS).
"""
import argparse
import collections
import json
import mmap
import os
import struct
import sys
import time

DMEM_HOST = 0x1F400000               # BAR2 (TCMU 0x1f000000) + 0x400000 = VCPU DMEM, byte addressed
VSPA_REGS = 0x19000000               # CCSR + 0x1000000
REG_STATUS, REG_SWVERSION, REG_CCNT_MSB, REG_CCNT_LSB = 0x10, 0x04, 0x98, 0x9C
FLOOD_HOST, FLOOD_EP, FLOOD_SIZE = 0x96400000, 0xC0000000, 112 << 20
OFF_REC, OFF_TX, MAX_TX = 0x4000000, 0x4800000, 0x2000000
OFF_DUMP, MAX_DUMP = 0x6800000, 0x800000   # raw dump (v2 images): cs16 at 54 MS/s, up to 8 MB = 2 097 152 samples
DUMP_POISON = 0x7FFF8001                   # a dump word never written by the image is recognisable (I -32767, Q 32767)
STOCK = [("stock ADC ring", 0x100000, 0x1000000), ("stock DAC ring", 0x1100000, 0x1000000),
         ("rfnm_qec staging", 0x3000000, 0x1000000)]
for _n, _o, _s in STOCK:             # the layout above must never overlap a stock user of the carveout
    assert OFF_REC >= _o + _s or OFF_TX + MAX_TX <= _o, _n
assert OFF_TX + MAX_TX <= OFF_DUMP and OFF_DUMP + MAX_DUMP <= FLOOD_SIZE

# hdz_rec.h
SLOT_OFF, REC_BYTES, REC_STRIDE = 4096, 528, 576
# TX loop (hdz_img.h, HDZ_IMG_TX=1): cs16 (int16 I, int16 Q, LE, two's complement); tx_segs counts DAC commands of
# HDZ_TX_SEG DAC samples (one fetch each). Plan B (default build): the host loop IS the 54 MS/s DAC stream (already
# x2, hdz/tools/hdz_txloop), HDZ_TX_SEG loop samples per command, 216 MB/s of VSPA PCIe reads. Plan C (make X2=1,
# HDZ_IMG_TX_X2): 27 MS/s loop, vendor x2 on the VSPA, HDZ_TX_SEG/2 loop samples per command, 108 MB/s.
# Plan: the vendor x2 symbol in the eld. HDZ_TX_SEG: 256 in HDZ_YIELD builds (_hdz_yield in the eld, 4 slots), else
# 1 024 (B 3 slots, C 2), checked against the _hdz_tx_slot size; --tx-seg overrides.
TX_PLAN_FORCE = None                 # --tx-plan B|C overrides the detection
TX_SEG_FORCE = None                  # --tx-seg N overrides the detection
TX_SLOTS = {"B": 3, "C": 2}


def tx_plan(path):
    """(plan, loop rate, loop samples per tx_seg = one fetch) of the image"""
    s = elf(path)[2]
    p = TX_PLAN_FORCE or ("C" if "_X2_interp_tap32_filter" in s else "B")
    seg = TX_SEG_FORCE
    if seg is None:
        if "_hdz_tx_slot" not in s or not s["_hdz_tx_slot"][1]:
            sys.exit("%s: no _hdz_tx_slot symbol (RX-only build?): no TX loop possible (or --tx-seg)" % path)
        # hdz_img.h: HDZ_TX_SEG 256 in HDZ_YIELD builds (the eld has _hdz_yield), else 1 024; slots B 3 / B+YIELD 4 /
        # C 2. The slot array size must agree, else the header changed: refuse rather than guess
        y = "_hdz_yield" in s
        seg, slots = (256, 4) if y and p == "B" else (1024, TX_SLOTS[p])
        if s["_hdz_tx_slot"][1] != 4 * seg * slots:
            sys.exit("%s: _hdz_tx_slot is %u B, not %u x %u x 4 (HDZ_TX_SEG / HDZ_TX_SLOTS changed in hdz_img.h?): "
                     "pass --tx-seg" % (path, s["_hdz_tx_slot"][1], slots, seg))
    return (p, 54e6, seg) if p == "B" else (p, 27e6, seg // 2)


def tx_fmt(path):
    p, fs, per = tx_plan(path)
    return "plan %s: cs16 at %.0f MS/s, %u loop samples per fetch (= one DAC command)" % (p, fs / 1e6, per)


IMG_MAGIC, RING_MAGIC, PROBE_MAGIC, PARK_REQ = 0x475A4448, 0x525A4448, 0x50565046, 0x4B524150
IMG = ["magic", "version", "state", "ctrl", "rx_index", "rec_base", "rec_slots", "inj_t_hi", "inj_t_lo", "inj_f",
       "inj_p0", "ccnt_ok", "tx_base", "tx_segs", "rebases", "yields",
       "starts", "loops", "rx_posted", "rx_landed", "rx_ovr", "rx_ovr_first", "dma_xfr_err", "dma_cfg_err",
       "arm_spins", "symbols", "decided", "records", "rec_lost", "sym_lost", "acq_polls", "backlog_max",
       "cyc_pass_max", "cyc_track_max", "cyc_track_last", "cyc_sym_max", "cyc_sym_last", "cyc_busy_lo", "t_int", "f",
       "rec_wait", "tx_fetched", "tx_played", "tx_done", "tx_under", "tx_late", "acq_k", "cyc_acq_max",
       # version 2 (hdz_img.h words 48..59): host-assisted acquisition (raw dump + runtime inject)
       "inj_req", "inj_ack", "inj_late", "dump_base", "dump_segs", "dump_req", "dump_ack", "dump_done", "dump_n0",
       "dump_lost", "dump_seg", "rebase_n54",
       # version 3 (words 60, 61): TX fetch latency, cycles from the fetch post until both halves (ch 0x8 + 0x9) landed
       "fetch_lat_max", "fetch_lat_last"]
assert len(IMG) == 62
IMG_V1_WORDS = 48
PROBE = ["magic", "version", "state", "beat", "loops", "ccnt_lo", "entries", "park_reason", "park_beat", "mbox_status",
         "in0_msb", "in0_lsb", "in1_msb", "in1_lsb", "spm_msb", "spm_lsb", "park_req", "spare"]
HEAD = ["magic", "version", "slot_bytes", "slot_stride", "slots", "prod", "lost", "rx_ovr", "sym_lost", "state",
        "cyc_sym_max", "spare0", "spare1", "spare2", "spare3", "spare4"]
CTRL = {"run": 0x1, "iqswap": 0x2, "inject": 0x4, "tx": 0x8, "txiqswap": 0x10}
IMG_STATES = {0: "IDLE", 1: "ACQ", 2: "TRACK", 3: "ARM_FAILED"}
PROBE_STATES = {0: "LOADED", 1: "BOOTWAIT", 2: "RUNNING", 3: "PARKED"}
SYM_CYC = 16896                      # one OFDM symbol (2 112 samples at 54 MSps) at 432 MHz
SYM_PER_S = 54e6 / 2112              # 25 568.2

# phy timer (LA9310 CCSR + 0x1020000; CCSR = PCIe BAR0 of the LA9310, 0x18000000 on the RFNM Blue - la9310_modem_info prints
# no CCSR on the stock stack, and a guessed base hard-hangs the SoC). Comparator n control/status at
# +0x04 + 8 n. Bit 31 of the readback = output level HIGH. AXIQ RX for rx_index i is gated by comparator {2, 4, 1, 3}[i]
# (card 1 = rx_index 2 -> comparator 1 at 0x1902000c), the DAC by comparator 11 (0x1902005c). Force high = 0xa,
# force low = 0x5.
LA_PCI = "/sys/bus/pci/devices/0000:01:00.0"
CCSR_EXPECT, VSPA_HWVER = 0x18000000, 0x02011500
PT_OFF = 0x1020000
RX_GATE_COMP = [2, 4, 1, 3]
TX_GATE_COMP = 11
GATE_SAVE = "/run/hdz_img_gates.json"
# load-time DMEM words that legitimately change at run time and are left out of `verify`: the control block, the probe
# block (its magic is checked on its own), and - once the image has started (hdz_img.starts > 0) - the hb54 taps that
# ACQ scales in place (hdz_img.c DECIM_FLT_BUFF "ACQ writes G * hb54 here"). Before the first start they must match.
MUTABLE = ("_hdz_img", "_fpv_probe")
MUTABLE_AFTER_START = ("_DECIM_FLT_BUFF",)


# ---------------------------------------------------------------------------------------------------- the eld
def elf(path):
    d = open(path, "rb").read()
    shoff, = struct.unpack_from("<I", d, 32)
    shentsize, shnum, shstrndx = struct.unpack_from("<HHH", d, 46)
    secs = [struct.unpack_from("<10I", d, shoff + i * shentsize) for i in range(shnum)]
    stro = secs[shstrndx][4]

    def nm(o, base):
        return d[base + o:d.index(b"\0", base + o)].decode()

    named = {nm(s[0], stro): s for s in secs}
    symtab, strtab = named[".symtab"], named[".strtab"]
    syms = {}
    for i in range(symtab[5] // 16):
        no, val, sz, _info, _oth, shn = struct.unpack_from("<3I2BH", d, symtab[4] + i * 16)
        n = nm(no, strtab[4])
        if n and n not in syms:
            syms[n] = (val, sz, shn)
    return d, named, syms


def syms(path, names=("_hdz_img", "_fpv_probe")):
    _d, _s, s = elf(path)
    miss = [n for n in names if n not in s]
    if miss:
        sys.exit("%s: no %s symbol - not an hdz-img image" % (path, ", ".join(miss)))
    return {n: s[n][0] for n in names}


def eld_rom(path, started=False):
    """(addr, words, skipped word indices): ALL load-time bytes of the eld's .vdram (up to __data_end: tables, taps,
    initialised data) as little-endian words (= the host view over BAR2), and which of them change at run time"""
    d, secs, s = elf(path)
    if ".vdram" not in secs:
        sys.exit("%s: no .vdram section" % path)
    sh = secs[".vdram"]
    addr, off, size = sh[3], sh[4], sh[5]
    end = min(size, s["__data_end"][0] - addr if "__data_end" in s else size) & ~3
    words = list(struct.unpack_from("<%dI" % (end // 4), d, off))
    skip = set()
    for n in MUTABLE + (MUTABLE_AFTER_START if started else ()):
        if n in s:
            v, sz, _ = s[n]
            sz = sz or (4 * len(PROBE) if n == "_fpv_probe" else 4 * len(IMG) if n == "_hdz_img" else 4)
            for b in range(v, v + sz, 4):
                if addr <= b < addr + end:
                    skip.add((b - addr) // 4)
    return addr, words, skip


def mem(a):
    """use of the three memories, from the section headers of the linked image (LCF: PRAM 32 KB - 128 B overlay
    window as resident code; VCPU DMEM 16 KB with the 1 KB stack at 0x3C00; IPPU DMEM 16 KB)"""
    d, secs, s = elf(a.eld)

    def sz(n):
        return secs[n][5] if n in secs else 0
    pram, idr, ipr = sz(".vpram"), sz(".idram"), sz(".ipram")
    vd = s["__bss_end"][0] if "__bss_end" in s else sz(".vdram")     # .data + .bss (the section header has .data only)
    vload = s["__data_end"][0] if "__data_end" in s else sz(".vdram")
    ippu0 = secs[".idram"][3] if ".idram" in secs else 0x4000
    silicon = ippu0 == 0x4000
    vlim = 15 * 1024                                # the silicon limit, also for a DBGMEM link
    print("| Region | Used | Limit | Notes |")
    print("|---|---|---|---|")
    print("| PRAM (.vpram) | %u B | %u B | code; the 8 KB overlay window is resident code (LCF VCPU_OVERLAYSize 0x80) |" % (
        pram, 32 * 1024 - 128))
    print("| VCPU DMEM (.vdram) | %u B | %u B | %u B load-time data + %u B bss; 1 KB stack above; %d B free |" % (
        vd, vlim, vload, vd - vload, vlim - vd))
    print("| IPPU DMEM (.idram) | %u B | %u B | at %#x |" % (idr, 16 * 1024, ippu0))
    if ipr:
        print("| IPPU PRAM (.ipram) | %u B | %u B | |" % (ipr, 2 * 1024))
    if not silicon:
        print("DBGMEM LINK (IPPU at %#x, enlarged VCPU DMEM and PRAM): NOT FOR SILICON; limits above are silicon's" % ippu0)
    for n in ("_hdz_img", "_fpv_probe", "_hdz_rx_ring", "_hdz_tx_slot", "_DECIM_FLT_BUFF"):
        if n in s:
            print("  %-16s DMEM %#06x size %u" % (n, s[n][0], s[n][1]))
    over = vd > vlim or idr > 16 * 1024 or pram > 32 * 1024 - 128
    if over:
        print("MEMORY OVER LIMIT")
    return not over


# ---------------------------------------------------------------------------------------------------- /dev/mem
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

    # host DDR only (the iqflood carveout): wide copies are fine there
    def read(self, o, n):
        return self.m[self.off + o:self.off + o + n]

    def write(self, o, b):
        self.m[self.off + o:self.off + o + len(b)] = b


class Dev:
    def __init__(self, eld):
        s = syms(eld)
        self.a_img, self.a_probe = s["_hdz_img"], s["_fpv_probe"]
        self.img = Mem(DMEM_HOST + self.a_img, 4 * len(IMG))
        self.probe = Mem(DMEM_HOST + self.a_probe, 4 * len(PROBE))
        self.regs = Mem(VSPA_REGS, 0x100)
        self._flood = None

    def check(self):
        pm, im = self.probe.r32(0), self.img.r32(0)
        if pm != PROBE_MAGIC or im != IMG_MAGIC:
            sys.exit("the running image is not this hdz-img (probe magic %08x, image magic %08x at DMEM %#x/%#x): "
                     "refusing to write" % (pm, im, self.a_probe, self.a_img))

    def v2(self):
        return (self.img.r32(4) & 0xFFFF) >= 2

    def need_v2(self, what):
        if not self.v2():
            sys.exit("%s needs an image with hdz_img.h version >= 2 (raw dump / inject handshake); this one is v%u" % (
                what, self.img.r32(4) & 0xFFFF))

    def get(self, n):
        return self.img.r32(4 * IMG.index(n))

    def set(self, n, v):
        self.img.w32(4 * IMG.index(n), v)

    def flood(self):
        if self._flood is None:
            self._flood = Mem(FLOOD_HOST + OFF_REC, OFF_TX - OFF_REC + MAX_TX)
        return self._flood

    def dump_mem(self):
        return Mem(FLOOD_HOST + OFF_DUMP, MAX_DUMP)

    def ccnt(self):
        """VSPA cycle counter: the MSB read latches the LSB (an LSB-only read is stale)"""
        hi = self.regs.r32(REG_CCNT_MSB)
        lo = self.regs.r32(REG_CCNT_LSB)
        return (hi & 0x7FFFFFFF) << 32 | lo, hi


# ---------------------------------------------------------------------------------------------------- show
def head_str(h):
    return ("magic %s slots %u prod %u lost %u rx_ovr %u sym_lost %u state %s cyc_sym_max %u (%.1f %%)" % (
        "OK" if h["magic"] == RING_MAGIC else "%08x" % h["magic"], h["slots"], h["prod"], h["lost"], h["rx_ovr"],
        h["sym_lost"], IMG_STATES.get(h["state"], h["state"]), h["cyc_sym_max"], 100.0 * h["cyc_sym_max"] / SYM_CYC))


def show(a, d=None):
    d = d or Dev(a.eld)
    prev = None
    for k in range(a.n):
        c0, t0 = d.ccnt()[0], time.monotonic()
        w = collections.defaultdict(int, zip(IMG, d.img.words(0, len(IMG))))
        p = collections.defaultdict(int, zip(PROBE, d.probe.words(0, len(PROBE))))
        st, sw = d.regs.r32(REG_STATUS), d.regs.r32(REG_SWVERSION)
        (c1, msb), t1 = d.ccnt(), time.monotonic()
        print("t=%d  VSPA STATUS %08x (busy %d)  SWVERSION %08x  CYC_CNTR_MSB %08x" % (k, st, (st >> 8) & 1, sw, msb))
        print("  probe: magic %s state %s entries %u loops %u beat %u park_reason %u park_req %08x" % (
            "OK" if p["magic"] == PROBE_MAGIC else "%08x BAD" % p["magic"], PROBE_STATES.get(p["state"], p["state"]),
            p["entries"], p["loops"], p["beat"], p["park_reason"], p["park_req"]))
        print("  image: magic %s v%u@%u MSps state %s ctrl %x rx_index %u ccnt_ok %u starts %u loops %u" % (
            "OK" if w["magic"] == IMG_MAGIC else "%08x BAD" % w["magic"], w["version"] & 0xFFFF, w["version"] >> 16,
            IMG_STATES.get(w["state"], w["state"]), w["ctrl"], w["rx_index"], w["ccnt_ok"], w["starts"], w["loops"]))
        print("  rx: posted %u landed %u ovr %u (first at seg %u) xfr_err %u cfg_err %u arm_spins %u backlog_max %u" % (
            w["rx_posted"], w["rx_landed"], w["rx_ovr"], w["rx_ovr_first"], w["dma_xfr_err"], w["dma_cfg_err"],
            w["arm_spins"], w["backlog_max"]))
        print("  acq: polls %u agc k %d (G = 2^(k/16)) step max %u cycles" % (
            w["acq_polls"], struct.unpack("<i", struct.pack("<I", w["acq_k"]))[0], w["cyc_acq_max"]))
        print("  rx chain: acq_polls %u symbols %u decided %u sym_lost %u | records %u rec_lost %u rec_wait %u | "
              "t_int %u f %08x | ring %#x x %u" % (
                  w["acq_polls"], w["symbols"], w["decided"], w["sym_lost"], w["records"], w["rec_lost"],
                  w["rec_wait"], w["t_int"], w["f"], w["rec_base"], w["rec_slots"]))
        print("  tx: base %#x segs %u fetched %u played %u done %u under %u (8-post windows with an underrun) late %u%s" % (
            w["tx_base"], w["tx_segs"], w["tx_fetched"], w["tx_played"], w["tx_done"], w["tx_under"], w["tx_late"],
            " | fetch latency max %u last %u cycles (budget ~4 096)" % (w["fetch_lat_max"], w["fetch_lat_last"])
            if (w["version"] & 0xFFFF) >= 3 else ""))
        print("  cycles: symbol window max %u (%.1f %% of %u) last %u (%.1f %%), hdz_track max %u last %u, pass max %u "
              "(RX cover 8 192), busy_lo %u" % (
                  w["cyc_sym_max"], 100.0 * w["cyc_sym_max"] / SYM_CYC, SYM_CYC, w["cyc_sym_last"],
                  100.0 * w["cyc_sym_last"] / SYM_CYC, w["cyc_track_max"], w["cyc_track_last"], w["cyc_pass_max"],
                  w["cyc_busy_lo"]))
        if (w["version"] & 0xFFFF) >= 2:
            print("  v2: rebases %u (x %u at 54 MS/s) yields %u | inject req %u ack %u late %u | dump base %#x segs %u "
                  "x %u req %u ack %u done %u n0 %u lost %u" % (
                      w["rebases"], w["rebase_n54"], w["yields"], w["inj_req"], w["inj_ack"], w["inj_late"],
                      w["dump_base"], w["dump_segs"], w["dump_seg"], w["dump_req"], w["dump_ack"], w["dump_done"],
                      w["dump_n0"], w["dump_lost"]))
        if w["rec_base"]:
            h = collections.defaultdict(int, zip(HEAD, d.flood().words(0, len(HEAD))))
            print("  ring head: " + head_str(h))
        if prev is not None:
            pw, pt, pc = prev
            dt = t0 - pt
            dx = (w["rx_landed"] - pw["rx_landed"]) & 0xFFFFFFFF
            ds = (w["symbols"] - pw["symbols"]) & 0xFFFFFFFF
            dr = (w["records"] - pw["records"]) & 0xFFFFFFFF
            dp = (w["tx_played"] - pw["tx_played"]) & 0xFFFFFFFF
            dc = (c0 - pc) & ((1 << 63) - 1)
            ts = TX_SEG_FORCE or (tx_plan(a.eld)[2] * (1 if tx_plan(a.eld)[0] == "B" else 2)
                                  if "_hdz_tx_slot" in elf(a.eld)[2] else 1024)
            rs = w["dump_seg"] if (w["version"] & 0xFFFF) >= 2 and w["dump_seg"] else 512
            print("  -> per s: RX segs %.0f (x%u = %.3f MSps; 54 MSps = %.0f)  symbols %.0f records %.0f "
                  "(%.0f at 54 MSps)  DAC cmds %.0f (x%u = %.3f MSps; 54 MSps = %.0f)  ccnt %.2f MHz (432)" % (
                      dx / dt, rs, dx * rs / dt / 1e6, 54e6 / rs, ds / dt, dr / dt, SYM_PER_S, dp / dt, ts, dp * ts / dt / 1e6, 54e6 / ts,
                      dc / dt / 1e6))
        prev = (w, t0, c0)
        if k + 1 < a.n:
            time.sleep(a.dt)


def verify(a, d=None):
    """compare the live DMEM load-time tables with the eld (a swap over a busy core, dmesg pre-GO
    `stat 00001101 mbox 00000004`, left the old kernel's stores in the load-time data). Read-only."""
    d = d or Dev(a.eld)
    started = d.img.r32(0) == IMG_MAGIC and d.get("starts") > 0
    addr, want, skip = eld_rom(a.eld, started)
    live = Mem(DMEM_HOST + addr, 4 * len(want)).words(0, len(want))
    bad = [(4 * i, w, l) for i, (w, l) in enumerate(zip(want, live)) if w != l and i not in skip]
    pm = d.probe.r32(0)
    print("verify: DMEM %#x..%#x (%u words, load-time data; %u run-time words of %s skipped) %s; probe magic %08x %s"
          % (addr, addr + 4 * len(want), len(want), len(skip),
             "/".join(MUTABLE + (MUTABLE_AFTER_START if started else ())),
             "MATCH" if not bad else "%u WORDS DIFFER" % len(bad), pm, "OK" if pm == PROBE_MAGIC else "BAD"))
    for o, w, l in bad[:8]:
        print("  DMEM %#06x: eld %08x live %08x" % (addr + o, w, l))
    return not bad and pm == PROBE_MAGIC


# ---------------------------------------------------------------------------------------------------- gates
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


def gate_mem():
    return Mem(ccsr() + PT_OFF, 0x100)


def gates_open(want):
    """force the comparators in `want` high (0xa), in the given order; the level each had before the FIRST open is
    kept in GATE_SAVE"""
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
    """every comparator opened by gates_open back to the level found before the first start (0xa high, 0x5 low), or
    low with low=True"""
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
        print("%s (comparator %u, %#x): %08x -> wrote %#x" % (
            a.which, comps[a.which], CCSR_EXPECT + PT_OFF + 4 + 8 * comps[a.which], before, v))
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


# ---------------------------------------------------------------------------------------------------- control
def prep(a):
    d = Dev(a.eld)
    if not verify(a, d) and not a.force:
        sys.exit("prep: the loaded image differs from %s (swap over a busy core?): swap_back and swap_in again, "
                 "or --force" % a.eld)
    d.check()
    if d.get("ctrl") or d.get("state"):
        sys.exit("image running (ctrl %x state %u): stop first" % (d.get("ctrl"), d.get("state")))
    nmax = (OFF_TX - OFF_REC - SLOT_OFF) // REC_STRIDE
    if a.slots & (a.slots - 1) or not 16 <= a.slots <= nmax:
        sys.exit("--slots must be a power of two, 16..%u" % nmax)
    f = d.flood()
    f.write(0, b"\0" * SLOT_OFF)                       # head: the image writes it at the stream start
    for q in range(a.slots):                           # seq poison (w1): a slot never written is recognisable
        f.w32(SLOT_OFF + q * REC_STRIDE + 4, 0xFFFFFFFF)
    segs = 0
    if a.loop:
        _p, tx_fs, per = tx_plan(a.eld)
        raw = open(a.loop, "rb").read()
        n = min(len(raw) // 4, MAX_TX // 4) // per * per
        if n == 0:
            sys.exit("%s: shorter than one DAC command (%u loop samples)" % (a.loop, per))
        if n * 4 < len(raw):
            # a cut loop is not seamless (symbol / pilot phase jump at the wrap): only with --truncate
            msg = "TX loop: %s has %u B = %.2f DAC commands of %u loop samples (%s); whole commands = %u B" % (
                a.loop, len(raw), len(raw) / 4.0 / per, per, tx_fmt(a.eld), 4 * n)
            if not a.truncate:
                sys.exit(msg + ": not a whole number of DAC commands (or > %u MB). Make the loop a multiple of %u "
                         "samples, or --truncate" % (MAX_TX >> 20, per))
            print(msg + ": truncated (--truncate)")
        f.write(OFF_TX - OFF_REC, raw[:4 * n])
        segs = n // per
        if f.read(OFF_TX - OFF_REC, 4 * n) != raw[:4 * n]:
            sys.exit("TX loop read-back mismatch")
        print("TX loop: %u samples (%.2f ms, %s) = %u DAC commands, host %#x, LA9310 %#x" % (
            n, n / tx_fs * 1e3, tx_fmt(a.eld), segs, FLOOD_HOST + OFF_TX, FLOOD_EP + OFF_TX))
    d.set("rec_base", FLOOD_EP + OFF_REC)
    d.set("rec_slots", a.slots)
    d.set("tx_base", FLOOD_EP + OFF_TX if segs else 0)
    d.set("tx_segs", segs)
    d.set("rx_index", a.rx_index)
    if a.inject:
        th, tl, fq, p0 = (int(x, 0) for x in a.inject.split(":"))
        for n, v in (("inj_t_hi", th), ("inj_t_lo", tl), ("inj_f", fq), ("inj_p0", p0)):
            d.set(n, v)
        print("inject: t %u + %#x/2^32, f %#x, p0 %u (start --inject)" % (th, tl, fq, p0))
    print("ring: %u slots x %u B (%u used), host %#x, LA9310 %#x" % (
        a.slots, REC_STRIDE, REC_BYTES, FLOOD_HOST + OFF_REC, FLOOD_EP + OFF_REC))


def start(a):
    d = Dev(a.eld)
    d.check()
    if a.tx and not d.get("tx_segs"):
        sys.exit("--tx without a TX loop (prep --loop first)")
    if not d.get("rec_slots"):
        sys.exit("no record ring (prep first)")
    ctrl = CTRL["run"] | (CTRL["tx"] if a.tx else 0) | (CTRL["iqswap"] if a.iqswap else 0) | \
        (CTRL["txiqswap"] if a.txiqswap else 0) | (CTRL["inject"] if a.inject_on else 0)
    if d.get("ctrl") and (d.get("ctrl") & ~CTRL["tx"]) != (ctrl & ~CTRL["tx"]):
        d.set("ctrl", 0)                               # a changed RX setting needs a restart of the stream
        time.sleep(0.05)
    if not a.no_gate:
        # Gates BEFORE the run bit: without a session nobody else opens them (nothing landed until
        # rx2 = comparator 1 was forced high). The DAC FIFO latch arms only on an enable edge with TX_ALLOWED already
        # high, and toggling the gate under an enabled FIFO stalls it: comparator 11
        # must be high before the image enables TX0, i.e. before ctrl is written.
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
    degraded at the 2nd/3rd `show` poll) -> stop -> one show -> park (always)."""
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
    d.probe.w32(4 * PROBE.index("park_req"), PARK_REQ)  # the probe main calls hdz_img_stop() and parks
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
    """Records are placed by seq (slot = seq % slots, seq = w1); prod counts records that LANDED (the image publishes
    the head only after the slot write completed). seq also counts records the image dropped (rec_lost), so the host
    walks seq and uses prod only as the number of landed records it has not looked at yet. Output: back-to-back records
    of --stride bytes (528 = hdz_rxrec's default, 576 = the raw slot)."""
    d = Dev(a.eld)
    if check:
        d.check()
    f = d.flood()
    h = dict(zip(HEAD, f.words(0, len(HEAD))))
    if h["magic"] != RING_MAGIC:
        sys.exit("ring head magic %08x: the stream has not started (start first)" % h["magic"])
    slots, stride = h["slots"], a.stride

    def slot(q):
        return bytes(f.read(SLOT_OFF + (q % slots) * REC_STRIDE, stride))

    def seq_at(q):
        return struct.unpack_from("<I", f.read(SLOT_OFF + (q % slots) * REC_STRIDE + 4, 4), 0)[0]

    if a.snapshot:                                     # stopped stream: the whole ring, oldest first
        recs = sorted((sq, q) for sq, q in ((seq_at(q), q) for q in range(slots))
                      if sq != 0xFFFFFFFF and sq % slots == q)
        with open(a.out, "ab" if a.append else "wb") as out:
            for _seq, q in recs:
                out.write(slot(q))
        print("records: snapshot of %u records (seq %u..%u) written to %s (hdz_rxrec --rec %s%s)" % (
            len(recs), recs[0][0] if recs else 0, recs[-1][0] if recs else 0, a.out, a.out,
            " --stride 576" if stride == 576 else ""))
        return
    if h["prod"] < slots and not a.from_now:
        nseq, seen = 0, 0                              # seq restarts at 0 with every stream start
    else:                                              # joining late: start behind the newest record in the ring
        nseq = max(sq for sq in (seq_at(q) for q in range(slots)) if sq != 0xFFFFFFFF) + 1
        seen = h["prod"]
    out = open(a.out, "ab" if a.append else "wb")
    got = lapped = dropped = 0
    t_end = time.monotonic() + a.seconds
    t_stat = time.monotonic() + 1.0
    while time.monotonic() < t_end:
        if time.monotonic() >= t_stat:                 # ring head = host memory, no PCIe read of the VSPA
            t_stat += 1.0
            hh = dict(zip(HEAD, f.words(0, len(HEAD))))
            print("  ring: %s | written %u" % (head_str(hh), got), flush=True)
        prod = f.r32(4 * HEAD.index("prod"))
        if prod == seen:
            time.sleep(0.002)
            continue
        if (prod - seen) & 0xFFFFFFFF >= slots:        # the producer lapped the reader: resynchronise
            lapped += (prod - seen) & 0xFFFFFFFF
            nseq = max(sq for sq in (seq_at(q) for q in range(slots)) if sq != 0xFFFFFFFF) + 1
            seen = prod
            continue
        # one snapshot of the slots from nseq on (host DDR, wide reads are fine), then a walk over it: at 25 568
        # records/s a per-record mmap read is too slow for Python on the A53
        i0 = nseq % slots
        m = min(slots, ((prod - seen) & 0xFFFFFFFF) + 64)
        first = min(m, slots - i0)
        snap = bytes(f.read(SLOT_OFF + i0 * REC_STRIDE, first * REC_STRIDE))
        if m > first:
            snap += bytes(f.read(SLOT_OFF, (m - first) * REC_STRIDE))
        chunk = []
        j = 0
        while seen != prod and j < m:
            seq, = struct.unpack_from("<I", snap, j * REC_STRIDE + 4)
            dlt = (seq - nseq) & 0xFFFFFFFF
            if dlt == 0:
                chunk.append(snap[j * REC_STRIDE:j * REC_STRIDE + stride])
                got += 1
                seen = (seen + 1) & 0xFFFFFFFF
            elif dlt >= 0x80000000:                    # older: the image dropped this seq (landed ones come later)
                dropped += 1
            else:                                      # newer: overwritten under us
                lapped += 1
                seen = (seen + 1) & 0xFFFFFFFF
            nseq = (nseq + 1) & 0xFFFFFFFF
            j += 1
        out.write(b"".join(chunk))
    out.close()
    h = dict(zip(HEAD, f.words(0, len(HEAD))))
    print("records: %u written to %s (hdz_rxrec --rec %s%s); %u lapped (host too slow), %u seq gaps (image rec_lost / "
          "sym_lost); ring %s" % (got, a.out, a.out, " --stride 576" if stride == 576 else "", lapped, dropped,
                                 head_str(h)))


# ---------------------------------------------------------------------------------------------------- host-assisted ACQ
def rawdump(a):
    """hdz_img.h v2 RAWDUMP: with RUN set (normally without INJECT: state ACQ, RX running, no TRACK), dump the next
    dump_segs RX segments that land, as cs16 two's complement I,Q LE at 54 MS/s (the AXIQ words, IQSWAP as set), into
    the carveout at +0x6800000; then copy them to --out and write <out>.json with the absolute 54 MS/s index of
    sample 0 (dump_n0) and what `inject` needs. Exit 1 if the dump is incomplete or dump_lost > 0."""
    if not a.out:
        sys.exit("rawdump needs --out F.cs16")
    d = Dev(a.eld)
    d.check()
    d.need_v2("rawdump")
    if not d.get("ctrl") & CTRL["run"]:
        sys.exit("rawdump: the image is not running (start first: RUN without --inject-on, state ACQ)")
    seg = d.get("dump_seg")
    if not seg:
        sys.exit("rawdump: dump_seg reads 0 (image too old?)")
    segs = a.segs or -(-a.samples // seg)
    if not 1 <= segs or segs * seg * 4 > MAX_DUMP:
        sys.exit("rawdump: %u segments x %u samples = %u B > %u B dump region" % (segs, seg, segs * seg * 4, MAX_DUMP))
    if d.get("dump_ack") != d.get("dump_req"):
        sys.exit("rawdump: a dump is still in progress (req %u ack %u)" % (d.get("dump_req"), d.get("dump_ack")))
    nb = segs * seg * 4
    m = d.dump_mem()
    m.write(0, struct.pack("<I", DUMP_POISON) * (nb // 4))
    d.set("dump_base", FLOOD_EP + OFF_DUMP)
    d.set("dump_segs", segs)
    req = (d.get("dump_req") + 1) & 0xFFFFFFFF
    t0 = time.monotonic()
    d.set("dump_req", req)                              # last: the image latches base/segs on the change
    tmo = a.timeout or max(1.0, 20 * nb / 4 / 54e6)
    while d.get("dump_ack") != req:                     # one VSPA word per 10 ms: light on the PCIe
        if time.monotonic() - t0 > tmo:
            sys.exit("rawdump: no ack after %.1f s (req %u ack %u done %u/%u state %s): RX not running?" % (
                tmo, req, d.get("dump_ack"), d.get("dump_done"), segs, IMG_STATES.get(d.get("state"))))
        time.sleep(0.01)
    w = {n: d.get(n) for n in ("dump_n0", "dump_done", "dump_lost", "rebases", "rebase_n54", "ctrl", "state",
                               "rx_ovr", "rx_index")}
    raw = bytes(m.read(0, nb))
    poison = sum(1 for k in range(segs)
                 if struct.unpack_from("<I", raw, (k * seg + seg - 1) * 4)[0] == DUMP_POISON)
    open(a.out, "wb").write(raw)
    meta = {"format": "cs16 LE I,Q two's complement", "fs": 54e6, "samples": segs * seg, "seg": seg, "segs": segs,
            "n0_54": w["dump_n0"], "n0_27": w["dump_n0"] / 2.0, "lost": w["dump_lost"], "unwritten_segs": poison,
            "rebases": w["rebases"], "rebase_n54": w["rebase_n54"], "iqswap": bool(w["ctrl"] & CTRL["iqswap"]),
            "rx_index": w["rx_index"], "rx_ovr": w["rx_ovr"], "state": IMG_STATES.get(w["state"], w["state"]),
            "req": req, "wall": time.time(), "eld": os.path.abspath(a.eld)}
    json.dump(meta, open(a.out + ".json", "w"), indent=1)
    ok = w["dump_lost"] == 0 and poison == 0 and w["dump_done"] >= segs
    print("rawdump: %u samples (%u x %u, %.2f ms at 54 MS/s) -> %s (+ .json); n0 = %u (54 MS/s, = 27 MS/s %.1f); "
          "lost %u, unwritten segments %u, rebases %u; %.1f ms wall -> %s" % (
              segs * seg, segs, seg, segs * seg / 54e3, a.out, w["dump_n0"], w["dump_n0"] / 2.0, w["dump_lost"],
              poison, w["rebases"], (time.monotonic() - t0) * 1e3, "OK" if ok else "INVALID"))
    if not ok:
        sys.exit(1)


def inject(a):
    """hdz_img.h v2 runtime INJECT: write inj_t_hi/lo, inj_f, inj_p0, then inj_req += 1 (last); the image restarts
    TRACK on its next poll and acks. T_HI is the ABSOLUTE 27 MS/s stream index (54 MS/s index / 2, the dump's origin);
    this tool subtracts rebases x rebase_n54 / 2 unless --no-rebase. Inject >= ~20 ms ahead of the
    stream (state t_int / rx_landed): a span already overwritten counts inj_late and TRACK skips forward."""
    taps = None
    if a.from_json:
        j = json.load(open(a.from_json))
        if not j.get("ok"):
            sys.exit("inject: %s has no handover (ok false)" % a.from_json)
        a.inject = "%u:%u:%u:%u" % (j["inj_t_hi"], j["inj_t_lo"], j["inj_f"], j["inj_p0"])
        if a.taps:
            if "taps" not in j:
                sys.exit("inject --taps: %s has no taps (hdz_acqdump --taps)" % a.from_json)
            taps = [int(x, 0) for x in j["taps"]]
        print("inject: from %s: gain_k %s, cfo %s Hz, sfo %s ppm" % (
            a.from_json, j.get("gain_k"), j.get("cfo_hz"), j.get("sfo_ppm")))
    if not a.inject:
        sys.exit("inject needs --inject T_HI:T_LO:F:P0 (T_HI absolute 27 MS/s index, T_LO and F Q32, P0 0..3) "
                 "or --from-json F (hdz_acqdump output)")
    th, tl, fq, p0 = (int(x, 0) for x in a.inject.split(":"))
    if not (0 <= p0 <= 3 and 0 <= tl < 1 << 32 and 0 <= fq < 1 << 32 and th >= 0):
        sys.exit("inject: P0 must be 0..3, T_LO and F 32-bit, T_HI >= 0")
    d = Dev(a.eld)
    d.check()
    d.need_v2("inject")
    if not d.get("ctrl") & CTRL["run"]:
        sys.exit("inject: the image is not running (start first; inj_ack is reset to inj_req at every start)")
    rb, rn = d.get("rebases"), d.get("rebase_n54")
    t = th
    if rb and not a.no_rebase:
        t = th - rb * rn // 2
        if t < 0:
            sys.exit("inject: t %u - rebases %u x %u/2 < 0: index from before the last rebase" % (th, rb, rn))
        print("inject: %u rebases: t %u -> %u (image index)" % (rb, th, t))
    now27 = d.get("rx_landed") * (d.get("dump_seg") or 512) // 2
    print("inject: t %u + %#010x/2^32 (27 MS/s; stream now ~%u, %+.1f ms ahead), f %#010x, p0 %u" % (
        t, tl, now27, (t - now27) / 27e3, fq, p0))
    if t - now27 < 27e3 * 5:
        print("inject: WARNING less than 5 ms ahead of the stream: expect inj_late (TRACK skips forward)")
    if getattr(a, "rebases_at_dump", None) is not None and rb != a.rebases_at_dump:
        sys.exit("inject: the image rebased between the dump (%u) and now (%u): dump again" % (a.rebases_at_dump, rb))
    if taps:
        e = elf(a.eld)[2]
        if "_DECIM_FLT_BUFF" not in e or len(taps) != 32:
            sys.exit("inject --taps: no _DECIM_FLT_BUFF in the eld, or not 32 taps")
        tm = Mem(DMEM_HOST + e["_DECIM_FLT_BUFF"][0], 4 * 32)
        for i, v in enumerate(taps):
            tm.w32(4 * i, v)
        if tm.words(0, 32) != taps:
            sys.exit("inject --taps: DECIM_FLT_BUFF read-back mismatch")
        print("inject: 32 decimator taps written (G x hb54 for the handover gain)")
    late0 = d.get("inj_late")
    for n, v in (("inj_t_hi", t), ("inj_t_lo", tl), ("inj_f", fq), ("inj_p0", p0)):
        d.set(n, v)
    req = (d.get("inj_req") + 1) & 0xFFFFFFFF
    t0 = time.monotonic()
    d.set("inj_req", req)                               # last
    while d.get("inj_ack") != req:
        if time.monotonic() - t0 > a.timeout_inj:
            sys.exit("inject: no ack after %.1f s (req %u ack %u state %s)" % (
                a.timeout_inj, req, d.get("inj_ack"), IMG_STATES.get(d.get("state"))))
        time.sleep(0.005)
    late = (d.get("inj_late") - late0) & 0xFFFFFFFF
    print("inject: ack %u after %.1f ms; state %s, inj_late +%u%s, t_int %u, sym_lost %u" % (
        req, (time.monotonic() - t0) * 1e3, IMG_STATES.get(d.get("state"), d.get("state")), late,
        " (span already overwritten: TRACK skipped forward; inject further ahead)" if late else "",
        d.get("t_int"), d.get("sym_lost")))


def hostacq(a):
    """host-assisted acquisition, one shot: rawdump -> hdz_acqdump (--s0 dump_n0, handover at dump end + --lat ms)
    -> inject (+ taps with --taps). The image must run without INJECT (state ACQ) or in TRACK (re-acquire)."""
    import subprocess
    if not a.out:
        sys.exit("hostacq needs --out F.cs16 (the dump; F.json = dump meta, F.acq.json = hdz_acqdump's handover)")
    rawdump(a)
    meta = json.load(open(a.out + ".json"))
    cmd = [a.acqdump, a.out, "--s0", str(meta["n0_54"]), "--lat", str(a.lat)] + (["--taps"] if a.taps else []) + (["--dc"] if a.dc else [])
    t0 = time.monotonic()
    r = subprocess.run(cmd, stdout=subprocess.PIPE, universal_newlines=True)
    open(a.out + ".acq.json", "w").write(r.stdout)
    print("hostacq: %s -> rc %d in %.0f ms: %s" % (" ".join(cmd), r.returncode, (time.monotonic() - t0) * 1e3,
                                                   r.stdout.strip()[:300]))
    if r.returncode:
        sys.exit("hostacq: no handover in the dump (nothing injected)")
    a.from_json, a.inject = a.out + ".acq.json", None
    a.no_rebase = True                                   # t27 is in the dump's (image) units
    a.rebases_at_dump = meta["rebases"]
    inject(a)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=["addr", "mem", "prep", "start", "show", "records", "stop", "park", "gate", "regs",
                                    "run", "verify", "rawdump", "inject", "hostacq"])
    ap.add_argument("eld", nargs="?")
    ap.add_argument("which", nargs="?", help="gate: rx0..rx3 | tx")
    ap.add_argument("val", nargs="?", help="gate: on | off | <hex value> (omit to only read)")
    ap.add_argument("--loop", help="prep: TX loop file, cs16; plan B 54 MS/s, plan C 27 MS/s (from the eld, see addr)")
    ap.add_argument("--tx-plan", choices=["B", "C"], help="prep/addr: override the TX plan read from the eld")
    ap.add_argument("--tx-seg", type=int, help="prep/addr: override HDZ_TX_SEG (DAC samples per command) read from the eld")
    ap.add_argument("--truncate", action="store_true", help="prep: cut a loop that is not whole DAC commands")
    ap.add_argument("--slots", type=int, default=8192)
    ap.add_argument("--rx-index", type=int, default=2, help="AXIQ RX index (2 = card 1)")
    ap.add_argument("--inject", help="prep: T_HI:T_LO:F:P0 for TRACK without ACQ (start then needs --inject-on)")
    ap.add_argument("--samples", type=int, default=118800, help="rawdump: at least this many 54 MS/s samples "
                    "(default 118 800 = 2.2 ms: 465 x 256 / 233 x 512 segments)")
    ap.add_argument("--segs", type=int, help="rawdump: exactly this many RX segments (overrides --samples)")
    ap.add_argument("--timeout", type=float, help="rawdump: seconds to wait for the ack (default max(1, 20 x dump))")
    ap.add_argument("--timeout-inj", type=float, default=1.0, help="inject: seconds to wait for inj_ack")
    ap.add_argument("--from-json", help="inject: take inj_* (and with --taps the taps) from hdz_acqdump's JSON")
    ap.add_argument("--taps", action="store_true", help="inject/hostacq: write the handover's 32 taps (G x hb54) to "
                    "DECIM_FLT_BUFF before inj_req")
    ap.add_argument("--dc", action="store_true",
                    help="hostacq: hdz_acqdump --dc (subtract the dump mean: the card-1 ADC carries ~1-4 k LSB DC with "
                         "rfnm_qec out, which otherwise captures the CP correlation)")
    ap.add_argument("--acqdump", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "hdz_acqdump"),
                    help="hostacq: the hdz_acqdump binary (aarch64 on the board)")
    ap.add_argument("--lat", type=float, default=300.0, help="hostacq: handover this many ms after the dump end (must "
                    "cover reading the dump + hdz_acqdump on the A53 + ~20 ms; inject prints the real margin)")
    ap.add_argument("--no-rebase", action="store_true", help="inject: T_HI is already the image index (no rebase "
                    "correction)")
    ap.add_argument("--inject-on", action="store_true", help="start: ctrl INJECT (TRACK from inj_*, not ACQ)")
    ap.add_argument("--tx", action="store_true")
    ap.add_argument("--iqswap", action="store_true")
    ap.add_argument("--txiqswap", action="store_true")
    ap.add_argument("--no-gate", action="store_true", help="start: leave the phy-timer gates alone")
    ap.add_argument("--force", action="store_true", help="park: even with a bad probe magic (image magic OK); "
                    "prep: even if verify fails")
    ap.add_argument("--gates-low", action="store_true", help="stop/park/run: close the opened gates instead of restoring")
    ap.add_argument("--n", type=int, default=2)
    ap.add_argument("--dt", type=float, default=1.0)
    ap.add_argument("--out")
    ap.add_argument("--stride", type=int, default=REC_BYTES, choices=[REC_BYTES, REC_STRIDE])
    ap.add_argument("--seconds", type=float, default=2.0)
    ap.add_argument("--append", action="store_true")
    ap.add_argument("--from-now", action="store_true", help="records: skip what is already in the ring")
    ap.add_argument("--snapshot", action="store_true", help="records: dump the ring as it is (after stop), oldest first")
    a = ap.parse_args()
    global TX_PLAN_FORCE
    TX_PLAN_FORCE = a.tx_plan
    global TX_SEG_FORCE
    TX_SEG_FORCE = a.tx_seg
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
        print("ctrl       host physical %#010x" % (DMEM_HOST + s["_hdz_img"] + 4 * IMG.index("ctrl")))
        print("ring       host %#010x / LA9310 %#010x;  TX loop host %#010x / LA9310 %#010x (<= %u MB)" % (
            FLOOD_HOST + OFF_REC, FLOOD_EP + OFF_REC, FLOOD_HOST + OFF_TX, FLOOD_EP + OFF_TX, MAX_TX >> 20))
        print("ACQ        %s" % ("built in (_hdz_acq_init)" if "_hdz_acq_init" in elf(a.eld)[2] else
                                 "none on the VSPA: host-assisted (start RUN, then hostacq) or prep --inject + run --inject-on"))
        if "_hdz_tx_slot" in elf(a.eld)[2] or TX_SEG_FORCE:
            print("TX         %s" % tx_fmt(a.eld))
        else:
            print("TX         none (RX-only build)")
    elif a.cmd == "mem":
        sys.exit(0 if mem(a) else 1)
    elif a.cmd == "records":
        if not a.out:
            ap.error("records needs --out")
        records(a)
    elif a.cmd == "run":
        run(a)
    else:
        r = {"prep": prep, "start": start, "show": show, "stop": stop, "park": park, "verify": verify,
             "rawdump": rawdump, "inject": inject, "hostacq": hostacq}[a.cmd](a)
        if a.cmd == "verify":
            sys.exit(0 if r else 1)


if __name__ == "__main__":
    main()
