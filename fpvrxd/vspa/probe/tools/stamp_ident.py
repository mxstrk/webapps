#!/usr/bin/env python3
# SPDX-License-Identifier: MPL-2.0
"""Stamp a VSPA .eld with an .rfnm_ident section, the format rfnm-sdk tools/eld_ident.py documents and
la9310shiva's vspa_register checks (magic "RFNI", abi, wordsum over the stamped prefix).

Layout, the same as the shipped apm-stock.eld / apm-fdx.eld (checked with `--like`):

    [original file, with e_shoff and e_shnum patched]          <- orig_size bytes, covered by payload_csum
    [pad to 4] [ident payload, 104 bytes]                      <- at align4(orig_size)
    [.shstrtab copy + ".rfnm_ident\\0"]                         <- the old .shstrtab header points here now
    [pad to 4] [section header table, old entries + .rfnm_ident]

    stamp_ident.py in.eld out.eld --abi 1 --caps 0x10 --rank 90 --name fpv-probe [--githash H]
    stamp_ident.py --like stock.eld        print the stock image's layout (offsets) for comparison
"""
import argparse
import datetime
import struct
import sys

MAGIC = 0x52464E49
FMT = "<IIII32s24s24sII"
SHENT = 40


def align4(x):
    return (x + 3) & ~3


def wordsum(buf):
    n = len(buf) & ~3
    s = sum(struct.unpack_from("<%dI" % (n // 4), buf, 0)) if n else 0
    s += sum(buf[n:])
    return s & 0xFFFFFFFF


def shdrs(d):
    shoff, = struct.unpack_from("<I", d, 32)
    shentsize, shnum, shstrndx = struct.unpack_from("<HHH", d, 46)
    assert shentsize == SHENT, "unexpected e_shentsize %d" % shentsize
    return shoff, shnum, shstrndx, [list(struct.unpack_from("<10I", d, shoff + i * SHENT)) for i in range(shnum)]


def secname(d, sh, strsh):
    o = strsh[4] + sh[0]
    return d[o:d.index(b"\0", o)].decode()


def stamp(src, abi, caps, rank, name, githash):
    d = bytearray(src)
    if d[:4] != b"\x7fELF" or d[4] != 1 or d[5] != 1:
        sys.exit("not an ELF32 LE file")
    shoff, shnum, shstrndx, sh = shdrs(d)
    if any(secname(d, s, sh[shstrndx]) == ".rfnm_ident" for s in sh):
        sys.exit("already stamped")
    orig_size = len(d)
    ident_off = align4(orig_size)
    strtab_old = bytes(d[sh[shstrndx][4]:sh[shstrndx][4] + sh[shstrndx][5]])
    name_off = len(strtab_old)
    strtab_new = strtab_old + b".rfnm_ident\0"
    str_off = ident_off + struct.calcsize(FMT)
    new_shoff = align4(str_off + len(strtab_new))
    # the checksummed prefix = the original bytes with only e_shoff / e_shnum patched
    struct.pack_into("<I", d, 32, new_shoff)
    struct.pack_into("<H", d, 48, shnum + 1)
    csum = wordsum(d)
    bt = datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
    ident = struct.pack(FMT, MAGIC, abi, caps, rank, name.encode()[:31], githash.encode()[:23], bt.encode(),
                        csum, orig_size)
    out = d + b"\0" * (ident_off - orig_size) + ident + strtab_new
    out += b"\0" * (new_shoff - len(out))
    sh[shstrndx][4] = str_off
    sh[shstrndx][5] = len(strtab_new)
    sh.append([name_off, 1, 0, 0, ident_off, len(ident), 0, 0, 4, 0])  # SHT_PROGBITS, no flags (not loaded)
    for s in sh:
        out += struct.pack("<10I", *s)
    return bytes(out)


def like(path):
    d = open(path, "rb").read()
    shoff, shnum, shstrndx, sh = shdrs(d)
    for i, s in enumerate(sh):
        n = secname(d, s, sh[shstrndx])
        if n in (".rfnm_ident", ".shstrtab"):
            print("%-12s idx %2d type %d flags %#x off %#x size %#x align %d" % (n, i, s[1], s[2], s[4], s[5], s[8]))
    print("e_shoff %#x shnum %d size %#x" % (shoff, shnum, len(d)))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("src", nargs="?")
    ap.add_argument("dst", nargs="?")
    ap.add_argument("--abi", type=int, default=1)
    ap.add_argument("--caps", type=lambda x: int(x, 0), required=False)
    ap.add_argument("--rank", type=int, default=90)
    ap.add_argument("--name")
    ap.add_argument("--githash", default="")
    ap.add_argument("--like")
    a = ap.parse_args()
    if a.like:
        like(a.like)
        return
    if not (a.src and a.dst and a.name and a.caps is not None):
        ap.error("src, dst, --name and --caps are required")
    if a.caps & 0x7:
        sys.exit("refusing caps %#x: an app image must not claim STREAMING_BASE/DEEP_DECIM/FDX (bits 0-2), "
                 "or the planner could select it for stock sessions" % a.caps)
    out = stamp(open(a.src, "rb").read(), a.abi, a.caps, a.rank, a.name, a.githash)
    open(a.dst, "wb").write(out)
    print("stamped %s -> %s (%d -> %d bytes, caps %#x, abi %d, rank %d)" % (a.src, a.dst, len(open(a.src, "rb").read()),
                                                                          len(out), a.caps, a.abi, a.rank))


if __name__ == "__main__":
    main()
