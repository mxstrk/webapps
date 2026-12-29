#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Write a Module.symvers fragment for the GPL exports fpv_vspa.ko imports, with the CRCs read out of the
DEPLOYED la9310rfnm.ko / la9310shiva.ko (their __kcrctab* sections), so modpost resolves the symbols and the
module's __versions carry exactly the CRCs the board checks at insmod.

  ko_symvers.py out.symvers la9310rfnm.ko:rfnm_vspa_kernel_swap la9310shiva.ko:rfnm_vspa_registry_has ...
"""
import struct
import subprocess
import sys

READELF = "aarch64-linux-gnu-readelf"


def crc(ko, sym):
    syms = subprocess.run([READELF, "-sW", ko], capture_output=True, text=True, check=True).stdout
    secs = subprocess.run([READELF, "-SW", ko], capture_output=True, text=True, check=True).stdout
    ent = [l.split() for l in syms.splitlines() if l.split()[-1:] == ["__crc_" + sym]]
    if not ent:
        sys.exit("%s: no __crc_%s (not exported, or built without CONFIG_MODVERSIONS)" % (ko, sym))
    val, shndx = int(ent[0][1], 16), int(ent[0][6])
    for l in secs.splitlines():
        if l.strip().startswith("[%2d]" % shndx) or l.strip().startswith("[%d]" % shndx):
            name, off = l.split("]")[1].split()[0], int(l.split("]")[1].split()[3], 16)
            break
    else:
        sys.exit("%s: section %d not found" % (ko, shndx))
    data = open(ko, "rb").read()
    return struct.unpack_from("<I", data, off + val)[0], name


def main():
    out = sys.argv[1]
    lines = []
    for spec in sys.argv[2:]:
        ko, sym = spec.rsplit(":", 1)
        c, sec = crc(ko, sym)
        mod = ko.rsplit("/", 1)[-1][:-3]
        kind = "EXPORT_SYMBOL_GPL" if sec.endswith("_gpl") else "EXPORT_SYMBOL"
        lines.append("0x%08x\t%s\t%s\t%s\t\n" % (c, sym, mod, kind))
        print("%-26s 0x%08x  %s (%s)" % (sym, c, ko, sec))
    open(out, "w").write("".join(lines))


if __name__ == "__main__":
    main()
