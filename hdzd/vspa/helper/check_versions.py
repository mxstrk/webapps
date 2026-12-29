#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Print the __versions table of a built module and check every CRC against the given symvers files
(kernel tree Module.symvers + the fragment from the deployed modules). Exit 1 on a mismatch or a missing symbol.

  check_versions.py hdz_vspa.ko <Module.symvers> [<more.symvers> ...]
"""
import struct
import subprocess
import sys


def main():
    ko = sys.argv[1]
    ref = {}
    for sv in sys.argv[2:]:
        for l in open(sv):
            p = l.split("\t")
            ref[p[1]] = (int(p[0], 16), p[2])
    secs = subprocess.run(["aarch64-linux-gnu-readelf", "-SW", ko], capture_output=True, text=True, check=True).stdout
    sec = [l for l in secs.splitlines() if " __versions " in l][0].split("]")[1].split()
    off, size = int(sec[3], 16), int(sec[4], 16)
    d = open(ko, "rb").read()[off:off + size]
    bad = 0
    for i in range(0, len(d), 64):
        c, = struct.unpack_from("<Q", d, i)
        name = d[i + 8:i + 64].split(b"\0")[0].decode()
        want = ref.get(name)
        ok = want is not None and want[0] == (c & 0xFFFFFFFF)
        bad += not ok
        print("  %-26s 0x%08x  %s %s" % (name, c, "OK  " if ok else "BAD ", want[1] if want else "(not in symvers)"))
    print("__versions: %d entries, %d mismatches" % (len(d) // 64, bad))
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
