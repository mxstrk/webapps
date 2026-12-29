#!/usr/bin/env python3
# SPDX-License-Identifier: MPL-2.0
"""Generate src/hdz_stream.sx: straight-line, software-pipelined AU kernels of the TRACK chain (one DMEM line per
3 bundles, the OpA load/store slot is the limit), scheduled by the ISS timing rules of fsvspacc's simulator:
ld.laddr -> ld.normal 3 bundles (single landing register: commit before the next line lands), rd -> op 2,
op -> wr exactly 4, wr -> st >= 1, VRArange1 end inclusive and never beside a load/store, set.* acts from the next bundle, <= 1 set beside a load/store.

  hdz_interp_sx(G, ext, w)   G (32 lines, bitrev10) from ext = [gp-lines | gc | gn-lines] (12 lines, see hdz_chain.c),
                             block j = w[2j] A + w[2j+1] B, A/B = ext lines 0-3/4-7 (r < 4) or 4-7/8-11 (r >= 4).
                             The prologue fills ext lines 1-3 and 8-10 from gc (gp/gn lines that are plain gc lines).
  hdz_eq_sx(z, y, g)         z = y .* g, 32 lines (z may equal y).
"""
import os
HERE = os.path.dirname(os.path.abspath(__file__))
VR, VRH = 64, 32


class Sched:
    def __init__(self):
        self.b = {}

    def add(self, c, slot, txt):
        d = self.b.setdefault(c, {"A": [], "N": [], "rd": [], "op": [], "wr": [], "set": []})
        if slot in ("A", "N", "op", "wr") and d[slot]:
            raise SystemExit("slot clash %s at %d: %s / %s" % (slot, c, d[slot], txt))
        d[slot].append(txt)
        if (d["A"] and len(d["set"]) > 1) or len(d["set"]) > 2:
            raise SystemExit("too many sets at %d: %s" % (c, d))

    def ok(self, c, slot):
        d = self.b.get(c, {"A": [], "N": [], "rd": [], "op": [], "wr": [], "set": []})
        if slot in ("A", "N", "op", "wr"):
            if d[slot]:
                return False
            if slot == "A" and len(d["set"]) > 1:
                return False
            return True
        if slot == "set":
            return len(d["set"]) < (1 if d["A"] else 2)
        return True

    def place(self, c, slot, txt, last=None):
        """first bundle >= c (and <= last if given) where slot is free; returns it"""
        while not self.ok(c, slot):
            c += 1
            if last is not None and c > last:
                raise SystemExit("cannot place %s (%s) by %d" % (txt, slot, last))
        self.add(c, slot, txt)
        return c

    def emit(self):
        out = []
        for c in range(max(self.b) + 1):
            d = self.b.get(c)
            parts = [] if d is None else d["A"] + d["N"] + d["rd"] + d["op"] + d["wr"] + d["set"]
            out.append("    " + ("; ".join(parts) + ";" if parts else "nop;") + "    // %d" % c)
        return "\n".join(out)


def prologue(sets):
    return "\n".join("    %s;" % s for s in sets)


def interp():
    s = Sched()
    # prologue (sequential): weights -> R7; gc lines 0..3 -> R0..R3; ext lines 1,2,3 <- gc2,gc0,gc1; 8,9,10 <- gc2,gc3,gc1
    pro = ["set.VRAincr 0, 0, 0, 0, 0", "add a3, a1, %d" % (4 * VR), "add a4, a1, %d" % VR, "add a5, a1, %d" % (8 * VR)]
    c = 0
    s.add(c, "A", "ld.laddr [a2]+0")
    for k in range(4):
        s.add(c + 1 + k, "A", "ld.laddr [a3]+1")
    s.add(c + 3, "N", "ld.normal R7")
    for k in range(4):
        s.add(c + 4 + k, "N", "ld.normal R%d" % k)
    # stores: [a4] lines 1,2,3 <- R2, R0, R1 ; [a5] lines 8,9,10 <- R2, R3, R1
    seq = [("a4", 2), ("a4", 0), ("a4", 1), ("a5", 2), ("a5", 3), ("a5", 1)]
    c0 = 9
    for k, (ar, r) in enumerate(seq):
        s.add(c0 + 2 * k - 1, "set", "set.VRAptr rSt, %d" % r)
        s.add(c0 + 2 * k, "A", "st.laddr [%s]+1" % ar)
    # modes + pointers for the stream
    t = c0 + 2 * len(seq)
    for k, st in enumerate(["set.prec single, half_fixed, half_fixed, single, half_fixed",
                            "set.Smode S0hword, S1straight, S2zeros",
                            "set.VRAincr rS1, %d" % VR, "set.VRArange1 rS1, 0, %d" % (3 * VR),
                            "set.VRAptr rS1, 0", "set.VRAincr rV, %d" % VR, "set.VRArange1 rV, %d, %d" % (4 * VR, 5 * VR),
                            "set.VRAptr rV, %d" % (4 * VR), "set.VRAincr rSt, 1", "set.VRArange1 rSt, 4, 5",
                            "set.VRAptr rSt, 4", "set.VRAincr rS0, 2", "mv a3, a1", "add a4, a1, %d" % (4 * VR)]):
        s.add(t + k, "set" if st.startswith("set") else "A", st)
    T = t + 14 + 2
    for i in range(32):
        j = i // 4
        b = T + 3 * i
        last_odd = (j % 2 == 1 and i % 4 == 3)
        s.add(b, "A", "ld.laddr [a3]%s" % ("-7" if last_odd else "+1"))
        s.add(b + 1, "A", "ld.laddr [a4]%s" % ("-7" if last_odd else "+1"))
        s.add(b + 3, "N", "ld.normal R%d" % (0 if i % 2 == 0 else 2))
        s.add(b + 4, "N", "ld.normal R%d" % (1 if i % 2 == 0 else 3))
        # weights of block j: rS0 -> w[2j] (halfword 4j of R7), the rd increments it to w[2j+1]
        s.add(b + 4, "set", "set.VRAptr rS0, %d" % (7 * VR + 4 * j))
        s.add(b + 5, "rd", "rd S0"); s.add(b + 5, "rd", "rd S1"); s.add(b + 5, "rd", "rd S2")
        s.add(b + 6, "rd", "rd S0"); s.add(b + 6, "rd", "rd S1")
        s.add(b + 7, "op", "rmad")
        s.add(b + 8, "op", "rmac")
        s.add(b + 12, "wr", "wr.straight")
        s.add(b + 14, "A", "st.laddr [a0]+1")
    end = max(s.b) + 1
    s.add(end, "set", "set.VRAincr 0, 0, 0, 0, 0")
    return pro, s


def eq():
    s = Sched()
    pro = ["set.VRAincr 0, 0, 0, 0, 0"]
    t = 0
    for k, st in enumerate(["set.prec half_fixed, half_fixed, half_fixed, single, half_fixed",
                            "set.Smode S0hlinecplx, S1hlinecplx, S2zeros",
                            "set.VRAincr rS0, %d" % VRH, "set.VRArange1 rS0, 0, %d" % (2 * VR - VRH), "set.VRAptr rS0, 0",
                            "set.VRAincr rS1, %d" % VRH, "set.VRArange1 rS1, %d, %d" % (2 * VR, 4 * VR - VRH), "set.VRAptr rS1, %d" % (2 * VR),
                            "set.VRAincr rV, %d" % VRH, "set.VRArange1 rV, %d, %d" % (4 * VR, 6 * VR - VRH), "set.VRAptr rV, %d" % (4 * VR),
                            "set.VRAincr rSt, 1", "set.VRArange1 rSt, 4, 5", "set.VRAptr rSt, 4"]):
        s.add(t + k, "set", st)
    T = 16
    for i in range(32):
        b = T + 3 * i
        s.add(b, "A", "ld.laddr [a1]+1")
        s.add(b + 1, "A", "ld.laddr [a2]+1")
        s.add(b + 3, "N", "ld.normal R%d" % (0 if i % 2 == 0 else 1))
        s.add(b + 4, "N", "ld.normal R%d" % (2 if i % 2 == 0 else 3))
        s.add(b + 5, "rd", "rd S0"); s.add(b + 5, "rd", "rd S1"); s.add(b + 5, "rd", "rd S2")
        s.add(b + 6, "rd", "rd S0"); s.add(b + 6, "rd", "rd S1"); s.add(b + 6, "rd", "rd S2")
        s.add(b + 7, "op", "cmad")
        s.add(b + 8, "op", "cmad")
        s.add(b + 11, "wr", "wr.hlinecplx")
        s.add(b + 12, "wr", "wr.hlinecplx")
        s.add(b + 14, "A", "st.laddr [a0]+1")
    end = max(s.b) + 1
    s.add(end, "set", "set.VRAincr 0, 0, 0, 0, 0")
    return pro, s


def cint(x=None):
    """Stage 2: per comb line l (bitrev7 lines of 32), gp/gc/gn = q15(conj(Q_l) x src) (Qc = conj Q exactly, r_mixer) for src = gp: [P0 hq2 hq0 hq1][l],
    gc: hq_l, gn: [hq2 hq3 hq1 P3][l], written as pair lines PLa[l] = [gp h0 | gc h0], [gp h1 | gc h1] and
    PLb[l] = [gc h0 | gn h0], [gc h1 | gn h1] (h = half line, 16 complex). Stage 3: output line i = 4j + l,
    r = bitrev3(j): (A | B) = PLa (r < 4) or PLb (r >= 4), G = q15(cwb B + cwa A) with complex single broadcast
    weights at R7 halfword 8j (cwa) and 8j + 4 (cwb); with the pair layout rS1 walks linearly.
    x = 0 / 1: one pass of the two-pass form (VCPU DMEM: 8 pair lines instead of 16): stage 2 makes only PLa (x = 0)
    or PLb (x = 1) into a5 lines 0-7, stage 3 only the output lines of j with r < 4 (j even) or r >= 4 (j odd);
    a0 = h line 0 (x = 0) or line 4 (x = 1), output lines in groups of 4 with a stride of 8. Same arithmetic per value."""
    s = Sched()
    pro = ["set.VRAincr 0, 0, 0, 0, 0", "add a6, a1, %d" % (4 * VR), "add a7, a1, %d" % (2 * VR),
           "add a9, a5, %d" % (8 * VR), "mv a8, a5"]
    t = 0
    for st in ["set.prec half_fixed, half_fixed, half_fixed, single, half_fixed",
               "set.Smode S0conj, S0hlinecplx, S1hlinecplx, S2zeros", "set.VRAincr rV, %d" % VRH,
               "set.VRArange1 rV, %d, %d" % (4 * VR, (8 if x is None else 6) * VR - VRH), "set.VRAptr rV, %d" % (4 * VR)]:
        s.add(t, "set", st); t += 1
    # source line order: gp a6 (start P0 = hq+4): 4 -> 2 -> 0 -> 1 ; gn a7 (start hq+2): 2 -> 3 -> 1 -> 5
    gp_inc = [-2, -2, 1, 0]
    gn_inc = [1, -2, 4, 0]
    b = t + 2
    for l in range(4):
        s.add(b + 0, "A", "ld.laddr [a6]%+d" % gp_inc[l])
        s.add(b + 1, "A", "ld.laddr [a1]+1")
        s.add(b + 2, "A", "ld.laddr [a7]%+d" % gn_inc[l])
        s.add(b + 3, "A", "ld.laddr [a3]+1")
        for k in range(4):
            s.add(b + 3 + k, "N", "ld.normal R%d" % k)
        # rd order -> wr targets R4 lo/hi, R5 lo/hi, R6 lo/hi, R7 lo/hi (rV linear)
        seq = [(0, 0), (1, 0), (0, 1), (1, 1), (1, 0), (2, 0), (1, 1), (2, 1)]
        if x is not None:
            seq = seq[4 * x: 4 * x + 4]
        r0 = b + 8
        prev1 = None
        for k, (src, h) in enumerate(seq):
            c = r0 + k
            s.add(c - 1, "set", "set.VRAptr rS1, %d" % (src * VR + h * VRH))
            p0 = 3 * VR + h * VRH
            if p0 != prev1:
                s.add(c - 1, "set", "set.VRAptr rS0, %d" % p0)
                prev1 = p0
            s.add(c, "rd", "rd S0"); s.add(c, "rd", "rd S1"); s.add(c, "rd", "rd S2")
            s.add(c + 2, "op", "cmad")
            s.add(c + 6, "wr", "wr.hlinecplx")
        # stores: R4 after wr at r0+7, R5 r0+9, R6 r0+11, R7 r0+13
        lastst = 0
        for k, (reg, ar) in enumerate([(4, "a8"), (5, "a8"), (6, "a9"), (7, "a9")] if x is None else [(4, "a8"), (5, "a8")]):
            c = r0 + 8 + 2 * k
            c = s.place(c, "set", "set.VRAptr rSt, %d" % reg)
            lastst = s.place(c + 1, "A", "st.laddr [%s]+1" % ar)
        b = r0 + 6        # next l: loads at r0+6.. (R0..R3 land at r0+9.. after this l's last rd of R0 at r0+2 ...)
        # ... but R1/R2/R3 are read until r0+7 and the stores need the A slot: start after the last store
        b = lastst + 1
    end2 = max(s.b) + 1
    # stage 3
    t = end2
    for st in ["set.prec single, half_fixed, single, single, half_fixed", "set.Smode S0word, S1hlinecplx, S2zeros",
               "set.VRAincr rS1, %d" % VRH, "set.VRArange1 rS1, 0, %d" % (4 * VR - VRH), "set.VRAptr rS1, 0",
               "set.VRAincr rV, %d" % VRH, "set.VRArange1 rV, %d, %d" % (4 * VR, 6 * VR - VRH),
               "set.VRAptr rV, %d" % (4 * VR), "set.VRAincr rSt, 1", "set.VRArange1 rSt, 4, 5", "set.VRAptr rSt, 4"]:
        s.place(t, "set", st); t += 1
    s.place(t, "A", "ld.laddr [a4]+0"); s.add(t + 3, "N", "ld.normal R7")
    s.place(t + 1, "A", "mv a8, a5"); s.place(t + 2, "A", "add a9, a5, %d" % (8 * VR))
    T = t + 6
    BR3 = [0, 4, 2, 6, 1, 5, 3, 7]
    seen = {0: 0, 1: 0}
    order = [(i // 4, i % 4) for i in range(32)] if x is None else \
        [(j, l) for j in range(8) if (BR3[j] >= 4) == bool(x) for l in range(4)]
    for i, (j, l) in enumerate(order):
        xx = 0 if BR3[j] < 4 else 1
        ar = "a8" if (xx == 0 or x is not None) else "a9"
        bb = T + 4 * i
        s.add(bb, "A", "ld.laddr [%s]+1" % ar)
        s.add(bb + 1, "A", "ld.laddr [%s]%s" % (ar, "-7" if l == 3 else "+1"))
        e = i % 2
        s.add(bb + 3, "N", "ld.normal R%d" % (2 * e))
        s.add(bb + 4, "N", "ld.normal R%d" % (2 * e + 1))
        for k in range(4):        # rd: A h0 (wa), B h0 (wb), A h1 (wa), B h1 (wb)
            c = bb + 5 + k
            s.add(c - 1, "set", "set.VRAptr rS0, %d" % (7 * VR + 8 * j + (4 if k % 2 else 0)))
            s.add(c, "rd", "rd S0"); s.add(c, "rd", "rd S1")
            if k % 2 == 0:
                s.add(c, "rd", "rd S2")
            s.add(c + 2, "op", "cmac" if k % 2 else "cmad")
            if k % 2:
                s.add(c + 6, "wr", "wr.hlinecplx")
        s.place(bb + 15, "A", "st.laddr [a0]+%d" % (5 if (x is not None and l == 3) else 1))
    end = max(s.b) + 1
    s.add(end, "set", "set.VRAincr 0, 0, 0, 0, 0")
    return pro, s


def ymul8(n=8):
    """z (hfx) = y (hfx) .* g (complex single, 2 lines per line), 8 lines; operand order of the model's
    q15(smad(y, g, 0)); setup of NXP chp_chf_csp_vmult (S0 hfx step half a register, S1 single step one register)"""
    s = Sched()
    pro = ["set.VRAincr 0, 0, 0, 0, 0"]
    t = 0
    for st in ["set.prec half_fixed, single, half_fixed, single, half_fixed", "set.Smode S0hlinecplx, S1hlinecplx, S2zeros",
               "set.VRAincr rS0, %d" % VRH, "set.VRArange1 rS0, 0, %d" % (2 * VR - VRH), "set.VRAptr rS0, 0",
               "set.VRAincr rS1, %d" % VR, "set.VRArange1 rS1, %d, %d" % (2 * VR, 5 * VR), "set.VRAptr rS1, %d" % (2 * VR),
               "set.VRAincr rV, %d" % VRH, "set.VRArange1 rV, %d, %d" % (6 * VR, 8 * VR - VRH), "set.VRAptr rV, %d" % (6 * VR),
               "set.VRAincr rSt, 1", "set.VRArange1 rSt, 6, 7", "set.VRAptr rSt, 6"]:
        s.add(t, "set", st); t += 1
    T = t + 2
    for i in range(n):
        b = T + 4 * i
        e = i % 2
        s.add(b, "A", "ld.laddr [a1]+1")
        s.add(b + 1, "A", "ld.laddr [a2]+1")
        s.add(b + 2, "A", "ld.laddr [a2]+1")
        s.add(b + 3, "N", "ld.normal R%d" % e)
        s.add(b + 4, "N", "ld.normal R%d" % (2 + 2 * e))
        s.add(b + 5, "N", "ld.normal R%d" % (3 + 2 * e))
        for k in range(2):
            c = b + 6 + k
            s.add(c, "rd", "rd S0"); s.add(c, "rd", "rd S1"); s.add(c, "rd", "rd S2")
            s.add(c + 2, "op", "cmad")
            s.add(c + 6, "wr", "wr.hlinecplx")
        s.add(b + 15, "A", "st.laddr [a0]+1")
    end = max(s.b) + 1
    s.add(end, "set", "set.VRAincr 0, 0, 0, 0, 0")
    return pro, s


def fn(name, pro, s, doc):
    return """
    .global _%(n)s
    .type _%(n)s, @function
    .size _%(n)s, _%(n)s_end - _%(n)s
// %(d)s
_%(n)s:
%(p)s
%(b)s
    rts
    fnop
    fnop
_%(n)s_end:
""" % {"n": name, "d": doc, "p": prologue(pro), "b": s.emit()}


if __name__ == "__main__":
    hdr = "// SPDX-License-Identifier: MPL-2.0\n// generated by chain/gen_sx.py -- do not edit\n" + \
          "\n".join("// " + l for l in __doc__.strip().splitlines()) + "\n    .section .text\n"
    ip, isch = interp()
    ep, esch = eq()
    cp, csch = cint()
    yp, ysch = ymul8()
    cap, casch = cint(0)
    cbp, cbsch = cint(1)
    open(os.path.join(HERE, "src", "hdz_stream.sx"), "w").write(
        hdr + fn("hdz_interp_sx", ip, isch, "a0 = G out, a1 = ext (12 lines), a2 = weights line (16 single)") +
        fn("hdz_eq_sx", ep, esch, "a0 = z out, a1 = y, a2 = g (32 lines each)") +
        fn("hdz_cint_sx", cp, csch, "a0 = h out (32 lines), a1 = [hq0..3 P0 P3] (6 lines), a3 = Qc bitrev7 (4 lines), "
           "a4 = weights line (16 complex single), a5 = pair-line scratch (16 lines); a3 = Q (not Qc), bitrev7") +
        fn("hdz_ymul8_sx", yp, ysch, "a0 = z out, a1 = y, a2 = g single (16 lines); 8 output lines") +
        fn("hdz_cinta_sx", cap, casch, "two-pass cint, pass a (PLa, j even): a0 = h, a1 = [hq0..3 P0 P3], a3 = Q bitrev7, "
           "a4 = weights line, a5 = pair-line scratch (8 lines)") +
        fn("hdz_cintb_sx", cbp, cbsch, "two-pass cint, pass b (PLb, j odd): a0 = h + 4 lines, else as pass a"))
    print("cint %d bundles, ymul8 %d bundles" % (max(csch.b) + 1 + len(cp), max(ysch.b) + 1 + len(yp)))
    print("hdz_stream.sx: interp %d bundles, eq %d bundles" % (max(isch.b) + 1 + len(ip), max(esch.b) + 1 + len(ep)))
