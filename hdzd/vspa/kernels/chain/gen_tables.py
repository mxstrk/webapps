#!/usr/bin/env python3
# SPDX-License-Identifier: MPL-2.0
"""Generate src/hdz_tables.h (constant tables of the TRACK chain) from the SPEC carrier sets in common/hdz_sym.py.
"""
import os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "common"))
import hdz_sym as hs

BR3 = [0, 4, 2, 6, 1, 5, 3, 7]
Q_GAIN = 1.0 / 12                     # z unit cell = 2^-7: z = x (3/32) Q, H state = 8 (4/3) A h s
T_INT = 161                           # |z| > 161 <=> |z| >= 162 > 2/sqrt(10) * 256 = 161.9
KF = int(round(0.05 / 1056 * 2 ** 32))


def bitrev(i, n):
    return int("{:0{}b}".format(i, n)[::-1], 2)


def comb_m_of_line(t, i):
    """signed comb index m of word i in comb line t (bitrev7 order: s = m mod 4 = bitrev2(t), q = bitrev5(i))"""
    s = bitrev(t, 2); q = bitrev(i, 5); mu = 4 * q + s
    return mu - 128 if mu >= 64 else mu


def sm(v):
    v = int(v)
    return (0x8000 | -v) if v < 0 else v


P = [int(k) for k in hs.P]
POSY = [hs.bitrev10(k % 1024) for k in P]
POSK = [k + 448 for k in P]
SUMK2 = float(sum(k * k for k in P))
SLOPE_K = 256.0 * 2 ** 32 / SUMK2
SLOPE_KQ = int(round(SLOPE_K / 16))
KF_R = KF - 3 * 65536            # (x KF) >> 16 = 3 x + ((x KF_R) >> 16), no 64-bit product
KN = np.zeros(64, np.int64)
KN[:24] = [k * 64 for k in P]                  # K/512 in Q15
KNW = [sm(KN[2 * i]) | (sm(KN[2 * i + 1]) << 16) for i in range(32)]
CSET = set(int(k) for k in hs.C)
SIGN = np.ones(128)
for t in range(4):
    for i in range(32):
        K = 8 * comb_m_of_line(t, i) + 4
        if K in CSET:
            SIGN[32 * t + i] = 1 - 2 * hs.W[K + 444]
SS = [(0x7FFF if s > 0 else 0xFFFF) for s in SIGN]
WI = []
for j in range(8):
    r = BR3[j]
    WI += [(4 - r) / 8, (4 + r) / 8] if r < 4 else [(12 - r) / 8, (r - 4) / 8]
WI += [0.0] * 16


# ---- model v3 tables ----
PILOT_AMP = np.float32(4.0) / np.float32(3.0)
f32u = lambda x: int(np.frombuffer(np.float32(x).tobytes(), np.uint32)[0])
CP_R = [k & 7 for k in P]                                   # r of K = 8 m' + r
CP_QI = [(k - (k & 7)) // 8 + 64 for k in P]                # Q natural index m' + 64
CP_SG = [1 - 2 * int(hs.W[k + 444]) for k in P]             # continual pilot signs
RK = int(round(2.0 ** 40 / SUMK2))
KIN = 203360
T_Q15 = 20724
CPSGN = np.zeros(64, np.float32)                            # (s, s) per lane for the real-lane multiply, 24 lanes
for i, sg in enumerate(CP_SG):
    CPSGN[2 * i: 2 * i + 2] = sg
COMBW = np.zeros((4, 64), np.float32)                       # per phase p: lane (w, w), w = float(sign / (4/3)), 0 off pilots
for p in range(4):
    t = bitrev(p, 2)
    for i in range(32):
        m = comb_m_of_line(t, i)
        K = 8 * m + 4
        c = (K + 444) // 8
        if K in CSET and K != -4 and c % 4 == p:
            w = np.float32(np.float32(1 - 2 * int(hs.W[K + 444])) / PILOT_AMP)
            COMBW[p, 2 * i: 2 * i + 2] = w
NPIL = [int(np.count_nonzero(COMBW[p]) // 2) for p in range(4)]


def header3():
    s = hs.c_array("HDZ_CPSGN", [f32u(x) for x in CPSGN]).replace("static const uint32_t HDZ_CPSGN", "static const uint32_t _VSPA_VECTOR_ALIGN HDZ_CPSGN")
    # comb weights of phase p as VCPU immediate stores (no 1 KB table in DMEM): lane (w, w), w = +-0.75f or +0
    for p in range(4):
        st = []
        for i in range(64):
            v = f32u(COMBW[p, i])
            st.append("(d)[%d] = %s;" % (i, {0: "0u", 0x3F400000: "HDZ_CW_P", 0xBF400000: "HDZ_CW_N"}[v]))
        s += "#define HDZ_COMBW%d(d) do { %s } while (0)\n" % (p, " ".join(st))
    s += "#define HDZ_CW_P 0x3F400000u   /* +1 / (4/3) */\n#define HDZ_CW_N 0xBF400000u\n"
    s += hs.c_array("HDZ_CP_K", P, "%d", "int16_t", 12)
    s += "/* continual-pilot gathers (VCPU load/store): y from Y (bitrev10), Q / c phasors by m' + 64 and r */\n"
    s += "#define HDZ_GATHER_Q(d, x) do { %s } while (0)\n" % " ".join("(d)[%d] = (x)[%d];" % (i, v) for i, v in enumerate(CP_QI))
    s += "#define HDZ_GATHER_R(d, x) do { %s } while (0)\n" % " ".join("(d)[%d] = (x)[%d];" % (i, v) for i, v in enumerate(CP_R))
    s += "#define HDZ_GATHER_QA(d, x) do { %s } while (0)   /* Q in A' order: index m' & 127 */\n" % " ".join("(d)[%d] = (x)[%d];" % (i, v ^ 64) for i, v in enumerate(CP_QI))
    for p in range(4):
        z = [i for i in range(32) if COMBW[p, 2 * i] == 0]
        s += "#define HDZ_HQZ%d(h) do { %s } while (0)   /* phase %d: comb-line lanes without a pilot -> +0 */\n" % (
            p, " ".join("(h)[%d] = 0;" % i for i in z), p)
    wi4 = []
    for j in range(8):
        wi4 += [WI[2 * j], WI[2 * j], WI[2 * j + 1], WI[2 * j + 1]]
    wi4 += [0.0] * 32
    s += hs.c_array("HDZ_WI4", [f32u(x) for x in wi4]).replace("static const uint32_t HDZ_WI4", "static const uint32_t _VSPA_VECTOR_ALIGN HDZ_WI4")
    # slope sum with literal K (shift/add on the multiplier-less VCPU): S += K_i int16(ang_i - phi)
    terms = []
    for i, k in enumerate(P):
        terms.append("HDZ_TH(a, %d, f) * (%d)" % (i, k))
    s += "#define HDZ_TH(a, i, f) ((int32_t)((uint32_t)(HDZ_SM16(((a)[(i) >> 1] >> (16 * ((i) & 1))) & 0xFFFFu) - (f) + 32768) & 0xFFFFu) - 32768)\n"
    s += "#define HDZ_SM16(h) (((h) & 0x8000u) ? -(int32_t)((h) & 0x7FFFu) : (int32_t)((h) & 0x7FFFu))\n"
    s += "#define HDZ_SLOPE_SUM(a, f) (%s)\n" % " + ".join(terms)
    s += "#define HDZ_RK %dLL         /* round(2^40 / sum K^2) */\n#define HDZ_KIN %d\n#define HDZ_KIN_R %d       /* KIN - 3 2^16 */\n" % (RK, KIN, KIN - 3 * 65536)
    s += "#define HDZ_TQ 0x%08Xu   /* 16QAM |z| threshold 20724 (model v3), both halves */\n" % (T_Q15 | T_Q15 << 16)
    return s


def header():
    f32 = lambda x: "%.9ef" % x
    s = "// SPDX-License-Identifier: MPL-2.0\n// generated by chain/gen_tables.py from common/hdz_sym.py (SPEC carrier sets) -- do not edit\n"
    s += "#ifndef HDZ_TABLES_H\n#define HDZ_TABLES_H\n#include <stdint.h>\n#include \"vspa.h\"\n"
    s += hs.c_array("HDZ_CP_POSY", POSY, "%d", "uint16_t", 12)
    s += hs.c_array("HDZ_CP_POSK", POSK, "%d", "uint16_t", 12)
    s += hs.c_array("HDZ_KN", KNW).replace("static const uint32_t HDZ_KN", "static const uint32_t _VSPA_VECTOR_ALIGN HDZ_KN")
    s += hs.c_array("HDZ_SS", SS).replace("static const uint32_t HDZ_SS", "static const uint32_t _VSPA_VECTOR_ALIGN HDZ_SS")
    s += "static const float _VSPA_VECTOR_ALIGN HDZ_WI[32] = {%s};\n" % ", ".join(f32(x) for x in WI)
    s += "/* the 24-word continual-pilot gathers, unrolled with constant offsets (VCPU load/store only) */\n"
    s += "#define HDZ_GATHER_Y(d, x) do { %s } while (0)\n" % " ".join("(d)[%d] = (x)[%d];" % (i, v) for i, v in enumerate(POSY))
    s += "#define HDZ_GATHER_K(d, x) do { %s } while (0)\n" % " ".join("(d)[%d] = (x)[%d];" % (i, v) for i, v in enumerate(POSK))
    s += "#define HDZ_SLOPE_KQ %d   /* round(256 2^32 / sum K^2 / 16): slope = (mant16 KQ) 2^(e - 138) */\n" % SLOPE_KQ
    s += "#define HDZ_SLOPE_K %s   /* 256 2^32 / sum K^2 (continual pilots) */\n" % f32(SLOPE_K)
    s += "#define HDZ_KF %d          /* 0.05 / 1056 2^32 */\n#define HDZ_KF_R %d\n" % (KF, KF_R)
    s += "#define HDZ_T2 0x%08Xu   /* 16QAM |z| threshold, both halves */\n" % (T_INT | (T_INT << 16))
    return s + header3() + "#endif\n"


if __name__ == "__main__":
    open(os.path.join(HERE, "src", "hdz_tables.h"), "w").write(header())
    print("hdz_tables.h written; sum K^2 = %d, RK %d, comb pilots per phase %s" % (SUMK2, RK, NPIL))
