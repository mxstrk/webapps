# SPDX-License-Identifier: MPL-2.0
"""Minimal HDZ-B symbol generator for the VSPA gates, written from ../../../SPEC.md (v0.1) §1–4, §7.

Not the host model: only what the kernel gates need (carrier sets, pilots, random 16QAM data cells, time-domain
symbols with CP at 4096 LSB RMS, optional CFO/noise), plus SM16 word helpers 
(one complex sample per uint32, LOW half = I, HIGH half = Q, both sign-magnitude Q15).
"""
import numpy as np

N, NCP, NSYM_T = 1024, 32, 1056
FFT_START = 24                                   # SPEC §8.1: window starts 8 samples inside the CP


def prbs11(n):
    r = [1] * 11; out = []
    for _ in range(n):
        b = r[10] ^ r[1]; out.append(r[10]); r = [b] + r[:10]
    return out


K_ALL = np.arange(-444, 445)
A = np.array([k for k in K_ALL if not (-8 <= k <= 3)])
C = np.array([k for k in A if k % 8 == 4])                      # 111 comb carriers (K = -4 is in the null)
R_SET = np.array([-11, -10, -9])
W = np.array(prbs11(889))


def _cont_pilots():
    taken = []
    for i in range(24):
        t = -440 + 880 * i / 23
        cand = [k for k in A if k % 8 != 4 and k not in R_SET and k not in taken]
        taken.append(min(cand, key=lambda k: (abs(k - t), k)))
    return np.array(taken)


P = _cont_pilots()


def comb_index(k):
    return (k + 444) // 8


def S(p):
    return np.array([k for k in C if comb_index(k) % 4 == p])


def D(p):
    ex = set(P) | set(S(p)) | set(R_SET)
    return np.array(sorted([k for k in A if k not in ex], reverse=True))   # K descending (SPEC cell order)


def pilot_val(k):
    return (1 - 2 * W[k + 444]) * 4 / 3


def qam16(bits):
    """bits (n,4) -> complex, SPEC §4: I=(1-2b0)(1+2b2)/sqrt10, Q=(1-2b1)(1+2b3)/sqrt10"""
    b = np.asarray(bits)
    return ((1 - 2 * b[:, 0]) * (1 + 2 * b[:, 2]) + 1j * (1 - 2 * b[:, 1]) * (1 + 2 * b[:, 3])) / np.sqrt(10)


def cells(p, rng):
    """Frequency-domain cells X[bin] (1024, natural FFT order) of one picture symbol in phase p, plus the data bits."""
    X = np.zeros(N, complex)
    d = D(p)
    bits = rng.integers(0, 2, (len(d), 4))
    X[d % N] = qam16(bits)
    for k in list(S(p)) + list(P):
        X[k % N] = pilot_val(k)
    for k in R_SET:
        X[k % N] = 1 - 2 * W[k + 444]
    return X, bits


def symbol_td(X, rms_lsb=4096.0):
    """1056 time samples (float LSB units), SPEC §1: x[n] = g sum X_K exp(j2pi K (n-32)/1024), g=1/sqrt(877)."""
    body = np.fft.ifft(X) * N / np.sqrt(877)
    return np.concatenate([body[-NCP:], body]) * rms_lsb


def stream(nsym, rng, p0=0, cfo_hz=0.0, snr_db=None, fs=27e6, rms_lsb=4096.0):
    """nsym consecutive symbols -> (int complex samples, list of (X, bits, p))."""
    xs, meta = [], []
    for s in range(nsym):
        p = (p0 + s) % 4
        X, bits = cells(p, rng)
        xs.append(symbol_td(X, rms_lsb)); meta.append((X, bits, p))
    x = np.concatenate(xs)
    if cfo_hz:
        x = x * np.exp(2j * np.pi * cfo_hz / fs * np.arange(len(x)))
    if snr_db is not None:
        sig = rms_lsb ** 2
        x = x + np.sqrt(sig / 10 ** (snr_db / 10) / 2) * (rng.standard_normal(len(x)) + 1j * rng.standard_normal(len(x)))
    xi = np.clip(np.round(x.real), -32767, 32767) + 1j * np.clip(np.round(x.imag), -32767, 32767)
    return xi, meta


# ---- SM16 words ----
def sm16_int(v):
    v = np.asarray(v, np.int64)
    return np.where(v < 0, (-v) | 0x8000, v).astype(np.uint32)


def words(xi):
    """int complex -> uint32 words, low = I"""
    return (sm16_int(np.real(xi).astype(np.int64)) | (sm16_int(np.imag(xi).astype(np.int64)) << 16)).astype(np.uint32)


def sm_to_int(h):
    h = np.asarray(h, np.int64)
    return np.where(h & 0x8000, -(h & 0x7FFF), h & 0x7FFF)


def unwords(w):
    w = np.asarray(w, np.int64)
    return sm_to_int(w & 0xFFFF) + 1j * sm_to_int((w >> 16) & 0xFFFF)


def hfx_words(y):
    """complex multiples of 2^-15 (model output) -> words; signed zero of the model is NOT kept (+0)."""
    return words(np.round(np.real(y) * 32768).astype(np.int64) + 1j * np.round(np.imag(y) * 32768).astype(np.int64))


def c_array(name, w, fmt="0x%08Xu", typ="uint32_t", per=8):
    w = list(w)
    s = "static const %s %s[%d] = {\n" % (typ, name, len(w))
    for i in range(0, len(w), per):
        s += "    " + ", ".join(fmt % int(v) for v in w[i:i + per]) + ",\n"
    return s + "};\n"


def bitrev10(i):
    return int("{:010b}".format(i)[::-1], 2)
