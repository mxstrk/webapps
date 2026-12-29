#!/usr/bin/env python3
# SPDX-License-Identifier: MPL-2.0
"""Rate-conversion filters for the HDZ-B receiver (27 MS/s OFDM clock) (SPEC.md §7, §10).

Designs (all real, linear-phase FIRs; complex samples x real taps):

  hb54   ÷2   54 -> 27 MS/s   32 taps, float32, for vendor decimator_2x_x32hf   (plan A, DCS 108)
  ip54   ×2   27 -> 54 MS/s   32 taps, float32, TX playback interpolator          (plan A, DCS 108)
  r27_40 ×27/40   40    -> 27  polyphase, 27 phases   (fallback F1: DCS 160, ADC 80, vendor ÷2 first)
  r75_128 ×75/128 46.08 -> 27  polyphase, 75 phases   (DCS 184.32, ADC 92.16, vendor ÷2 first)
  r225_256 ×225/256 30.72 -> 27 polyphase, 225 phases (DCS 122.88, ADC 61.44, vendor ÷2 first)
  d3_81  ÷3   81 -> 27 MS/s   plain FIR decimator   (DCS 162, ADC 81)

Requirement for every RX design (HDZ-B occupies ±11.71 MHz, SPEC §1):
  passband |f| <= 11.8 MHz, ripple target <= 0.2 dB p-p (the equaliser removes slow ripple anyway);
  every input frequency that folds onto the passband (|f - k*27 MHz| <= 11.8, k != 0) is a stopband:
  for the output rate 27 MS/s that is |f| >= 15.2 MHz up to the input Nyquist. Target >= 50 dB.

Verification: a random 16QAM HDZ-B-shaped OFDM signal (N=1024, CP 32, 877 carriers) is generated at
27 MS/s, brought to the input rate with a long reference filter (resample_poly, Kaiser beta 14),
plus out-of-band white noise at the input rate (the part that must be rejected), then run through the
design; MER is measured per carrier after a per-carrier least-squares channel (what the receiver's
equaliser does). Coefficients are quantised as the kernel would hold them (float32 for the vendor
kernels, Q15 int16 for the polyphase tables).

Cycle estimates (printed):
  - pessimistic: 0.539 cycles per complex MAC (ISS, ai-telco-vspa cost.py) per tap, as asked;
  - generic real-tap: 0.27 cycles per tap (complex sample x real coefficient = half a complex MAC);
  - vendor-class vector rate: 416 cycles per 512 input samples for decimator_4x_x32hf (silicon ✅),
    i.e. 12 288 tap-ops / 416 cycles ≈ 30 tap-ops per cycle (two cascaded /2 stages of 32 taps).

    gen_resampler.py [--out build] [--quick]
Writes <out>/resampler_report.json and <out>/hdz_rate_taps.h. numpy + scipy only.
"""
import argparse
import json
import os

import numpy as np
from scipy import signal

FS = 27e6
N_FFT, N_CP = 1024, 32
PASS = 11.8e6
STOP = FS - PASS            # 15.2 MHz: lowest input frequency that folds onto the passband
HERE = os.path.dirname(os.path.abspath(__file__))
SYM_OUT = N_FFT + N_CP      # 1056 output samples per OFDM symbol

# cost model constants (see docstring)
CYC_CMAC = 0.539            # 🧪 ISS, complex x complex MAC
CYC_RTAP = 0.27             # real-coefficient tap on a complex sample (half a cMAC)
VEC_TAPOPS_PER_CYC = 12288 / 416   # ✅ vendor decimator_4x_x32hf on silicon
PUMP_CYC_PER_IN = (648 - 416) / 512  # ✅ C pump overhead per input sample (same source)
DIV2_PER_IN = 0.81 / 1.5    # vendor /2 alone [estimate]: the /4 kernel runs 1.5 N stage-inputs per N inputs


# ---------------------------------------------------------------- signal model
def active_carriers():
    k = np.arange(-444, 445)
    return k[(k < -8) | (k > 3)]          # 877 carriers, SPEC §2 set A


def hdz_signal(nsym, rng):
    """nsym random-16QAM OFDM symbols at 27 MS/s; returns (time signal, cells[nsym, 877])."""
    K = active_carriers()
    lv = np.array([-3, -1, 1, 3]) / np.sqrt(10)
    cells = lv[rng.integers(0, 4, (nsym, K.size))] + 1j * lv[rng.integers(0, 4, (nsym, K.size))]
    X = np.zeros((nsym, N_FFT), complex)
    X[:, K % N_FFT] = cells
    x = np.fft.ifft(X, axis=1) * N_FFT / np.sqrt(K.size)
    x = np.concatenate([x[:, -N_CP:], x], axis=1).reshape(-1)
    return x, cells


def mer_db(y, cells, nsym):
    """Align y (27 MS/s) to the symbol grid by brute force, LS channel per carrier, MER in dB."""
    K = active_carriers()
    best = None
    for d in range(0, 400):
        seg = y[d:d + nsym * SYM_OUT]
        if seg.size < nsym * SYM_OUT:
            break
        Y = np.fft.fft(seg.reshape(nsym, SYM_OUT)[:, N_CP // 2:N_CP // 2 + N_FFT], axis=1)
        # start the FFT window in the middle of the CP: tolerates a fractional delay of either sign
        Y = Y[:, K % N_FFT] * np.sqrt(K.size) / N_FFT
        H = np.sum(Y * np.conj(cells), 0) / np.sum(np.abs(cells) ** 2, 0)
        err = Y - H * cells
        m = 10 * np.log10(np.sum(np.abs(H * cells) ** 2) / np.sum(np.abs(err) ** 2))
        if best is None or m > best[0]:
            best = (m, d, H)
    m, d, H = best
    mag = 20 * np.log10(np.abs(H) / np.mean(np.abs(H)))
    return float(m), int(d), float(mag.max() - mag.min())


def to_rate(x27, L, M):
    """27 MS/s -> 27*M/L with a long, high-quality reference filter (not the thing under test)."""
    return signal.resample_poly(x27, M, L, window=("kaiser", 14.0))


def add_oob_noise(x, fs, level_db):
    """White noise at the input rate, notched out of |f| < STOP-0.3 MHz: only what the filter must reject."""
    rng = np.random.default_rng(7)
    n = (rng.standard_normal(x.size) + 1j * rng.standard_normal(x.size)) / np.sqrt(2)
    Nf = np.fft.fft(n)
    f = np.fft.fftfreq(n.size, 1 / fs)
    Nf[np.abs(f) < STOP - 0.3e6] = 0
    n = np.fft.ifft(Nf)
    n *= np.sqrt(np.mean(np.abs(x) ** 2) / np.mean(np.abs(n) ** 2)) * 10 ** (level_db / 20)
    return x + n


# ---------------------------------------------------------------- response helpers
def resp_db(h, f, fs):
    w, H = signal.freqz(h, worN=np.atleast_1d(f), fs=fs)
    return 20 * np.log10(np.abs(H) + 1e-15)


def rx_metrics(h, fs_proto, fs_in, gain):
    """Passband ripple and worst alias rejection of a (prototype) filter at fs_proto whose input is fs_in."""
    fp = np.linspace(0, PASS, 400)
    gp = resp_db(h, fp, fs_proto) - 20 * np.log10(gain)
    fs_ = np.linspace(STOP, fs_in / 2, 2000)
    gs = resp_db(h, fs_, fs_proto) - 20 * np.log10(gain)
    return dict(pass_ripple_db=float(gp.max() - gp.min()), pass_edge_db=float(gp[-1]),
                stop_rejection_db=float(-gs.max()), stop_from_mhz=STOP / 1e6)


# ---------------------------------------------------------------- designs
def design_halfrate(ntaps, fs_in, weight=4.0):
    """32-tap real FIR for the vendor /2 kernel (or x2 interpolator) at fs_in = 54 MS/s."""
    h = signal.remez(ntaps, [0, PASS, STOP, fs_in / 2],
                     [1, 0], weight=[1, weight], fs=fs_in)
    h = (h + h[::-1]) / 2
    h = h / h.sum()
    return h.astype(np.float32)


def design_polyphase(L, M, fs_in, atten_db=50.0):
    """Prototype at L*fs_in, Kaiser window sized by kaiserord for atten_db over the transition
    PASS..STOP; cutoff in its middle. Returns taps per phase T (prototype padded to L*T)."""
    fs_p = L * fs_in
    N, beta = signal.kaiserord(atten_db, (STOP - PASS) / (fs_p / 2))
    T = int(np.ceil(N / L))
    fc = (PASS + STOP) / 2
    h = signal.firwin(L * T, fc, window=("kaiser", beta), fs=fs_p) * L
    q = np.round(h / np.max(np.abs(h)) * 32767)          # Q15 table, per-table scale
    scale = np.max(np.abs(h)) / 32767
    return T, beta, q.astype(np.int16), scale, fs_p


def design_d3(ntaps, fs_in, weight=4.0):
    h = signal.remez(ntaps, [0, PASS, STOP, fs_in / 2], [1, 0], weight=[1, weight], fs=fs_in)
    h = (h + h[::-1]) / 2
    return (h / h.sum()).astype(np.float32)


# ---------------------------------------------------------------- run
def run(out, quick):
    rng = np.random.default_rng(1)
    nsym = 24 if quick else 60
    x27, cells = hdz_signal(nsym + 4, rng)
    cells = cells[2:2 + nsym]       # skip filter transients at both ends
    report = {"pass_mhz": PASS / 1e6, "stop_from_mhz": STOP / 1e6, "symbols": nsym, "designs": {}}
    hdr = ["/* generated by hdz/tools/gen_resampler.py - do not edit */", "#pragma once", "#include <stdint.h>", ""]

    def mer_after(y27):
        # drop the first 2 symbols worth of samples (transient) before alignment
        return mer_db(y27[2 * SYM_OUT - 200:], cells, nsym)

    # baseline: the reference conversion chain alone (to 54 and back with the long filter)
    base = mer_after(signal.resample_poly(to_rate(x27, 1, 2), 1, 2, window=("kaiser", 14.0)))
    report["reference_chain_mer_db"] = base[0]

    # --- hb54 (÷2 54->27) for decimator_2x_x32hf
    h = design_halfrate(32, 54e6)
    met = rx_metrics(h.astype(float), 54e6, 54e6, 1.0)
    x54 = add_oob_noise(to_rate(x27, 1, 2), 54e6, 0.0)
    y = signal.lfilter(h.astype(float), 1, x54)[::2]
    m = mer_after(y)
    report["designs"]["hb54"] = dict(kind="÷2 vendor decimator_2x_x32hf", fs_in_mhz=54, taps=32, **met,
                                     mer_db_oob_noise_0db=m[0], eq_ripple_db=m[2],
                                     cycles_per_symbol_est=dict(
                                         vendor_scaled=round(SYM_OUT * 2 * (DIV2_PER_IN + PUMP_CYC_PER_IN)),
                                         upper_bound_0p81=round(SYM_OUT * 2 * (0.81 + PUMP_CYC_PER_IN)),
                                         generic_real_tap=round(SYM_OUT * 32 * CYC_RTAP)))
    hdr.append("/* hb54: /2 54 -> 27 MS/s, 32 taps float32 (decimator_2x_x32hf DECIM_FLT_BUFF), symmetric */")
    hdr.append("static const float hdz_hb54_taps[32] = {" + ", ".join("%.9ef" % v for v in h) + "};")
    hdr.append("")

    # --- ip54 (×2 27->54) TX: same requirement mirrored (images at 27 +- 11.8 must be rejected)
    hi = design_halfrate(32, 54e6)
    up = np.zeros(x27.size * 2, complex)
    up[::2] = x27
    y54 = signal.lfilter(2 * hi.astype(float), 1, up)
    Yf = np.fft.fft(y54[4096:4096 + 2 ** 15] * np.hanning(2 ** 15))
    f = np.fft.fftfreq(2 ** 15, 1 / 54e6)
    inb = np.mean(np.abs(Yf[np.abs(f) < 11e6]) ** 2)
    img = np.max(np.abs(Yf[(np.abs(f) > STOP + 0.2e6)]) ** 2)
    report["designs"]["ip54"] = dict(kind="×2 TX interpolator, 32 taps float32", fs_out_mhz=54,
                                     image_rejection_db=float(10 * np.log10(inb / img)),
                                     note="same taps as hb54 (x2 gain); DAC at 54 MSps (tx_dcs=1 at DCS 108)",
                                     cycles_per_symbol_est=dict(
                                         vendor_comment_0p25_per_out=round(2 * SYM_OUT * 0.25),
                                         upper_bound_0p81=round(2 * SYM_OUT * 0.81)))

    # --- polyphase fractional designs
    for name, L, M, fs_in in (("r27_40", 27, 40, 40e6),
                              ("r75_128", 75, 128, 46.08e6),
                              ("r225_256", 225, 256, 30.72e6)):
        T, beta, q, sc, fs_p = design_polyphase(L, M, fs_in)
        hq = q.astype(float) * sc
        met = rx_metrics(hq, fs_p, fs_in, L)
        xin = to_rate(x27, L, M)
        xin = add_oob_noise(xin, fs_in, 0.0)
        y = signal.upfirdn(hq, xin, L, M)
        m = mer_after(y)
        pre_in = 2 * SYM_OUT * M / L     # ADC samples per symbol before the vendor /2
        report["designs"][name] = dict(
            kind="polyphase ×%d/%d after vendor ÷2" % (L, M), fs_in_mhz=fs_in / 1e6, phases=L,
            taps_per_phase=T, kaiser_beta=round(float(beta), 3), prototype_taps=L * T, table_bytes_q15=2 * L * T, **met,
            mer_db_oob_noise_0db=m[0], eq_ripple_db=m[2],
            inputs_per_symbol=round(SYM_OUT * M / L, 2),
            cycles_per_symbol_est=dict(
                resampler_pessimistic_0p539=round(SYM_OUT * T * CYC_CMAC),
                resampler_real_tap_0p27=round(SYM_OUT * T * CYC_RTAP),
                resampler_vector_ideal=round(SYM_OUT * T / VEC_TAPOPS_PER_CYC),
                front_div2_incl_pump=round(pre_in * (DIV2_PER_IN + PUMP_CYC_PER_IN))))
        hdr.append("/* %s: x%d/%d, fs_in %.2f MHz, %d phases x %d taps, Q15, scale %.6e, "
                   "phase p tap t = proto[p + %d*t] */" % (name, L, M, fs_in / 1e6, L, T, sc, L))
        hdr.append("#define HDZ_%s_PHASES %d" % (name.upper(), L))
        hdr.append("#define HDZ_%s_TAPS %d" % (name.upper(), T))
        poly = q.reshape(T, L).T           # [phase][tap]
        hdr.append("static const int16_t hdz_%s[%d][%d] = {" % (name, L, T))
        for p in range(L):
            hdr.append("  {" + ", ".join(str(int(v)) for v in poly[p]) + "},")
        hdr.append("};")
        hdr.append("")

    # --- d3_81: ÷3 from 81 MS/s (DCS 162, rx_dcs 1)
    for T in (48, 64):
        h3 = design_d3(T, 81e6)
        met = rx_metrics(h3.astype(float), 81e6, 81e6, 1.0)
        x81 = add_oob_noise(to_rate(x27, 1, 3), 81e6, 0.0)
        y = signal.lfilter(h3.astype(float), 1, x81)[::3]
        m = mer_after(y)
        report["designs"]["d3_81_%d" % T] = dict(
            kind="÷3 FIR from 81 MSps", taps=T, **met, mer_db_oob_noise_0db=m[0],
            cycles_per_symbol_est=dict(fir_pessimistic_0p539=round(SYM_OUT * T * CYC_CMAC),
                                       fir_real_tap_0p27=round(SYM_OUT * T * CYC_RTAP),
                                       fir_vector_ideal=round(SYM_OUT * T / VEC_TAPOPS_PER_CYC),
                                       pump=round(3 * SYM_OUT * PUMP_CYC_PER_IN)))

    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, "resampler_report.json"), "w") as fp:
        json.dump(report, fp, indent=1, ensure_ascii=False)
    with open(os.path.join(out, "hdz_rate_taps.h"), "w") as fp:
        fp.write("\n".join(hdr) + "\n")
    print(json.dumps(report, indent=1, ensure_ascii=False))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.join(HERE, "..", "build"))
    ap.add_argument("--quick", action="store_true")
    a = ap.parse_args()
    run(os.path.normpath(a.out), a.quick)
