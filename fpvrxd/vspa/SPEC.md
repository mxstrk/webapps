# fpvrxd VSPA chain — arithmetic contract (model ⇔ kernels)

This is the contract the fixed-point model (`model/`) and the VSPA kernels (`kernels/`) both implement.
"Bit-exact" means equal words, signs of zero included.

## Number formats

- **SM16** — VSPA half_fixed in DMEM: sign-magnitude, bit 15 = sign, bits 14..0 = |x|·2^15. `-0` (0x8000) exists.
  A complex sample is one 32-bit word: **low half = I (real), high half = Q (imag)** (vendor
  convention; on silicon the AXIQ IQ-swap bit decides).
- **trunc32(x)** — round a real to float32 toward zero; subnormal results flush to ±0. This is every AU
  multiply and add (`vspa.arith._f64_to_f32_trunc`, `r_smad`).
- **q15t(x)** — float → SM16: magnitude `floor(min(|x|,1)·2^15)`, clamped to 0x7FFF, sign kept
  (`_q15_truncate`; a value in (−2^-15, 0) gives 0x8000).

## Stages (one segment = 512 input samples at 92.16 MS/s = 128 at 23.04 MS/s = 64 video samples at 11.52 MS/s)

1. **DEC ÷4** — vendor `decimator_4x_x32hf`, taps `FPV_DEC_TAPS_U32` (`common/fpv_taps.h`, float32, symmetric)
   shared by both /2 stages. Per lane (I and Q separately), per /2 stage, with `hrev` = taps reversed and
   `xp` = (31 history samples, segment):
   `acc = 0; for i in 0..15: acc = trunc32(acc + trunc32(trunc32(hrev[2i]·xp[2m+2i]) + trunc32(hrev[2i+1]·xp[2m+2i+1])))`,
   `out[m] = q15t(acc)`. Stage-1 history = the 31 input samples before the segment, stage-2 history = the
   31 previous stage-1 outputs.
2. **DC block** — integer. Per segment: `si = Σ I`, `sq = Σ Q` over the 128 decimated samples (SM16 → signed
   int; any AU summation order is exact: 128·2^15 < 2^24). State `dc_i, dc_q` in Q15·2^8 (int32):
   first segment `dc = s << 1`; segments 1..1023 `dc += ((s << 1) − dc) >> 6` (fast start, 5.7 ms; one
   128-sample mean of an FM signal is far off the true DC); afterwards `>> 14` (arithmetic shift; time constant
   2^14 segments ≈ 91 ms, rx.cpp uses ~0.1 s). A segment counter saturating at 1024 holds the phase. The correction **applied to segment k is the state after
   segment k−1** (so the AU can subtract while the VCPU updates): `d = (dc + 128) >> 8`; `x' = sat15(x − d)`
   per lane (saturating to ±0x7FFF; a zero result is +0). Segment 0 uses d = 0.
3. **Discriminator** — `z[n] = x'[n]·conj(x'[n−1])` as one AU `cmad` in single precision:
   `zr = trunc32(trunc32(xr·pr) + trunc32(xi·pi))`, `zi = trunc32(trunc32(xi·pr) + trunc32(−(xr·pi)))`
   (p = x'[n−1], the last sample of the previous segment carried; initial p = (0,0)).
   Then vendor `atan2_x64_csp_hf_asm` (4 coefficients, normalised to π): `d[n] = r_atan2(z[n])` as
   `vspa-lib/atan/python/model.py::r_atan2(inp_prec='single', out_prec='half_fixed')` → SM16, Δφ/π.
4. **VID FIR ÷2** — taps `FPV_VID_TAPS_U32`, the same lane formula as one DEC /2 stage, on the real stream d,
   history = 31 previous d samples. Output `v[m]` SM16, 64 per segment. Video sample m belongs to
   discriminator index 2m + 31 − 15.5 = 2m + 15.5 (FIR delay 15.5); discriminator index n belongs to
   23.04 MS/s sample n − 0.5 (the conj product sits between two samples). All of this is a constant
   delay; `t0h` in the records is in video-sample units of the *VSPA video stream* and the host decoder
   only uses times relative to it.
5. **Sync / line PLL / levels / records** — `common/fpv_sync.c` + the AU slice kernel `kernels/slice/src/fpv_slice_au.sx`.
   Mirrors `src/rx.cpp`: 0.6 µs moving average (L = 7 at 11.52 MS/s) for the slicer and the polarity
   decision, hysteresis 0.12 of the sync depth, the same PLL gains in fixed point, field sync from broad pulses,
   levels from sync tip (1..4 µs) and porch (8.3..9.5 µs). Integer arithmetic only. One push = 64 video samples
   (one segment); the absolute sample index of a push is a multiple of 64, and both acquisition phases (73 728
   samples = 1 152 pushes each) start and end on push boundaries.
   - **Per sample, AU** (`common/fpv_slice_io.h`): with x[n] the SM16 samples as integers (−0 → 0) and
     s7[n] = x[n] + … + x[n−6] (the 6 samples before the push come from the ring), per lane n of the push
     four masks `H(q, n) = 1 iff 2·s7[n] < c2[q]`, c2[q] odd (a half-integer threshold, so 2·s7 − c2 is never 0),
     and `cnt[q] += popcount(H(q, 0..63))` (32-bit, the caller zeroes it). The kernel also stores the 64 raw SM16
     words into the ring.
     AU arithmetic: `acc = Σₖ x[n−k]·2⁻¹⁰` (7 rmac, the R4:R5 pair rotated left one lane per op), `acc += 0.5·14·2⁻¹⁰`
     → `(s7 + 229376)·2⁻²⁵`. Then `acc += 0.5·K_q` with
     `K_q = D_q·2⁻²⁵`, `D_0 = −458752 − c2[0]`, `D_q = c2[q−1] − c2[q]`, so `acc_q = (2·s7 − c2[q])·2⁻²⁶`; its sign
     is captured into H at the write-back (no auto-increment: each q lands in quadrant 0, is popcounted with
     `add g, g, H` and stored to its own 16-halfword block, `h[8q], h[8q+1]`). Every value is a multiple of 2⁻²⁶ below 2⁻⁴:
     no truncation occurs, so the result equals the integer definition. The constants K_q are float32 bit
     patterns built by the VCPU with integer operations (`fpv_slice_thr`, only when a threshold changes).
     On the host, `fpv_slice_ref()` computes the same outputs from the definition.
   - **Thresholds** (a = pol·s7 when locked, a = s7 during acquisition): locked q0 = (a < lo), q1 = (a > hi) with
     lo/hi = thr ∓ hyst; for pol = +1 `c2 = 2lo−1, 2hi+1` with q1 complemented, for pol = −1 `c2 = −2lo+1, −2hi−1`
     with q0 complemented. Acquisition phase 1: q0 = (a < t0), q1 = (a > t0), q2 = (a < −t1), q3 = (a > −t1),
     `c2 = 2t0−1, 2t0+1, −2t1−1, −2t1+1`, q1 and q3 complemented. Thresholds change only between pushes
     (run_lines, the phase switch).
   - **Sparse, VCPU** (shared host/VSPA C): the event walker takes the first set lane of the active mask
     (`ff1`), runs the hysteresis state machine / the pulse counter for that sample, and continues after it;
     typically 0–1 events per push. The fractional crossing walks back on the ring with
     `sv(j−1) = sv(j) − x[j] + x[j−7]`. Acquisition phase 0 finds the 1 % and 99 % points of s7 by a counted
     ternary search: 6 rounds of 192 pushes; in a round the masks are `s7 < t_q` with two trial thresholds per
     quantile at the thirds of its bracket (lo, hi], kept with C(lo) < target ≤ C(hi), C(t) = #(s7 < t) over the
     round's 12 288 samples, target = 122 (1 %) / 12 166 (99 %). At the round end the bracket shrinks to the third
     holding the first t with C(t) ≥ target; start (−229 376, 229 376], after 6 rounds 630 wide; the result is the
     midpoint. Nothing per push on the VCPU (the AU accumulates the counts). Per line: PLL, levels (`mean16`, ~49
     ring samples), record header.
   - The ring and the record payload are raw SM16; the readers (`sv`, `mean16`, the host) convert on read.

## Line record (one per line with field lock; `common/fpv_rec.h`)

32-byte header + `FPV_REC_N` video samples starting at video index `s0 = floor(t0h) − FPV_REC_PRE`.
**Format 1 (2026-12-19): the samples are the raw SM16 words of the video ring** (VSPA half_fixed: bit 15 = sign,
bits 14..0 = |x| in Q15 units of Δφ/π; 0x8000 = −0 occurs). The host converts (`fpv_sm16i()` in `fpv_rec.h`):
`x = w & 0x8000 ? −(w & 0x7FFF) : w`. Format 0 carried two's complement int16, converted per sample on the VCPU.
Header layout and size (1 536 B) are unchanged. The host decodes colour from it (rx.cpp `decode_line` logic,
`model/consumer`); `model/g0` writes format 1 into `records.bin`.

### Host ring (VSPA image → host DDR; `common/fpv_rec.h` `fpv_ring_head`, `image/`)

The host allocates the ring in the iqflood carveout and writes its AXI base (4 KB aligned) and the slot count (a power
of two) into the image control block (`image/include/fpv_img.h`, words 5 and 6). Layout from the base:
`+0` the 64-B head `{magic "FPVR", version 1, slot_bytes 1536, slots, prod, lost, rx_ovr, tx_under, lines,
cyc_line_max, spare[6]}`; `+4096 + 1536·k` slot k = one record as above. Record q goes to slot `q & (slots−1)`.
The image writes the slot (DMA channel 0xC) and, after that write completed, the head with `prod = q + 1`
(channel 0xD); posted PCIe writes stay in order, so `prod > q` means slot q is complete. The host keeps its own read
index r, takes slots while `r < prod` and checks `seq == r` (a larger seq: the host was lapped).
