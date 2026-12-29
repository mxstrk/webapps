# HDZ-B picture codec, mode B720 — design, tables, results

Status: table version **1**, 2026-12-19. Normative frame/stream rules are
`../SPEC.md` §5.3 and §6; this page is the design record and the source for SPEC §6.1. Clean-room: written from
SPEC.md and the fact sheet it names; no HDZero, kepyur or fpvDROID code or tables were used.

## 1. Files

| file | what |
|---|---|
| `src/hdz_pic.{h,cpp}` | encoder + decoder, `namespace hdz` |
| `src/hdz_pic_tables.h` | **generated** tables (zigzag, b[k], q[k], version) — do not edit |
| `src/hdz_testcard.{h,cpp}` | own moving 960×720 test card + synthetic stills (training/test pictures) |
| `tools/gen_alloc.py` | table generator (numpy) |
| `tools/pic_test.cpp` | PSNR / error / timing bench, picture dump for the generator |

Regenerate (from `hdzd`, ≈ 1.5 min):

    g++ -O3 -std=c++17 -o build/pic_test tools/pic_test.cpp src/hdz_pic.cpp src/hdz_testcard.cpp
    build/pic_test --dump build/train
    python3 tools/gen_alloc.py --data build/train --out src/hdz_pic_tables.h --version 1 --markdown
    build/pic_test                      # results + snapshots in build/

The table generator is deterministic (fixed seed, fixed picture list); re-running it reproduces
`hdz_pic_tables.h` byte for byte. Any change of the tables must bump `--version`.

## 2. API

```cpp
namespace hdz {
struct hdz_frame { int w = 960, h = 720; std::vector<uint8_t> y, cb, cr; void alloc(uint8_t fill = 128); bool valid() const; };
void hdz_pic_encode(const hdz_frame& in, std::vector<uint8_t>& nibbles);          // -> exactly 334 800 nibbles
void hdz_pic_decode(const uint8_t* nibbles, const uint8_t* unit_bad, hdz_frame& out);
int  hdz_pic_table_version();
void hdz_rgb_to_frame(const uint8_t* rgb, int w, int h, hdz_frame& out);          // BT.601 full range, 2x2 avg
void hdz_frame_to_rgb(const hdz_frame& f, std::vector<uint8_t>& rgb);
void hdz_testcard(uint32_t n, hdz_frame& out);                                    // + hdz_testcard_rgb
void hdz_synth(synth s, uint32_t seed, hdz_frame& out);                           // fpv_scene, fractal, shapes, gradients, white_noise
}
```

- **Nibble layout**: stream bit i → nibble ⌊i/4⌋; inside the nibble b0 (first stream bit) is bit 3, b3 is bit 0.
  The nibbles are the **unscrambled** stream; the PRBS-15 XOR (SPEC §5.3) belongs to the modem.
- **Unit u** (raster, u = 60·row + col) occupies cells 62u … 62u+61: Y-left 22 cells, Y-right 22, Cb 9, Cr 9.
  Every block starts on a cell boundary.
- **Decode input**: only the low 4 bits of each byte are read.
- **Concealment**: `unit_bad` is nullptr or 5 400 flags. `out` doubles as the previous picture: if `out.valid()`
  on entry, a flagged unit keeps the pixels already in `out` (the previous decoded frame when the caller decodes
  into the same object every frame); otherwise `out` is allocated and flagged units are mid-grey (128).
  Unflagged units are always decoded, whatever their bits.
- Rounding: encoder `floor(c/q + 1/2)`, then clamp to [−2^(b−1), 2^(b−1)−1]. Decoder: value·q, clamp to ±2048,
  fixed-point IDCT, +128, clip to 0…255.

## 3. Design

- Block coding exactly as SPEC §6: orthonormal 2-D DCT-II of (pixel − 128); luma 8×8, chroma 8 wide × 4 tall
  (8-point horizontal, 4-point vertical DCT); zigzag; fixed width b[k] and step q[k] per zigzag position;
  two's complement, MSB first, coefficient by coefficient in zigzag order; positions with b[k] = 0 are not sent.
- **8×4 zigzag** [own]: the JPEG diagonal scan generalised to W × H — anti-diagonal s = u + v in increasing
  order; on odd s run with u descending (v ascending), on even s with u ascending. For 8×8 this reproduces the
  JPEG order. Grids in §4.
- **Table design** (`tools/gen_alloc.py`):
  1. Training pictures: 10 own synthetic 960×720 frames (test card frames 0, 50, 333; FPV-like scenes seeds 1, 2;
     coloured 1/f value-noise texture seeds 1, 2; hard-edged shapes with OSD digits seeds 1, 2; colour
     gradients seed 1). Held-out test pictures: test card 777, the same generators with other seeds, and uniform
     white noise as a stress case. No external images.
  2. 4 000 random blocks per picture and block type (seed 20261219); chroma pools Cb and Cr (one table for both).
  3. For each position k and width b = 2 … 12, the integer step q that minimises the weighted MSE of the clamped
     quantiser (log grid 1 … 4096, then local integer refine). Width 1 is excluded (two's complement 1 bit is
     {−1, 0}: one-sided).
  4. Exact dynamic programme over the positions: minimise Σ_k D_k(b_k) with Σ_k b_k = 88 (luma) / 36 (chroma).
     The DCT is orthonormal, so this is the pixel MSE of the block.
  5. Objective across pictures: minimise Σ_i MSE_i^0.5 (mean RMS error over training pictures), solved by
     re-weighting picture i with MSE_i^(−0.5) and repeating until the widths repeat (3–6 rounds).
     Why: plain pooled MSE (α = 1) is dominated by the test card's line gratings and zone plate — it spent
     bits on isolated high-frequency positions and cost the natural-looking pictures 1.6–7 dB; mean PSNR
     (α → 0) over-serves the easy pictures (test-card chroma 67 dB, shapes chroma down to 30 dB).
     α = 0.5 measured on the held-out set: test card −0.6 dB, FPV scene +1.6, shapes +1.7, fractal +7.2,
     gradients +6.4 dB luma versus α = 1.
- **Decoder** [own]: table-driven. Per unit the 62 nibbles are packed into four big-endian 64-bit words; each
  field is one shift/or/arithmetic-shift. IDCT in int32 with a 2^12 basis: the row pass is sparse (each decoded
  coefficient adds c·basis-row into its row; only the 30 luma / 10 chroma sent positions are visited), the column
  pass is dense over the rows that can be non-zero (8 luma, 3 chroma). The inner loops run along x over 8
  contiguous int32, which GCC vectorises for NEON (`mla v.4s` in `-mcpu=cortex-a53 -O3` output). Fixed-point loss
  versus an exact float IDCT: ≤ 0.04 dB on every picture (column "Y float" below).
- **No escape from the fixed rate**: all units are exactly 62 cells, so an error never propagates beyond its unit.

## 4. Tables (version 1) — for SPEC §6.1

Luma Σb = 88 over 30 sent positions; chroma Σb = 36 over 10 sent positions. "·" = not sent (b = 0).
Natural layout: column u (horizontal frequency), row v (vertical frequency).

**Luma b[k]**

| v \ u | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 |
|---|---|---|---|---|---|---|---|---|
| 0 | 8 | 7 | 4 | 4 | 3 | 4 | 2 | 4 |
| 1 | 7 | 3 | 2 | 2 | 2 | 2 | · | · |
| 2 | 3 | 2 | 2 | 2 | 2 | · | 2 | · |
| 3 | 3 | 2 | · | · | · | · | · | · |
| 4 | 2 | · | · | · | · | · | · | · |
| 5 | 2 | 2 | · | · | · | · | · | 2 |
| 6 | 2 | · | 2 | · | · | · | 2 | · |
| 7 | 2 | · | · | · | · | · | · | · |

**Luma q[k]**

| v \ u | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 |
|---|---|---|---|---|---|---|---|---|
| 0 | 8 | 14 | 83 | 94 | 111 | 91 | 244 | 108 |
| 1 | 12 | 58 | 85 | 91 | 83 | 144 | · | · |
| 2 | 57 | 50 | 81 | 83 | 86 | · | 109 | · |
| 3 | 52 | 169 | · | · | · | · | · | · |
| 4 | 93 | · | · | · | · | · | · | · |
| 5 | 96 | 185 | · | · | · | · | · | 216 |
| 6 | 134 | · | 227 | · | · | · | 243 | · |
| 7 | 307 | · | · | · | · | · | · | · |

**Chroma (Cb and Cr) b[k]** — 8 wide × 4 tall

| v \ u | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 |
|---|---|---|---|---|---|---|---|---|
| 0 | 8 | 7 | 3 | 3 | 2 | 3 | · | 2 |
| 1 | 4 | 2 | · | · | · | · | · | · |
| 2 | 2 | · | · | · | · | · | · | · |
| 3 | · | · | · | · | · | · | · | · |

**Chroma q[k]**

| v \ u | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 |
|---|---|---|---|---|---|---|---|---|
| 0 | 6 | 6 | 29 | 28 | 27 | 26 | · | 32 |
| 1 | 20 | 32 | · | · | · | · | · | · |
| 2 | 40 | · | · | · | · | · | · | · |
| 3 | · | · | · | · | · | · | · | · |

**Zigzag** (number = zigzag index k at natural position). Luma 8×8 = JPEG order:

| v \ u | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 |
|---|---|---|---|---|---|---|---|---|
| 0 | 0 | 1 | 5 | 6 | 14 | 15 | 27 | 28 |
| 1 | 2 | 4 | 7 | 13 | 16 | 26 | 29 | 42 |
| 2 | 3 | 8 | 12 | 17 | 25 | 30 | 41 | 43 |
| 3 | 9 | 11 | 18 | 24 | 31 | 40 | 44 | 53 |
| 4 | 10 | 19 | 23 | 32 | 39 | 45 | 52 | 54 |
| 5 | 20 | 22 | 33 | 38 | 46 | 51 | 55 | 60 |
| 6 | 21 | 34 | 37 | 47 | 50 | 56 | 59 | 61 |
| 7 | 35 | 36 | 48 | 49 | 57 | 58 | 62 | 63 |

Chroma 8×4:

| v \ u | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 |
|---|---|---|---|---|---|---|---|---|
| 0 | 0 | 1 | 5 | 6 | 13 | 14 | 21 | 22 |
| 1 | 2 | 4 | 7 | 12 | 15 | 20 | 23 | 28 |
| 2 | 3 | 8 | 11 | 16 | 19 | 24 | 27 | 29 |
| 3 | 9 | 10 | 17 | 18 | 25 | 26 | 30 | 31 |

Stream order per block (zigzag order, b = 0 omitted), as (k: b/q):

- Luma: 0:8/8 1:7/14 2:7/12 3:3/57 4:3/58 5:4/83 6:4/94 7:2/85 8:2/50 9:3/52 10:2/93 11:2/169 12:2/81 13:2/91
  14:3/111 15:4/91 16:2/83 17:2/83 20:2/96 21:2/134 22:2/185 25:2/86 26:2/144 27:2/244 28:4/108 35:2/307
  37:2/227 41:2/109 59:2/243 60:2/216 → Σ 88
- Chroma: 0:8/6 1:7/6 2:4/20 3:2/40 4:2/32 5:3/29 6:3/28 13:2/27 14:3/26 22:2/32 → Σ 36

Ranges: luma DC 8 bit × 8 covers −1024 … 1016 (= 8·(0−128) … 8·(255−128)) exactly; chroma DC 8 bit × 6 covers
±768 ⊇ ±√32·128 = ±724.

Remarks: the isolated high-frequency positions (v = 0, u = 7: 4 bit; (5,7), (6,6)) are what the test card's line
gratings and the shape edges buy under the α = 0.5 objective. On real camera video (1280 → 960 scaled, so little
energy near Nyquist) those bits would probably be better spent on low frequencies — **a table v2 should be
trained on real FPV footage** once we record some from the bench camera (our own recordings only).

## 5. Results (table v1, `build/pic_test`, x86 host)

### 5.1 Zero cell errors — PSNR (dB) of the codec alone, against the 4:2:0 input

| picture | set | Y | Cb | Cr | Y float IDCT |
|---|---|---|---|---|---|
| testcard_0000 | train | 21.52 | 60.83 | 55.64 | 21.52 |
| testcard_0050 | train | 21.51 | 60.83 | 55.64 | 21.51 |
| testcard_0333 | train | 21.48 | 57.48 | 55.03 | 21.48 |
| fpv_scene_1 | train | 31.71 | 40.82 | 48.24 | 31.71 |
| fpv_scene_2 | train | 31.92 | 40.78 | 48.14 | 31.92 |
| fractal_1 | train | 47.37 | 50.76 | 50.41 | 47.38 |
| fractal_2 | train | 47.43 | 51.09 | 49.81 | 47.43 |
| shapes_1 | train | 35.25 | 36.05 | 35.00 | 35.25 |
| shapes_2 | train | 34.12 | 36.39 | 33.33 | 34.12 |
| gradients_1 | train | 53.55 | 50.58 | 52.49 | 53.55 |
| testcard_0777 | test | 21.52 | 57.49 | 53.03 | 21.52 |
| fpv_scene_3 | test | 31.50 | 40.64 | 48.08 | 31.50 |
| fractal_3 | test | 47.37 | 50.61 | 50.07 | 47.38 |
| shapes_3 | test | 34.50 | 34.25 | 35.00 | 34.50 |
| gradients_2 | test | 51.63 | 50.87 | 51.86 | 51.63 |
| white_noise_1 | test | 15.67 | 22.28 | 21.81 | 15.67 |

The test card's low luma figure is almost entirely the 2–3 px line gratings and the zone plate (deliberately
beyond what 88 bit per 8×8 can carry: ~1.4 bit/pixel, no entropy coding); bars, ramp, counter and box look
clean (`build/testcard_0777_dec.ppm`). FPV-like content: ≈ 31.5 dB Y, 40–48 dB chroma.

### 5.2 Random cell errors

Error model: a cell error flips exactly one of the cell's 4 bits (the SPEC §4 16QAM mapping is Gray per axis, so
a nearest-neighbour decision error is a 1-bit error); independent per cell. "flags" = `unit_bad` set for exactly
the units that contain an error (ideal detector, an upper bound for flagging).

Stills, PSNR-Y (dB), mean MSE over 3 draws; flagged units concealed **mid-grey** (no previous frame):

| picture | clean | 1e-4 none | 1e-4 flags | 1e-3 none | 1e-3 flags | 1e-2 none | 1e-2 flags |
|---|---|---|---|---|---|---|---|
| testcard_0777 | 21.52 | 21.50 | 21.09 | 21.23 | 18.51 | 19.53 | 12.29 |
| fpv_scene_3 | 31.50 | 31.20 | 29.95 | 29.19 | 24.33 | 22.70 | 16.27 |
| fractal_3 | 47.37 | 41.16 | 35.85 | 32.95 | 27.16 | 23.06 | 18.24 |
| shapes_3 | 34.50 | 34.05 | 33.04 | 30.53 | 27.79 | 22.46 | 20.18 |

Moving test card, frames 1…60 decoded into the same `hdz_frame` (flagged units keep the **previous frame**):

| CER | none | flags (prev. frame) | errored cells/frame | flagged units/frame |
|---|---|---|---|---|
| 1e-4 | 21.47 | 21.48 | 34 | 33 |
| 1e-3 | 21.26 | 21.32 | 331 | 322 |
| 1e-2 | 19.49 | 20.05 | 3361 | 2514 |

Reading: a 1-bit error usually hits a low-weight AC bit, so decoding the damaged unit is better than grey.
Concealment pays only from the previous frame, and only clearly at 1e-2. At CER 1e-2, 47 % of all units contain
an error — the picture is visibly broken whatever is done. Without a per-unit check there is no real `unit_bad`
source yet; a cheap one would be the VSPA's per-cell decision distance (erasure if the equalised point is far
from its decision), flagging a unit when ≥ 1 of its cells is an erasure.

Snapshots (`build/`, gitignored): `<picture>_orig.ppm`, `<picture>_dec.ppm`, `fpv_scene_3_cer{4,3,2}_{none,grey}.ppm`,
`testcard_seq60_cer{4,3,2}_{none,prev}.ppm`.

### 5.3 Timing

x86 host (laptop), one thread, `-O3` generic x86-64: **encode 5.4 ms/frame** (float DCT, TX side only),
**decode 3.8 ms/frame**; with `-march=native` decode 2.9 ms (measurements vary ±20 % run to run).

**A53 decode estimate** (i.MX8MP Cortex-A53, 1.6–1.8 GHz, in-order, NEON 64-bit datapath so a 128-bit `mla .4s`
costs ≈ 2 cycles): per luma block 30 field extractions (≈ 8 instructions each) + 30 sparse row updates (2 `mla`)
+ dense column pass 8 × 8 × 2 `mla` + clamp/narrow/store ≈ 850 cycles; per chroma block (10 fields, 3 rows) ≈ 250 cycles;
per unit ≈ 2 200 cycles → **≈ 12 M cycles ≈ 7 ms per frame on one core**, i.e. ≈ 45 % of one A53 at 60 fps.
Not measured on the board yet. If needed, the unit rows split freely across cores (no dependency between units),
and an int16 NEON path (8 lanes) would roughly halve the column pass.

## 6. Open points

- Real `unit_bad` source (erasure flags from the VSPA, SPEC §9 record has room in the flags field).
- Table v2 on real FPV footage from our own bench camera.
- Measure the decode on the A53 (needs the board; not done here).
