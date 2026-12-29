#!/usr/bin/env python3
# SPDX-License-Identifier: MPL-2.0
"""hdzd: design the HDZ-B B720 bit-allocation tables (SPEC.md §6.1) and write src/hdz_pic_tables.h.

Procedure (deterministic, see docs/CODEC.md):
  1. Training pictures: our own synthetic 960x720 I420 frames, dumped by `pic_test --dump DIR` (test card frames,
     FPV-like scenes, 1/f texture, hard-edged shapes, gradients). The file list is fixed below (TRAIN).
  2. Blocks: luma 8x8 from Y; chroma 8x4 (8 wide, 4 tall) from Cb and Cr pooled. Orthonormal DCT-II of (pixel-128).
     A fixed-seed random subsample of NPER blocks per picture and type.
  3. For every position k and width b = MINB..BMAX: the integer step q minimising the (picture-weighted) mean
     squared error of the clamped quantiser  c^ = q * clamp(floor(c/q + 1/2), -2^(b-1), 2^(b-1)-1)  over the
     samples (log grid, then a local integer refine).  D_k(0) = E[c^2].  Width 1 ({-1, 0} only) is not allowed.
  4. Exact dynamic programme over positions: minimise sum_k D_k(b_k) subject to sum_k b_k = budget (88 / 36).
     The DCT is orthonormal, so the sum is the pixel-domain MSE of the block (before 8-bit clipping).
  5. Picture weights: the objective is sum_i MSE_i^alpha over training pictures (alpha = 0.5, the mean RMS error),
     reached by re-weighting picture i with MSE_i^(alpha-1) and repeating 3-4 until the widths repeat. Pooled MSE
     (alpha = 1) lets the test card's gratings and zone plate dominate; alpha -> 0 (mean PSNR) over-serves the
     easy pictures.
  6. Zigzag: JPEG-style diagonal scan generalised to W x H (odd anti-diagonals run towards larger v).

Usage:
  build/pic_test --dump build/train
  gen_alloc.py --data build/train --out src/hdz_pic_tables.h --version N [--markdown]   (~1.5 min)
  gen_alloc.py --bootstrap --out src/hdz_pic_tables.h   (placeholder table, only to build pic_test the first time)
"""
import argparse
import os
import sys

os.environ.setdefault("OMP_NUM_THREADS", "1")       # small matrices: threads only add overhead
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
import numpy as np  # noqa: E402

W, H = 960, 720
LUMA_BITS, CHROMA_BITS = 88, 36
BMAX = 12
NPER = 4000           # blocks per training picture and block type
SEED = 20261219

TRAIN = [
    "testcard_0000", "testcard_0050", "testcard_0333",
    "fpv_scene_1", "fpv_scene_2",
    "fractal_1", "fractal_2",
    "shapes_1", "shapes_2",
    "gradients_1",
]


def zigzag(w, h):
    """zigzag index -> natural index v*8+u for a w (columns, u) x h (rows, v) block."""
    order = []
    for s in range(w + h - 1):
        cells = [(u, s - u) for u in range(w) if 0 <= s - u < h]
        cells.sort(reverse=(s % 2 == 1))       # odd diagonal: u descending (JPEG: 1 then 8)
        order += [v * 8 + u for (u, v) in cells]
    return order


def dct_mat(n):
    k = np.arange(n)[:, None]
    x = np.arange(n)[None, :]
    m = np.cos((2 * x + 1) * k * np.pi / (2 * n)) * np.sqrt(2.0 / n)
    m[0] /= np.sqrt(2.0)
    return m


def load_i420(path):
    raw = np.fromfile(path, dtype=np.uint8)
    assert raw.size == W * H * 3 // 2, path
    y = raw[:W * H].reshape(H, W)
    cb = raw[W * H:W * H + W * H // 4].reshape(H // 2, W // 2)
    cr = raw[W * H + W * H // 4:].reshape(H // 2, W // 2)
    return y, cb, cr


def blocks(plane, bh, bw):
    ph, pw = plane.shape
    b = plane.reshape(ph // bh, bh, pw // bw, bw).transpose(0, 2, 1, 3).reshape(-1, bh, bw)
    return b.astype(np.float64) - 128.0


def coeffs(blk):
    """blk: (N, h, 8) -> (N, 64) natural-order coefficients (v*8+u, rows beyond h are absent)."""
    h = blk.shape[1]
    c = np.einsum("kv,nvu,lu->nkl", dct_mat(h), blk, dct_mat(8))
    out = np.zeros((blk.shape[0], 64))
    out[:, :h * 8] = c.reshape(blk.shape[0], h * 8)
    return out


def quant_err(c, b, qs):
    """c: (N,), qs: (M,) integer steps -> (M, N) squared error of the clamped b-bit quantiser."""
    lo, hi = -(1 << (b - 1)), (1 << (b - 1)) - 1
    q = qs[:, None].astype(np.float64)
    v = np.clip(np.floor(c[None, :] / q + 0.5), lo, hi)
    return (c[None, :] - v * q) ** 2


def best_step(c, s, b):
    """integer step minimising the s-weighted MSE (s sums to 1); returns (q, weighted MSE, (N,) errors)."""
    grid = np.unique(np.round(np.geomspace(1, 4096, 90)).astype(np.int64))
    i = int(np.argmin(quant_err(c, b, grid) @ s))
    a, z = grid[max(i - 1, 0)], grid[min(i + 1, len(grid) - 1)]
    fine = np.arange(a, z + 1) if z - a <= 96 else np.unique(np.round(np.geomspace(a, z, 96)).astype(np.int64))
    e = quant_err(c, b, fine)
    j = int(np.argmin(e @ s))
    return int(fine[j]), float(e[j] @ s), e[j]


def dp(D, budget):
    """exact DP: choose b_k minimising sum_k D[k, b_k] with sum_k b_k = budget."""
    npos = D.shape[0]
    INF = 1e300
    best = np.full((npos + 1, budget + 1), INF)
    choice = np.zeros((npos + 1, budget + 1), dtype=np.int64)
    best[0, 0] = 0.0
    for k in range(npos):
        for B in range(budget + 1):
            if best[k, B] >= INF:
                continue
            for b in range(0, min(BMAX, budget - B) + 1):
                if D[k, b] >= INF:
                    continue
                v = best[k, B] + D[k, b]
                if v < best[k + 1, B + b] - 1e-12:
                    best[k + 1, B + b] = v
                    choice[k + 1, B + b] = b
    bits = [0] * npos
    B = budget
    for k in range(npos, 0, -1):
        bits[k - 1] = int(choice[k, B])
        B -= bits[k - 1]
    assert B == 0 and sum(bits) == budget
    return bits


def design(cn, img, nimg, budget, minb, alpha, log):
    """cn: (N, npos) coefficients in zigzag order, img: (N,) picture index of each block.
    Objective: minimise sum_i MSE_i^alpha over the training pictures i (alpha = 1: pooled MSE, dominated by the
    hardest pictures; alpha -> 0: mean PSNR, dominated by the easiest; alpha = 0.5: mean RMS error).
    Solved by majorise-minimise: weight picture i by MSE_i^(alpha-1) of the previous design, re-run the exact
    weighted-MSE design (steps + DP), until the widths repeat (first pass: equal weights = pooled MSE)."""
    npos = cn.shape[1]
    cnt = np.bincount(img, minlength=nimg).astype(np.float64)
    w = np.ones(nimg)
    prev = None
    for it in range(10):
        s = w[img] / cnt[img]
        s /= s.sum()
        D = np.zeros((npos, BMAX + 1))
        Q = np.zeros((npos, BMAX + 1), dtype=np.int64)
        Di = np.zeros((npos, BMAX + 1, nimg))          # per-picture MSE of each choice
        for k in range(npos):
            c = cn[:, k]
            D[k, 0] = float((c ** 2) @ s)
            Di[k, 0] = np.bincount(img, c ** 2, nimg) / cnt
            for b in range(1, BMAX + 1):
                if b < minb:
                    D[k, b] = 1e300
                    continue
                Q[k, b], D[k, b], e = best_step(c, s, b)
                Di[k, b] = np.bincount(img, e, nimg) / cnt
                if b > minb and D[k, b] > D[k, b - 1]:     # a wider field never needs to be worse
                    D[k, b], Q[k, b], Di[k, b] = D[k, b - 1], Q[k, b - 1], Di[k, b - 1]
        bits = dp(D, budget)
        mse_i = sum(Di[k, bits[k]] for k in range(npos)) / npos
        mean_psnr = float(np.mean(10 * np.log10(255.0 ** 2 / mse_i)))
        log(f"  iter {it}: mean model PSNR {mean_psnr:.2f} dB, sum MSE^a {np.sum(mse_i ** alpha):.4g}")
        if bits == prev or alpha == 1.0:
            break
        prev = bits
        w = mse_i ** (alpha - 1.0)
    steps = [int(Q[k, bits[k]]) if bits[k] else 0 for k in range(npos)]
    return bits, steps, mse_i


def write_header(path, version, zz_l, zz_c, bl, ql, bc, qc, cmd, note):
    def arr(v):
        return ", ".join(str(x) for x in v)

    with open(path, "w") as f:
        f.write(f"""// SPDX-License-Identifier: MPL-2.0
// hdzd: HDZ-B B720 allocation tables (SPEC.md §6.1). GENERATED - do not edit.
// Generator (in hdzd): build/pic_test --dump build/train && {cmd}
// {note}
#pragma once

#include <cstdint>

namespace hdz {{
namespace tables {{

constexpr int VERSION = {version};
constexpr int LUMA_BITS = {sum(bl)};
constexpr int CHROMA_BITS = {sum(bc)};

// zigzag index k -> natural index v*8+u (u = column 0..7, v = row)
constexpr uint8_t ZZ_LUMA[64] = {{{arr(zz_l)}}};
constexpr uint8_t ZZ_CHROMA[32] = {{{arr(zz_c)}}};

// per zigzag position: width b[k] (two's complement; 0 = not sent) and step q[k]
constexpr uint8_t B_LUMA[64] = {{{arr(bl)}}};
constexpr uint16_t Q_LUMA[64] = {{{arr(ql)}}};
constexpr uint8_t B_CHROMA[32] = {{{arr(bc)}}};
constexpr uint16_t Q_CHROMA[32] = {{{arr(qc)}}};

}} // namespace tables
}} // namespace hdz
""")


def grid_md(zz, vals, rows):
    nat = {}
    for k, n in enumerate(zz):
        nat[n] = vals[k]
    lines = ["| v \\ u | " + " | ".join(str(u) for u in range(8)) + " |", "|---" * 9 + "|"]
    for v in range(rows):
        lines.append(f"| {v} | " + " | ".join(str(nat[v * 8 + u]) if nat[v * 8 + u] else "·" for u in range(8)) + " |")
    return "\n".join(lines)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", help="directory with <name>.yuv (I420 960x720) from pic_test --dump")
    ap.add_argument("--out", required=True)
    ap.add_argument("--version", type=int, default=1)
    ap.add_argument("--bootstrap", action="store_true")
    ap.add_argument("--minb", type=int, default=2, help="smallest non-zero width (1-bit fields are {-1,0} only)")
    ap.add_argument("--alpha", type=float, default=0.5, help="objective sum_i MSE_i^alpha over pictures")
    ap.add_argument("--train", help="comma-separated override of the TRAIN list (experiments only)")
    ap.add_argument("--markdown", action="store_true", help="print the tables as markdown grids")
    a = ap.parse_args()

    zz_l, zz_c = zigzag(8, 8), zigzag(8, 4)
    cmd = "python3 tools/gen_alloc.py " + " ".join(sys.argv[1:])

    if a.bootstrap:
        bl = [7] + [3] * 27 + [0] * 36
        ql = [16] + [12] * 27 + [0] * 36
        bc = [6] + [3] * 10 + [0] * 21
        qc = [23] + [12] * 10 + [0] * 21
        write_header(a.out, 0, zz_l, zz_c, bl, ql, bc, qc, cmd, "BOOTSTRAP placeholder - not a designed table.")
        return

    rng = np.random.default_rng(SEED)
    train = a.train.split(",") if a.train else TRAIN
    yl, yi, cl, ci = [], [], [], []
    for i, name in enumerate(train):
        y, cb, cr = load_i420(os.path.join(a.data, name + ".yuv"))
        by = blocks(y, 8, 8)
        bc = np.concatenate([blocks(cb, 4, 8), blocks(cr, 4, 8)])
        by = by[rng.choice(len(by), min(NPER, len(by)), replace=False)]
        bc = bc[rng.choice(len(bc), min(NPER, len(bc)), replace=False)]
        yl.append(by); yi.append(np.full(len(by), i)); cl.append(bc); ci.append(np.full(len(bc), i))
    yi, ci = np.concatenate(yi), np.concatenate(ci)
    cy = coeffs(np.concatenate(yl))[:, zz_l]          # columns in zigzag order
    cc = coeffs(np.concatenate(cl))[:, zz_c]

    log = lambda m: print(m, file=sys.stderr)
    log("luma:")
    bl, ql, mse_l = design(cy, yi, len(train), LUMA_BITS, a.minb, a.alpha, log)
    log("chroma:")
    bc, qc, mse_c = design(cc, ci, len(train), CHROMA_BITS, a.minb, a.alpha, log)
    psnr = lambda m: 10 * np.log10(255 ** 2 / m)
    note = (f"Training: {len(train)} own synthetic frames x {NPER} luma / {NPER} chroma blocks, seed {SEED}, "
            f"min width {a.minb}, alpha {a.alpha}. Model PSNR (mean over pictures) luma {np.mean(psnr(mse_l)):.2f} dB, "
            f"chroma {np.mean(psnr(mse_c)):.2f} dB.")
    write_header(a.out, a.version, zz_l, zz_c, bl, ql, bc, qc, cmd, note)
    print(note)
    if a.markdown:
        print("\nLuma b[k] (natural layout):\n" + grid_md(zz_l, bl, 8))
        print("\nLuma q[k]:\n" + grid_md(zz_l, ql, 8))
        print("\nChroma b[k]:\n" + grid_md(zz_c, bc, 4))
        print("\nChroma q[k]:\n" + grid_md(zz_c, qc, 4))
        print("\nLuma zigzag (k at natural position):\n" + grid_md(zz_l, list(range(64)), 8).replace("·", "0"))
        print("\nChroma zigzag:\n" + grid_md(zz_c, list(range(32)), 4).replace("·", "0"))
        print("\nzigzag-order lists:\nB_LUMA", bl, "\nQ_LUMA", ql, "\nB_CHROMA", bc, "\nQ_CHROMA", qc)


if __name__ == "__main__":
    main()
