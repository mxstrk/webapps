# hdzd — HDZ-B digital FPV video receiver (OFDM on the VSPA)

A digital video link with the compute shape of an HDZero receiver, running on the LA9310's VSPA. The VSPA does the
whole symbol processing at 54 MS/s; the A53 only gets hard decisions, finds the frames and decodes the picture.

**This is not HDZero and does not receive HDZero hardware.** HDZ-B is an own waveform: it copies the published
structure of the HDZero air interface (27 MS/s, 1024 carriers, 16QAM, fixed-size intra DCT units), but every table is
our own, and it runs at 2.4 GHz. HDZero is a trademark of its owner; this project has no connection to it. The
waveform is specified in [SPEC.md](SPEC.md), the picture codec in [docs/CODEC.md](docs/CODEC.md).

The only transmitter is this app itself. It plays a moving test picture from radio card 0 and receives it over the
air on radio card 1.

| | |
|---|---|
| Waveform | 27 MS/s OFDM clock, FFT 1024, CP 32, 877 carriers, 23.4 MHz occupied, 16QAM |
| Picture | 960 × 720, 60 frames/s, no entropy coding: a bad cell damages only its own 16 × 8 block |
| Radio | ADC and DAC at 54 MS/s, VSPA at 432 MHz |

## Signal chain

```
card 0:  hdz_txloop file (cs16, 54 MS/s) in host memory -> VSPA DMA -> DAC
card 1:  ADC -> VSPA: ÷2 filter, FFT, pilot tracking, equaliser, 16QAM decisions -> 576-byte slots in a host ring
A53:     hdz_rxrec: cell extraction, frame sync, info CRC, picture decode -> latest.jpg, status line per second
         hdzd.py:   HTTP API, starts and stops hdz_run.sh
```

- **Acquisition** is host-assisted: the VSPA dumps raw samples, `hdz_acqdump` finds timing, frequency and pilot phase,
  and the result is injected into the running image. After a lock loss `hdz_run.sh` repeats this.
- **Clock plan:** `hdz_clock` opens an RX-only librfnm session at 6.75 MS/s on card 1, which makes the driver choose
  DCS 108 MHz. The script checks the driver log for exactly this plan and stops if it is a different one.
- **Image swap:** `hdz_vspa.ko` swaps the image in and out through the driver's own swap function. The image has
  capability 0x20 only, so the driver never picks it for a normal session.

## Requirements

- RFNM Blue with **two** radio cards that cover 2.4 GHz, an antenna on SMA A of each.
- A driver with the VSPA image registry (`la9310rfnm`, `la9310shiva`, `rfnm_qec`) and appd.
- For the VSPA image: NXP's VSPA toolchain (vbeta_14_00_781, under NXP's own licence), and clones of
  [la931x_iqplayer](https://github.com/nxp-qoriq/la931x_iqplayer) and
  [la931x_vspa_common](https://github.com/nxp-qoriq/la931x_vspa_common).
- For the kernel module: the built kernel tree of the board's kernel version.

## Build

Host build and self test, no hardware needed:

```sh
make -C hdzd && make -C hdzd selftest     # each test prints RESULT: PASS
```

Board, three parts:

```sh
make -C hdzd clean                                              # 1. A53 programs (from the bundle root)
make cross APPS=hdzd RFNM_SYSROOT=/path/to/sysroot
make -C hdzd/vspa/board IQPLAYER_DIR=... VSPA_COMMON=... VSPA_TOOL=...   # 2. VSPA image
make -C hdzd/vspa/helper KDIR=... DEPLOYED=...                  # 3. hdz_vspa.ko
cd hdzd && ./install.sh root@BOARD
```

`DEPLOYED` is a folder with copies of the board's own `la9310rfnm.ko` and `la9310shiva.ko`. The module build checks
its symbol checksums against them.

## Run

The app needs two switches, and both are off by default: `test_card` = `on` in the app settings and `TX_ALLOWED=1` in
`/rfnm/board.conf`. Start it in the web GUI. A run ends after 5 minutes, and the stock VSPA image is then restored.

**It transmits.** The signal is 23.4 MHz wide at 2442 or 2414 MHz, at about -4 dBm. `hdz_run.sh` refuses more than
0 dBm. Check that you are allowed to transmit there, or use a cable with at least 30 dB attenuation.

Behind `/api/app/hdz/` (port 7697, loopback only):

| request | answer |
|---|---|
| `GET /status` | state, step, last error, frame lock, frame counters, CPU load |
| `GET /frame.jpg` | latest picture; `X-Frame-Seq` header, 204 = none yet |
| `POST /rx/start`, `POST /rx/stop` | start and stop a run |

`TX_ALLOWED` must be exactly `1`: with `embed` the app refuses, because it transmits on SMA A.

## Measured on a board

Over the air, antennas on both cards, about -4 dBm, December 2026, with the image version before the timing anchor:

| channel | time | frames ok | mean picture PSNR (codec limit 21.5 dB) |
|---|---|---|---|
| 2442 MHz | 60 s | 3600 of 3600 | 21.3 dB |
| 2414 MHz | 60 s | 3601 of 3601 | 19.7 dB |

The A53 load was about 0.57 of one core.

**Not tested on a board in this form:** `hdz_clock`, `install.sh` and the paths in this folder. The tests above used
the same run sequence with another program for the clock plan.

## Known limits

- With a weak signal the receiver can lose lock and needs a new acquisition, about 4 s. The timing anchor in the
  current image keeps the symbol timing, but showed no measurable gain in lock.
- The acquisition on the VSPA (`make ACQ=1`) does not fit into the program memory next to the transmitter.
- `hdz_run.sh` unloads `rfnm_qec` during a run and loads it again afterwards. After a power loss or crash in between,
  reboot the board or run `hdz_run.sh restore`.
- Never open RX on card 0 while the image transmits there: this resets the board.

## Licences

MPL-2.0 like the rest of the bundle, except the files below. Each has its own SPDX line; texts are in `LICENSES/`.

| files | licence |
|---|---|
| `vspa/helper/` (kernel module) | GPL-2.0 |
| `vspa/kernels/fft/src/hdz_fft1024_sc128.sx`, `vspa/kernels/common/decimator.h`, `vspa/board/fw/overlay/` | BSD-3-Clause OR GPL-2.0, from NXP |
| `vspa/kernels/fft/src/hdz_bitrev1024.sx`, `vspa/board/firmware.mk`, `vspa/probe/fw/` | BSD-3-Clause |
| `model/hdz_vspa.*` | MPL-2.0, after NXP's BSD-3-Clause behavioural models |
