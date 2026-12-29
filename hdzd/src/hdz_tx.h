// SPDX-License-Identifier: MPL-2.0
// hdzd: HDZ-B frame generator (SPEC.md §5, §7) and the bench test channel.
//
//   picture nibbles (334 800 per frame, from picture_nibbles()) -> scramble -> 16QAM cells
//   sync (13 symbols) + info (2 symbols) + picture symbols, pilots of the global phase
//   -> IFFT 1024 + CP 32 -> cs16 at 27 MS/s, unit-RMS symbol at 4096 LSB RMS
//
// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
#pragma once

#include "hdz_phy.h"

#include <functional>
#include <memory>
#include <random>
#include <string>
#include <vector>

namespace hdz {

// The ONE place where the picture enters the modem: hdz_pic_encode(hdz_testcard(frame_counter)).
// Contract: fills nib with exactly PIC_NIBBLES values 0..15 (nibble convention of hdz_phy.h), unscrambled.
void picture_nibbles(uint64_t frame_counter, std::vector<uint8_t> &nib);
using PicSource = std::function<void(uint64_t frame_counter, std::vector<uint8_t> &nib)>;

class Tx {
public:
	explicit Tx(PicSource src = picture_nibbles);
	// Generate the next frame and APPEND its L*1056 samples to iq (I,Q interleaved int16).
	// Returns L.
	int next_frame(std::vector<int16_t> &iq);
	uint64_t frame_counter() const { return fc_; }        // counter of the NEXT frame
	uint64_t global_symbol() const { return gsym_; }      // global count of the next symbol
	const std::vector<uint8_t> &nibbles() const { return nib_; }   // picture of the last frame
	int clipped() const { return clipped_; }              // samples clipped so far

	// frequency-domain cells of one symbol (bins, unshifted, not yet scaled) - also used by tests
	static void build_symbol(int p, const uint8_t *data_m_or_nib, bool qam, cf *bins);

	// TX pre-emphasis for a downstream integer interpolator (e.g. the VSPA ×2 with hb54 to the 54 MS/s DAC):
	// every carrier K is multiplied by 1/|H(K*DF)|, H = the interpolator's response at fs_out = L*27 MS/s,
	// normalised to H(0) = 1. Free on the host (frequency domain). Empty taps switch it off.
	void set_preemph(const std::vector<float> &interp_taps, int L);
	static std::vector<float> preemph_gains(const std::vector<float> &interp_taps, int L);   // per K+444
	bool preemph() const { return !pe_.empty(); }

private:
	PicSource src_;
	Fft fft_;
	uint64_t fc_ = 0, gsym_ = 0;
	std::vector<uint8_t> nib_;
	int clipped_ = 0;
	std::vector<float> pe_;   // per FFT bin, empty = off
	void emit(const cf *bins, std::vector<int16_t> &iq);
};

// Bench channel (host tests only): 2-tap multipath at the TX rate, SFO as a drifting fractional
// delay, CFO, AWGN. CNR per SPEC §8: signal power / noise power, both over the 27 MS/s band;
// when the channel runs at a higher rate fs_rx the per-sample noise variance is scaled by
// fs_rx/27e6 so the noise in the 27 MHz band is the same.
struct ChannelCfg {
	double fs = FS;            // rate of the samples given to the channel
	double cnr_db = 99;        // >= 99: no noise
	double cfo_hz = 0;
	double sfo_ppm = 0;        // > 0: receiver clock fast, the RX sees 1056*(1+e) samples per symbol
	double sig_power = 1;      // mean |x|^2 of the input (measured by the caller, at the channel input)
	int mp_delay = 0;          // second tap delay (samples at fs), 0 = off
	cf mp_gain = cf(0, 0);
	uint32_t seed = 1;
};

class FracResampler;   // hdz_resample.h

class Channel {
public:
	explicit Channel(const ChannelCfg &c);
	~Channel();
	void process(const cf *in, size_t n, std::vector<cf> &out);   // appends to out
private:
	ChannelCfg c_;
	std::vector<cf> mp_hist_;
	FracResampler *sfo_ = nullptr;
	std::mt19937 rng_;
	std::normal_distribution<float> nd_{0.f, 1.f};
	double ph_ = 0;
	float sigma_ = 0;
	std::vector<cf> tmp_, tmp2_;
};

// Loop bench (host tests only; used by tools/hdz_loop and the selftest):
// Tx -> [Resampler 27 -> radio rate] -> Channel -> [Resampler radio rate -> 27] -> Rx.
// Frame 0 is the acquisition frame; frames 1 .. frames-1 are "expected".
struct LoopCfg {
	int frames = 12;
	double radio_fs = 0;       // 0: channel at 27 MS/s; else 54e6 (primary board path), 40.5e6, 30.72e6, ...
	// Resampler taps (prototypes for Resampler(L, M, taps)); empty = automatic: hb54_taps() at 54 MS/s
	// (both directions), else Resampler::design() (Kaiser). kaiser54 forces the Kaiser design at 54 too.
	std::vector<float> up_taps, dn_taps;
	bool kaiser54 = false;
	int tx_preemph = -1;       // -1 auto: on iff the TX interpolator is hb54 (54 MS/s); 0 off; 1 on
	int cs8_rms = 0;           // > 0: quantise the 27 MS/s TX buffer to cs8 with this RMS (LSB, picture symbols)
	                           //      before the interpolator, as in the board's DDR loop; clip at +-127
	ChannelCfg ch;             // fs and sig_power are filled in by loop_run
	size_t chunk = 8192;       // RX push size (samples at the RX input rate)
	bool rx_cs16 = true;       // quantise the RX input to cs16 and use Rx::push(int16_t*), as on the board
	bool verbose = false;
	bool psnr = false;         // decode locked frames, PSNR vs the TX source picture and vs the encoder's
	                           // own reconstruction (tx source = hdz_testcard, as picture_nibbles())
	std::string ppm_path;      // if set (and psnr): write the last locked decoded frame there (P6)
	// ADC level: < 0 scales the received signal (signal + noise, measured over frame 0) to this RMS in dBFS
	// (complex RMS re 32767) at the radio rate and quantises it there to cs16, clipping at +-32767 (the ADC).
	// 0 = as before: TX level (4096 LSB RMS = -18.1 dBFS) and cs16 after the float ÷L.
	double rx_dbfs = 0;
	// receiver under test; empty = the float reference Rx. A receiver whose input_fs() equals radio_fs
	// (model/RxFx at 54 MS/s) gets the ADC samples directly and does its own decimation.
	std::function<std::unique_ptr<class RxBase>(const struct RxConfig &)> rx_factory;
};
struct LoopResult {
	int expected = 0;          // frames 1 .. frames-1
	int locked = 0;            // of those: frame sync + info CRC ok, counter matches
	int rx_frames = 0, rx_info_ok = 0;
	double cells = 0, cell_err = 0;   // over locked frames
	double mer_db = 0;         // mean of the locked frames' MER
	double rx_seconds = 0;     // wall time inside Rx::push
	double rs_seconds = 0;     // wall time of the RX-side resampler
	double signal_seconds = 0; // duration of the signal at 27 MS/s
	bool bit_exact = false;    // every locked frame without a single cell error, and locked == expected
	int tx_clipped = 0;
	bool preemph = false;      // pre-emphasis was on
	double cs8_clip = 0;       // fraction of cs8 components clipped
	double tx_interp_gain_db = 0;
	// PSNR (psnr = true), mean-MSE over the locked frames, dB; 99 = identical
	double psnr_y = 0, psnr_cb = 0, psnr_cr = 0;            // decoded vs TX source picture
	double psnr_codec_y = 0, psnr_codec_cb = 0, psnr_codec_cr = 0;   // encoder reconstruction vs source
	double psnr_ch_y = 0;                                   // decoded vs encoder reconstruction (channel only)
	bool recon_exact = false;  // every locked frame decodes to exactly the encoder's reconstruction
	double adc_clip = 0;       // fraction of ADC components clipped (rx_dbfs path)
	double cfo_hz = 0, sfo_ppm = 0;   // receiver's final estimates
	uint64_t acquisitions = 0, sync_miss = 0;
};
LoopResult loop_run(const LoopCfg &cfg);

}  // namespace hdz
