// SPDX-License-Identifier: MPL-2.0
// fpvrxd: shared configuration and entry points of the command-line modes.
#pragma once

#include <string>

#include "rx.h"
#include "source.h"

namespace fpvrx {

struct app_config {
	// HTTP
	int port = 7696;
	int mjpeg_port = 0;              // 0 = off
	// radio / receiver
	double fs_hz = 25e6;
	double fc_hz = 2437e6;
	rx_config rx;                    // rx.fs_hz follows fs_hz
	std::string antenna = "sma_a";
	int gain_db = 0;
	bool agc = false;
	int rx_channel = 0;
	// JPEG
	int quality = 75;
	// TX gates (the adapter enforces policy + caps again)
	bool tx_enabled = false;         // --tx 1
	int tx_cap_dbm = -20;            // --tx-cap-dbm, clamped to FPVRXD_TX_HARD_CAP_DBM
	std::string boardconf = "/rfnm/board.conf";
	// test-card generator (--loopback, --gen, TX)
	synth_config synth;
	// --replay / --gen / --bench
	std::string replay_path, gen_path, dump_dir;
	bool serve = false;              // --replay FILE --serve: daemon with the replay source
	bool loop = false;
	double seconds = 2;
	int max_frames = 0;              // replay: stop after N frames (0 = all)
	// --records FILE: VSPA line records (vspa/common/fpv_rec.h) instead of IQ (src/line_source.h)
	std::string records_path;
	uint64_t ring_phys = 0x9a400000ull;   // --ring [PHYS]: the VSPA image's live record ring (src/ring_source.h)
	std::string ring_mem = "/dev/mem";    // --ring-mem FILE: a simulated ring (tools/ring_sim)
	// --vspa: "ring" plus starting/stopping the VSPA receiver (src/vspa_ctl.h)
	bool vspa = false;
	std::string vspa_script;         // --vspa-script PATH (default: vspa/fpv_vspa.sh next to the binary)
	bool vspa_autostart = true;      // --vspa-autostart 0|1
	std::string vspa_antenna = "embedded";   // FPV_VSPA_ANTENNA: card 1's RX path
	int vspa_gain_db = 20;                   // FPV_VSPA_GAIN
	std::string vspa_tx_card;        // --vspa-tx-card FILE: bench test, the image also transmits this card (card 0)
	double vspa_seconds = 0;         // --vspa-seconds S: stop by itself (default 60 with --vspa-tx-card, else never)
	double vfs_hz = 11.52e6;         // --vfs: the records' video rate
	int in_per_video = 8;            // input samples per video sample (92.16 MS/s AXIQ / 11.52)
	bool card_psnr = false;          // --psnr: score the frames against the generated test card
	int card_loop = 0;               // --card-loop N: the TX replays an N-frame card loop (card2304.cs16: 2)
	std::string to_fmt2;             // --to-fmt2 OUT: convert format-1 records to format 2 (the VSPA kernel's bit-exact model)
	bool px720 = false;              // --px720: format-2 records to the 720 grid (default: native 600 x 576; --psnr implies it)
	// board test modes (src/selfloop.cpp)
	double run_seconds = 10;         // --selfloop S / --tx-only S
	int tx_channel = 0;              // --tx-channel
	int tx_power_dbm = -100;         // --tx-power: request; the adapter clamps up to power_range.min
	std::string tx_antenna = "sma_a";
	int tx_prebuf_frames = 8;        // --tx-prebuf: looped card (multiple of 4); 0 = live generator
	bool strict_path = false;        // --strict-path: RX antenna name taken literally (e.g. loopback)
	double capture_seconds = 1.6;    // --capture-seconds: contiguous self-loop RX capture, decoded after the run (0 = off)
	std::string dump_iq;             // --dump-iq FILE: write that capture as cs16
};

// "rfnm" (live, needs WITH_RFNM), "loopback" (synthetic), "replay" (cfg.replay_path),
// "records" (cfg.records_path: VSPA line records -> line_decoder, no pal_receiver),
// "ring" (the same from the running VSPA image's record ring, cfg.ring_phys)
int run_daemon(const app_config &cfg, const std::string &source_kind);
int run_selftest(const app_config &cfg);
// board test modes: --selfloop S (TX card -> RX on another channel, --tx 0 = RX-only survey),
// --tx-only S, --probe. Each prints one JSON report; exit 0 ok, 1 failed, 2 refused/no radio.
int run_selfloop(const app_config &cfg);
int run_tx_only(const app_config &cfg);
int run_probe(const app_config &cfg);

// "samples":..,"polarity":..,... (rx_stats 1:1, no braces)
std::string rx_stats_fields(const rx_stats &s);

} // namespace fpvrx
