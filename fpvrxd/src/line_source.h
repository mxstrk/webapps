// SPDX-License-Identifier: MPL-2.0
// fpvrxd: the host half of the VSPA receive path - line records in, frames out.
//
// With the VSPA image (fpvrxd/vspa) the VSPA runs DEC/DC/DISC/VID and the
// sync/line PLL and hands the host one record per line (vspa/common/fpv_rec.h, "format 1": 32-byte
// header + FPV_REC_N raw SM16 video samples on the 11.52 MS/s video grid). What is left on the A53:
//
//   record -> SM16 -> float -> clamp + AGC from the header levels -> burst phasor, PAL V switch
//          -> chroma demod (boxcar pair), luma = video - remodulated chroma, 720-px resample
//          -> PAL-D (U/V averaged with the previous line of the field) -> frame row
//   frame  -> emitted after line 623 (or when the line number wraps), same frame_out as rx.cpp
//
// line_decoder is the per-line colour decode of rx.cpp's pal_receiver::decode_line (rx.cpp
// itself stays the reference) driven by the record header instead of the receiver's own PLL. One
// deliberate difference: the V switch over an even line gap (lost record, field sync) follows the
// parity instead of the burst phase step (see decode_line). For the A53 budget U/V are computed at
// the even pixels and interpolated (rx.cpp: every pixel; same PSNR on the G0 records).
//
// Format 2 (stage 6, the RX-only VSPA image; fpv_rec.h, vspa/kernels/chroma): the VSPA has already
// separated luma (11-tap notch) and demodulated the chroma (z at the even samples, phase relative to
// the record start). decode_line2 keeps the per-line logic (levels/AGC, burst phasor, V switch,
// reference, colour killer, PAL-D) and per pixel only a 2-tap shift and the 8-bit pack: by default
// the frame stays on the VSPA's 11.52 MHz grid (600 x 576, Cb/Cr 300 wide = frame_out::c422; the
// web viewer stretches to 4:3), or the 720 grid with line_decoder_config::native = false (PSNR
// against the test card). The format comes from each header's flags (fpv_rec_fmt).
//
// line_source is the record-side twin of sample_source: a source pushes
// records to a callback on its own thread. Implementations: the record-file replay (--records) and
// the live reader of the image's record ring in host memory (--ring, src/ring_source.h).
#pragma once

#include "rx.h"
extern "C" {
#include "../vspa/common/fpv_rec.h"
}

#include <atomic>
#include <complex>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace fpvrx {

static_assert(sizeof(fpv_rec_hdr) == 32, "fpv_rec_hdr must be 32 bytes");
static_assert(FPV_REC_BYTES == sizeof(fpv_rec_hdr) + FPV_REC_N * sizeof(uint16_t), "record slot size");   // 1536, from fpv_rec.h
static_assert(FPV_REC2_LEN == sizeof(fpv_rec_hdr) + FPV_REC2_N * sizeof(uint16_t) && FPV_REC2_SLOT >= FPV_REC2_LEN, "format-2 slot");

struct line_decoder_config {
	double vfs_hz = 11.52e6;          // VSPA video rate (record samples, t0/period units)
	uint32_t in_per_video = 8;        // input (AXIQ) samples per video sample: frame_out.sample_index unit
	double unit_hz = 11.52e6 / 32768; // one Q15 unit of the video (dphi/pi at 23.04 MS/s) in Hz, for the stats
	bool colour = true;
	bool pal_d = true;
	// format 2 only: frames on the native 11.52 MHz grid (600 x 576, Cb/Cr 300 x 576); false = the
	// BT.601 720 grid (card PSNR, --px720). Format 1 is always decoded to the 720 grid.
	bool native = true;
};

// native-grid frame of format 2: 600 samples at 11.52 MS/s = 52.08 us, centred in the 53.33 us of the
// 720 grid (0.625 us after its first pixel)
constexpr int native_width = 600;
constexpr double native_start_us = 132.0 / 13.5 + 0.625;

class line_decoder {
public:
	explicit line_decoder(const line_decoder_config &cfg = line_decoder_config());
	// one record; samples = the payload as on the wire (format 1: FPV_REC_N SM16 samples, format 2:
	// FPV_REC2_N SM16 words), the format from h.flags. on_frame runs inside push().
	void push(const fpv_rec_hdr &h, const uint16_t *samples);
	std::function<void(const frame_out &)> on_frame;
	// rx_stats as /status reports it: lines = records, lines_missed = records lost (seq gaps),
	// field_resyncs = unexpected line numbers, levels/period/polarity/locks from the last header.
	// edge_jitter_ns and snr_db are not in the record (NaN -> null in JSON).
	const rx_stats &stats() const { return st_; }
	uint64_t records() const { return records_; }
	uint64_t seq_gaps() const { return seq_gaps_; }     // gap events (st_.lines_missed counts records)
	uint64_t bad() const { return bad_; }               // records rejected (line/row out of range)
	uint64_t video_index() const { return (uint64_t)vend_; }   // absolute video index after the last record

private:
	void decode_line(int line, double t0, double spus);
	void decode_line2(int line, double t0, double spus, const uint16_t *p);
	void burst_update(int line, std::complex<double> zb);
	void setup_frame(int w, bool c422);
	void emit();
	line_decoder_config cfg_;
	rx_stats st_;
	uint64_t records_ = 0, seq_gaps_ = 0, bad_ = 0;
	// the current record is the "video buffer" (raw SM16, valid during push())
	const uint16_t *raw_ = nullptr;
	int64_t vbase_ = 0, vend_ = 0, vfirst_ = -1;
	uint32_t last_s0_ = 0, last_seq_ = 0;
	int64_t s0_hi_ = 0;
	bool have_s0_ = false, have_seq_ = false;
	int last_line_ = 0;
	int pol_ = 1;
	double sync_ = 0, blank_ = 0;
	// colour state (rx.cpp)
	std::complex<double> ref_{0, 0}, prev_burst_{0, 0};
	int sw_ = 1;
	int pb_line_ = 0, pb_sw_ = 1;     // line and V switch of the previous burst
	double burst_avg_ = 0;
	std::vector<float> lu_, lv_, prev_u_, prev_v_, py_, ca_;   // U/V at the even pixels (361), luma (720)
	int prev_row_ = -10;
	static constexpr int P_ = 16;     // zero history in front of mr_/tr_ (>= L1 + L2 of 11.52 MS/s: 11)
	std::vector<float> wy_, wc_, ws_, wl_;
	std::vector<float> mr_, mi_, tr_, ti_, zr_, zi_;   // mixed, first boxcar, chroma (re/im)
	std::vector<float> rot_c_, rot_s_;                // e^{j i dth}
	// format 2
	int32_t blank_int_ = 0;
	std::vector<float> lum_, z2r_, z2i_;
	// frame
	frame_out fr_;
	int rows_f1_ = 0, rows_f2_ = 0;
};

// ---- record sources ------------------------------------------------------------------------------
// live ring only (src/ring_source.h): the ring head's counters and the reader's own
struct ring_status {
	bool valid = false;            // the source is a ring
	bool live = false;             // the image's heartbeat moves
	const char *state = "no_ring"; // live | stopped (head there, not moving) | no_ring | bad_ring
	uint32_t format = 0, slots = 0;
	uint32_t prod = 0, rx_ovr = 0, tx_under = 0, lines = 0, cyc_line_max = 0, sync_state = 0, reacqs = 0, rx_done = 0;
	uint64_t lapped = 0, image_lost = 0, restarts = 0;
};
struct line_source_stats {
	uint64_t records = 0;     // delivered
	uint64_t bytes = 0;
	uint64_t drops = 0;       // records the source knows it lost (ring overrun; file: torn tail)
	uint64_t reads = 0;
	bool eof = false;
	ring_status ring;
};

class line_source {
public:
	virtual ~line_source() {}
	virtual double vfs_hz() const = 0;
	// blocking; returns when stop is set or the source ends. false = setup failure (logged).
	virtual bool run(std::atomic<bool> &stop, const std::function<void(const fpv_rec_hdr &, const uint16_t *)> &cb) = 0;
	virtual void stats(line_source_stats &out) const = 0;
	virtual std::string describe() const = 0;
	virtual const char *kind() const = 0;   // "records" | "ring"
};

// record dump: back-to-back slots, FPV_REC_BYTES (format 1: vspa/model g0's records.bin, fpv_img.py from
// a format-1 image) or FPV_REC2_SLOT (format 2: the RX-only image, image/host/fpv_vec fmt 2). The
// format is taken from the first record's flags; the file must not mix formats.
struct record_replay_config {
	std::string path;
	double vfs_hz = 11.52e6;
	bool realtime = false;    // pace to the wall clock by the records' s0 (daemon mode)
	bool loop = false;        // restart at EOF (the decoder sees a seq/s0 jump)
};
line_source *make_record_replay_source(const record_replay_config &cfg);

// slot size of a record file whose first header has these flags (0 = unknown format)
size_t record_slot_bytes(uint32_t flags);

// Ideal records straight from the test card (composite_gen at vfs, FM-scaled to Q15 units, exact
// 0H/period/levels in the header) - no VSPA chain. For the selftest and the host CPU measurement.
// Calls cb for every record of `frames` frames, in line order.
void synth_records(int frames, double vfs_hz, double dev_pp_hz, int polarity,
                   const std::function<void(const fpv_rec_hdr &, const uint16_t *)> &cb);

// PSNR of a decoded frame against the generated test card (as vspa/model g0 and the selftest score:
// Y over x 16..703, Cb/Cr over the colour-bar rows 0..383; the frame number from sample_index at
// in_fs, best of +-1). Returns Y, writes Cb/Cr.
// loop_frames > 0: the source replays a card loop of that many frames (e.g. card2304.cs16 = 2), so frame fn is
// scored against card frame fn % loop_frames (±1) instead of fn (±1).
double card_psnr(const frame_out &f, double in_fs_hz, double *cb, double *cr, int loop_frames = 0);

} // namespace fpvrx
