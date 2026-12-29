// SPDX-License-Identifier: MPL-2.0
// fpvrxd: sample sources (cs16 in) and the continuous TX interface (cs16 out).
//
// The daemon only ever talks to these interfaces. Host-buildable implementations: the cs16
// replay source, the synthetic test-card source (--loopback) and the test-card stream used
// by --gen, the selftest and as the TX generator. The librfnm adapters live in
// src/capture_rfnm.cpp and src/tx_rfnm.cpp (WITH_RFNM=1 only); in host
// builds src/rfnm_stubs.cpp provides the same factories, which return nullptr with
// "built without librfnm". Never include librfnm headers here.
//
// Contract (same as elrsd): a source pushes raw cs16 blocks to a callback on ITS OWN thread and
// reports the absolute sample index of block[0] on the source clock (fs); a gap in the index
// is a drop. The callback must not block for long (the daemon copies into a bounded queue).
#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>

namespace fpvrx {

// ---- RX -------------------------------------------------------------------------------------
struct source_block {
	const int16_t *iq;        // interleaved I,Q int16, `count` complex samples
	size_t count;
	uint64_t sample_index;    // absolute index of iq[0] on the source clock
	int64_t ts_ns;            // device timestamp of iq[0] if known, else -1
};

struct source_stats {
	uint64_t samples = 0;     // delivered complex samples
	uint64_t drops = 0;       // discontinuities / dropped blocks (device counter or index gaps)
	uint64_t reads = 0;
	uint64_t empty_reads = 0; // live only: consecutive-empty watchdog input
	bool eof = false;         // replay: file exhausted
};

class sample_source {
public:
	virtual ~sample_source() {}
	virtual double fs_hz() const = 0;
	virtual double fc_hz() const = 0;
	// blocking; returns when stop is set or the source ends. false = setup failure (logged).
	virtual bool run(std::atomic<bool> &stop, const std::function<void(const source_block &)> &cb) = 0;
	virtual void stats(source_stats &out) const = 0;
	virtual std::string describe() const = 0;
	virtual const char *kind() const = 0;      // "rfnm" | "replay" | "loopback"
};

// cs16 file (int16 LE interleaved I,Q)
struct replay_config {
	std::string path;
	double fs_hz = 25e6;
	double fc_hz = 0;
	size_t block_samples = 65536;
	bool realtime = false;           // pace to the wall clock (daemon mode); default as fast as possible
	bool loop = false;               // restart at EOF (sample_index keeps counting, no drop reported)
};
sample_source *make_replay_source(const replay_config &cfg);

// synthetic: the test card -> PAL composite -> FM -> (optional AWGN) at fs, paced to the wall
// clock (--loopback). Same generator chain as --gen and the selftest.
struct synth_config {
	double fs_hz = 25e6;
	double dev_pp_hz = 8e6;          // FM deviation sync tip .. peak white
	double offset_hz = 0;            // carrier offset in the IQ
	float amplitude = 0.5f;          // of full scale
	double cnr_db = 40;              // AWGN in the fs bandwidth; >= 200 = no noise
	bool conj = false;               // negate Q (inverted spectrum, like the host TCP capture path)
	size_t block_samples = 65536;
	bool realtime = true;
	uint32_t seed = 1;
};
sample_source *make_synth_source(const synth_config &cfg);
// the same chain as a plain generator: n complex samples continuing the stream (for --gen,
// the selftest and as a tx_generator). One object per stream, not thread-safe.
class card_stream {
public:
	explicit card_stream(const synth_config &cfg);
	~card_stream();
	card_stream(const card_stream &) = delete;
	card_stream &operator=(const card_stream &) = delete;
	void generate(int16_t *iq, size_t n);
	uint64_t position() const;

private:
	struct impl;
	impl *p_;
};

// ---- RFNM device + live RX (src/capture_rfnm.cpp) ----------------------------------------------
// ONE rfnm::device per process, opened by the daemon (TRANSPORT_LOCAL, CS16, set_samp_rate(fs)),
// shared by the RX source and the TX adapter. void* keeps this header librfnm-free.
void *rfnm_device_open(double fs_hz, std::string &error);   // nullptr + error on failure / host build
void rfnm_device_close(void *dev);                          // parks the TX/RX channels this process used, deletes
// JSON object with the device's RX/TX channel table (avail, freq/gain/power ranges, paths) -
// what the self-loop and --tx-only print before touching anything. "{}" in host builds.
std::string rfnm_device_describe(void *dev);
struct rfnm_rx_config {
	double fs_hz = 25e6;             // must equal the opened rate
	double fc_hz = 2437e6;           // LO; the FM carrier may sit at an offset (rx_config.nco_hz)
	int gain_db = 0;
	bool agc = false;
	std::string antenna = "sma_a";
	int channel = 0;                 // RX channel index (card 1 for the self-loop)
	bool strict_path = false;        // use antenna literally (no fallback to path_preferred)
	bool park_tx = true;             // park TX ch0 before the RX apply (off for the self-loop)
	int empty_read_limit = 300;
};
sample_source *make_rfnm_rx_source(const rfnm_rx_config &cfg, void *dev);

// ---- TX (src/tx_rfnm.cpp): continuous stream filled by a generator -----------------------------
#ifndef FPVRXD_TX_HARD_CAP_DBM
#define FPVRXD_TX_HARD_CAP_DBM 0    // compile-time ceiling; the adapter enforces it again
#endif

enum class tx_policy : uint8_t { NONE = 0, EMBED = 1, ALL = 2 };   // == vsg_tx_policy
const char *tx_policy_str(tx_policy p);
// /rfnm/board.conf TX_ALLOWED (rfnm_boardconf.h); missing file = NONE
tx_policy tx_policy_from_boardconf(const char *path = "/rfnm/board.conf", std::string *board = nullptr);

struct tx_start_params {
	double fs_hz = 25e6;
	double fc_hz = 2437e6;           // LO
	int power_dbm = -60;             // requested; clamped to [range.min, min(range.max, cap, hard cap)]
	int power_cap_dbm = -20;         // runtime cap; a board whose range.min > cap is refused
	std::string antenna = "sma_a";   // EMBED policy forces the embedded antenna or refuses
	int channel = 0;                 // TX channel index
	int lpf_bw_mhz = 0;              // 0 = derived from fs
	// RF up only, the feed session (tx_stream start_earliest + feeder) waits for session_start().
	// The self-loop needs this: an RX apply on the same device after the TX session latched its
	// anchor moves the TX axis (every packet late), so the order is TX apply -> RX apply ->
	// first RX block -> session_start().
	bool defer_session = false;
};

// fills `count` complex samples (interleaved int16) of the continuous stream starting at feed
// position `pos` (samples since start). Runs on the adapter's feeder thread; must be fast.
using tx_generator = std::function<void(int16_t *iq, size_t count, uint64_t pos)>;

struct tx_health {
	uint64_t samples = 0;            // written to the device
	uint64_t writes = 0;
	uint64_t underruns = 0;          // feeder late / device starved
	uint64_t drops = 0;
	uint64_t refusals = 0;           // start() refused by the adapter's own gates
	int64_t lead_us = 0;             // last: feed frontier air time - now
	std::string last_error;
	// tx_stream host counters of the current session
	uint64_t packets = 0, stalls = 0;
	// device counters, deltas since the session started (rfnm::health): placed = samples that
	// reached the DAC ring; late/stale/misaligned = feed the device threw away
	uint64_t pos_placed = 0, pos_late = 0, pos_stale = 0, pos_misaligned = 0, timed_rejects = 0;
	uint32_t pace_lead_us = 0;       // the session's pace lead (device contract, >= 2 ms)
	bool session = false;            // a feed session is running
	bool feed_broken = false;        // the feeder stopped on a device error (last_error)
};

class radio_tx {
public:
	virtual ~radio_tx() {}
	virtual tx_policy policy() const = 0;
	// RF up (freq/power/path/lpf, RF_ON, apply) + feeder thread pulling from gen. false + err on
	// any refusal (policy, cap, path, device).
	virtual bool start(const tx_start_params &p, tx_generator gen, std::string &err) = 0;
	// starts the feed session after start() with defer_session; false + err when RF is not up
	virtual bool session_start(std::string &err) {
		err = "session_start not supported";
		return false;
	}
	virtual void stop() = 0;                       // feeder stop, RF_OFF, apply; idempotent
	virtual bool running() const = 0;
	virtual void health(tx_health &out) = 0;
	virtual int power_applied_dbm() const = 0;
	virtual std::string path_applied() const = 0;
	virtual bool power_range(int *min_dbm, int *max_dbm) const { (void)min_dbm; (void)max_dbm; return false; }
	virtual std::string describe() const = 0;
};
// nullptr in host builds and when policy == NONE
radio_tx *make_rfnm_tx(void *dev, tx_policy policy);

} // namespace fpvrx
