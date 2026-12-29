// SPDX-License-Identifier: MPL-2.0
// fpvrxd: librfnm TX adapter - a CONTINUOUS gapless feed over rfnm::tx_stream on the
// ONE process device (rfnm_device_open() in capture_rfnm.cpp, owned by the caller). Compiled only
// WITH_RFNM=1. Never opens a device.
//
// Adapted from elrsd/src/tx_rfnm.cpp, reduced to what a continuous FM carrier needs:
// no bursts, no seeks, no retunes. Feed shape = the one every measured TX in the bundle uses
// (vrtd/lorad/adsld/elrsd): one gapless stream in full packets (RFNM_USB_TX_PACKET_ELEM_CNT) from a
// feeder thread through tx_stream::write(); tx_stream's pacer holds the frontier at now + pace lead
// (device contract tx_feed_lead_ticks, never below 2 ms).
//
// Bring-up per start(): the adapter's own gates (policy, caps, power_range.min vs cap, path per
// policy) -> set_samp_rate(fs) FIRST (reclocks the DCS + sets the DAC interpolation; without it
// pos_placed rises but the DAC emits nothing, measured on a board) -> freq,
// power, path, rfic_lpf_bw (mandatory), RF_ON + STREAM_ON -> apply(TX mask alone). Session:
// tx_stream(dev, 64, RELAXED), start_earliest(&pos0), set_pace_lead_us(contract), feeder from pos0.
// With defer_session the session waits for session_start() (self-loop: TX apply -> RX apply ->
// first RX block -> session, because an RX apply after the session latched moves the TX axis).
#include "source.h"

#include <librfnm/constants.h>
#include <librfnm/device.h>
#include <librfnm/tx_stream.h>

#include <pthread.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace fpvrx {

extern std::atomic<uint32_t> g_rfnm_tx_used;   // capture_rfnm.cpp: close() parks these

namespace {

const char *fc_str(rfnm_api_failcode c) { return rfnm::device::failcode_to_string(c); }

class rfnm_radio_tx : public radio_tx {
public:
	rfnm_radio_tx(rfnm::device *dev, tx_policy pol) : dev_(dev), pol_(pol) {}
	~rfnm_radio_tx() override { stop(); }

	tx_policy policy() const override { return pol_; }

	bool start(const tx_start_params &p, tx_generator gen, std::string &err) override {
		std::lock_guard<std::mutex> l(mtx_);
		// ---- the adapter's own gates: never trust the caller ----
		if(pol_ == tx_policy::NONE) return refuse("policy none: TX refused by the adapter", err);
		if(!dev_) return refuse("no device", err);
		if(!gen) return refuse("no generator", err);
		if(rf_up_) return refuse("already running", err);
		const int cap = std::min(p.power_cap_dbm, (int)FPVRXD_TX_HARD_CAP_DBM);
		if(p.power_dbm > p.power_cap_dbm) return refuse("power " + std::to_string(p.power_dbm) + " above the cap " + std::to_string(p.power_cap_dbm), err);
		if(p.power_dbm > FPVRXD_TX_HARD_CAP_DBM) return refuse("power above the compiled hard cap " + std::to_string(FPVRXD_TX_HARD_CAP_DBM), err);
		if(!(p.fs_hz > 0)) return refuse("bad sample rate", err);
		const uint32_t ch = (uint32_t)std::max(0, p.channel);
		if(ch >= rfnm::MAX_TX_CHANNELS || ch >= dev_->get_tx_channel_count()) return refuse("tx channel " + std::to_string(ch) + " out of range", err);
		const struct rfnm_api_tx_ch *tx = dev_->get_tx_channel(ch);
		if(!tx || !tx->avail) return refuse("tx channel " + std::to_string(ch) + " not available", err);
		// path per policy: EMBED only with the embedded antenna advertised - never a fallback
		std::string a = p.antenna == "embed" || p.antenna == "embed_ant" ? "embedded" : p.antenna;
		enum rfnm_rf_path wanted = rfnm::device::string_to_rf_path(a);
		bool have_embed = false, have_wanted = false;
		std::string possible;
		for(int i = 0; i < 10 && tx->path_possible[i] != RFNM_PATH_NULL; i++) {
			enum rfnm_rf_path pp = tx->path_possible[i];
			possible += rfnm::device::rf_path_to_string(pp) + " ";
			if(pp == RFNM_PATH_EMBED_ANT) have_embed = true;
			if(pp == wanted) have_wanted = true;
		}
		enum rfnm_rf_path path;
		if(pol_ == tx_policy::EMBED) {
			if(!have_embed) return refuse("policy embed but no embedded antenna in path_possible (" + possible + ")", err);
			path = RFNM_PATH_EMBED_ANT;
		} else {
			path = have_wanted ? wanted : tx->path_preferred;
		}
		pmin_ = tx->power_range.min;
		pmax_ = (int)tx->power_range.max;
		have_range_ = true;
		// the clamp never raises the power above the caps: a board whose minimum lies above them is refused
		if(pmin_ > cap) return refuse("power_range.min " + std::to_string(pmin_) + " above the cap " + std::to_string(cap), err);
		const int pw = std::max(pmin_, std::min(std::min(pmax_, cap), p.power_dbm));
		const int64_t lo = (int64_t)std::llround(p.fc_hz);
		if(lo < tx->freq_min || lo > tx->freq_max) return refuse("LO outside the TX range", err);
		const int16_t lpf = (int16_t)(p.lpf_bw_mhz > 0 ? p.lpf_bw_mhz
		                                               : std::max<int>(1, rfnm::device::suggested_lpf_bw((uint64_t)p.fs_hz, dev_->get_hwinfo() ? &dev_->get_hwinfo()->clock : nullptr)));
		fprintf(stderr, "fpvrxd tx%u: freq %lld..%lld power_range %d..%d paths [%s] preferred %s -> path %s power %d (requested %d, cap %d) lo %.3f MHz lpf %d MHz\n", ch,
		        (long long)tx->freq_min, (long long)tx->freq_max, pmin_, pmax_, possible.c_str(), rfnm::device::rf_path_to_string(tx->path_preferred).c_str(),
		        rfnm::device::rf_path_to_string(path).c_str(), pw, p.power_dbm, cap, p.fc_hz / 1e6, (int)lpf);
		rfnm_api_failcode r;
		ch_ = ch;
		g_rfnm_tx_used |= 1u << ch;
		if((r = dev_->set_samp_rate((uint64_t)std::llround(p.fs_hz), 2000000)) != RFNM_API_OK)
			return refuse(std::string("set_samp_rate: ") + fc_str(r) + " " + dev_->get_apply_error((uint8_t)ch, true), err);
		if((r = dev_->set_tx_channel_freq(ch, lo)) != RFNM_API_OK) return refuse(std::string("set_tx_channel_freq: ") + fc_str(r), err);
		if((r = dev_->set_tx_channel_power(ch, (int8_t)pw)) != RFNM_API_OK) return refuse(std::string("set_tx_channel_power: ") + fc_str(r), err);
		if((r = dev_->set_tx_channel_path(ch, path)) != RFNM_API_OK) return refuse(std::string("set_tx_channel_path: ") + fc_str(r), err);
		if((r = dev_->set_tx_channel_rfic_lpf_bw(ch, lpf)) != RFNM_API_OK) return refuse(std::string("set_tx_channel_rfic_lpf_bw: ") + fc_str(r), err);
		if((r = dev_->set_tx_channel_status(ch, RFNM_CH_RF_ON, RFNM_CH_STREAM_ON)) != RFNM_API_OK) return refuse(std::string("set_tx_channel_status: ") + fc_str(r), err);
		if((r = dev_->apply(rfnm::tx_channel_apply_flags[ch], true, 20000000)) != RFNM_API_OK) {
			std::string e = dev_->get_apply_error((uint8_t)ch, true);
			park();
			return refuse(std::string("apply(tx): ") + fc_str(r) + " " + e, err);
		}
		tx = dev_->get_tx_channel(ch);
		power_applied_ = tx ? tx->power : pw;
		path_applied_ = rfnm::device::rf_path_to_string(tx ? tx->path : path);
		fs_ = p.fs_hz;
		lo_ = p.fc_hz;
		gen_ = std::move(gen);
		rf_up_ = true;
		last_error_.clear();
		if(p.defer_session) {
			fprintf(stderr, "fpvrxd tx%u: RF up (power %d, path %s), feed session deferred\n", ch, power_applied_, path_applied_.c_str());
			return true;
		}
		if(!session_start_locked(err)) {
			park();
			rf_up_ = false;
			return false;
		}
		return true;
	}

	bool session_start(std::string &err) override {
		std::lock_guard<std::mutex> l(mtx_);
		if(pol_ == tx_policy::NONE) return refuse("policy none: session refused by the adapter", err);
		if(!rf_up_) return refuse("session_start: RF not up", err);
		if(ts_) return refuse("session already running", err);
		return session_start_locked(err);
	}

	void stop() override {
		std::lock_guard<std::mutex> l(mtx_);
		session_stop_locked();
		if(rf_up_) park();
		rf_up_ = false;
	}

	bool running() const override {
		std::lock_guard<std::mutex> l(mtx_);
		return rf_up_;
	}

	void health(tx_health &out) override {
		std::lock_guard<std::mutex> l(mtx_);
		out = tx_health();
		out.refusals = refusals_;
		out.last_error = feed_broken_ ? feed_error_ : last_error_;
		out.samples = fed_samples_.load();
		out.writes = writes_.load();
		out.pace_lead_us = pace_lead_us_;
		out.session = ts_ != nullptr;
		out.feed_broken = feed_broken_.load();
		if(ts_) {
			rfnm::tx_stream::stats s{};
			ts_->get_stats(&s);
			out.packets = s.packets;
			out.stalls = s.stalls;
			out.drops = s.drops;
			out.lead_us = lead_us_locked();
		}
		if(session_seen_) {
			rfnm::health h{};
			if(dev_ && dev_->get_health(&h) == RFNM_API_OK) {
				// device counters are cumulative since module load: deltas since the session started
				out.pos_placed = h.tx_pos_placed - h0_.tx_pos_placed;
				out.pos_late = h.tx_pos_late - h0_.tx_pos_late;
				out.pos_stale = h.tx_pos_stale - h0_.tx_pos_stale;
				out.pos_misaligned = h.tx_pos_misaligned - h0_.tx_pos_misaligned;
				out.underruns = h.tx_underruns - h0_.tx_underruns;
				out.timed_rejects = h.tx_timed_rejects - h0_.tx_timed_rejects;
				last_h_ = h;
			} else {
				// after stop() the last snapshot taken while running stays readable
				out.pos_placed = last_h_.tx_pos_placed - h0_.tx_pos_placed;
				out.pos_late = last_h_.tx_pos_late - h0_.tx_pos_late;
				out.underruns = last_h_.tx_underruns - h0_.tx_underruns;
			}
		}
	}

	int power_applied_dbm() const override {
		std::lock_guard<std::mutex> l(mtx_);
		return power_applied_;
	}
	std::string path_applied() const override {
		std::lock_guard<std::mutex> l(mtx_);
		return path_applied_;
	}
	bool power_range(int *min_dbm, int *max_dbm) const override {
		std::lock_guard<std::mutex> l(mtx_);
		if(!have_range_) {
			const struct rfnm_api_tx_ch *tx = dev_ ? dev_->get_tx_channel(0) : nullptr;
			if(!tx) return false;
			if(min_dbm) *min_dbm = tx->power_range.min;
			if(max_dbm) *max_dbm = tx->power_range.max;
			return true;
		}
		if(min_dbm) *min_dbm = pmin_;
		if(max_dbm) *max_dbm = pmax_;
		return true;
	}
	std::string describe() const override {
		std::lock_guard<std::mutex> l(mtx_);
		char b[200];
		snprintf(b, sizeof b, "rfnm tx%u tx_stream continuous (policy %s, lo %.0f Hz, path %s, power %d, pace %u us)", ch_, tx_policy_str(pol_), lo_,
		         path_applied_.c_str(), power_applied_, pace_lead_us_);
		return b;
	}

private:
	bool refuse(const std::string &why, std::string &err) {
		refusals_++;
		last_error_ = why;
		err = why;
		fprintf(stderr, "fpvrxd tx: refused: %s\n", why.c_str());
		return false;
	}
	// RF_OFF + STREAM_AUTO on the TX mask (mtx_ held). Errors are logged, never thrown.
	void park() {
		if(!dev_) return;
		dev_->set_tx_channel_status(ch_, RFNM_CH_RF_OFF, RFNM_CH_STREAM_AUTO);
		rfnm_api_failcode r = dev_->apply(rfnm::tx_channel_apply_flags[ch_], true, 20000000);
		if(r != RFNM_API_OK) fprintf(stderr, "fpvrxd tx%u: park apply failed: %s %s\n", ch_, fc_str(r), dev_->get_apply_error((uint8_t)ch_, true).c_str());
	}

	// frontier air time - now, on the feed-sample axis (axis skew latched at session start, so a
	// re-minted t0 after a reclock cannot fake a lead of seconds - measured with elrsd)
	int64_t lead_us_locked() {
		rfnm::timing t{};
		uint64_t now = 0;
		if(dev_->get_timing(rfnm::DIR_TX, &t) != RFNM_API_OK || !t.anchored || !t.r_num || dev_->clock_now(&now) != RFNM_API_OK || now <= t.t0_ext) return lead_us_;
		double pos_now = (double)(now - t.t0_ext) * t.r_den / t.r_num + axis_skew_;
		lead_us_ = (int64_t)(((double)frontier_.load() - pos_now) * 1e6 / fs_);
		return lead_us_;
	}

	bool session_start_locked(std::string &err) {
		if(ts_) return refuse("session already running", err);
		feed_broken_ = false;
		feed_error_.clear();
		ts_ = new rfnm::tx_stream(*dev_, 64, rfnm::TX_LATENCY_POLICY_RELAXED);
		uint64_t pos = 0;
		rfnm_api_failcode r;
		if((r = ts_->start_earliest(&pos, 0, 3000)) != RFNM_API_OK) {
			delete ts_;
			ts_ = nullptr;
			return refuse(std::string("tx_stream start_earliest: ") + fc_str(r), err);
		}
		// pace lead: the device contract, never below 2 ms
		rfnm::timing t{};
		rfnm::feed_contract c{};
		if(dev_->get_timing(rfnm::DIR_TX, &t) != RFNM_API_OK || !t.anchored || !t.tick_hz || !t.r_num || dev_->get_contract(&c) != RFNM_API_OK) {
			ts_->stop();
			delete ts_;
			ts_ = nullptr;
			return refuse("get_timing(DIR_TX)/get_contract not available after start_earliest", err);
		}
		uint64_t lead_ticks = std::max<uint64_t>(c.tx_feed_lead_ticks, t.tick_hz / 500);
		pace_lead_us_ = (uint32_t)(lead_ticks * 1000000ULL / t.tick_hz);
		ts_->set_pace_lead_us(pace_lead_us_);
		uint64_t now0 = 0;
		double air_now0 = 0;
		if(dev_->clock_now(&now0) == RFNM_API_OK && now0 > t.t0_ext) air_now0 = (double)(now0 - t.t0_ext) * t.r_den / t.r_num;
		axis_skew_ = (double)pos - (air_now0 + (double)lead_ticks * t.r_den / t.r_num);
		dev_->get_health(&h0_);
		last_h_ = h0_;
		session_seen_ = true;
		frontier_ = pos;
		feed_pos_ = 0;
		feeder_stop_ = false;
		feeder_ = std::thread([this] { feeder_main(); });
		fprintf(stderr, "fpvrxd tx%u: feed session: pos0 %llu, t0 %llu epoch %u, R %u/%u, tick %llu Hz, pace %u us (contract %u ticks), packet %u samples, skew %.0f\n",
		        ch_, (unsigned long long)pos, (unsigned long long)t.t0_ext, t.epoch, t.r_num, t.r_den, (unsigned long long)t.tick_hz, pace_lead_us_,
		        c.tx_feed_lead_ticks, (unsigned)RFNM_USB_TX_PACKET_ELEM_CNT, axis_skew_);
		last_error_.clear();
		return true;
	}

	void session_stop_locked() {
		if(!ts_) return;
		feeder_stop_ = true;
		if(feeder_.joinable()) feeder_.join();
		rfnm::health h{};
		if(dev_->get_health(&h) == RFNM_API_OK) last_h_ = h;
		ts_->stop();
		delete ts_;   // reclaims the pool while the workers drain
		ts_ = nullptr;
	}

	// the feeder: generator -> one full packet -> tx_stream::write(); the pacer inside write() sleeps
	// while the frontier is ahead of now + pace lead. No lock held while writing (write blocks).
	void feeder_main() {
		pthread_setname_np(pthread_self(), "fpv-txfeed");
		const size_t pkt = (size_t)RFNM_USB_TX_PACKET_ELEM_CNT;
		std::vector<int16_t> buf(2 * pkt);
		while(!feeder_stop_.load()) {
			gen_(buf.data(), pkt, feed_pos_);
			rfnm_api_failcode r = ts_->write(buf.data(), pkt);
			if(r != RFNM_API_OK) {
				feed_error_ = std::string("tx_stream write: ") + fc_str(r);
				feed_broken_ = true;
				fprintf(stderr, "fpvrxd tx%u: feeder stopped: %s\n", ch_, feed_error_.c_str());
				break;
			}
			feed_pos_ += pkt;
			frontier_ += pkt;
			fed_samples_ += pkt;
			writes_++;
		}
	}

	rfnm::device *dev_;
	tx_policy pol_;
	mutable std::mutex mtx_;
	rfnm::tx_stream *ts_ = nullptr;
	tx_generator gen_;
	bool rf_up_ = false, have_range_ = false, session_seen_ = false;
	uint32_t ch_ = 0;
	uint32_t pace_lead_us_ = 0;
	double axis_skew_ = 0, fs_ = 25e6, lo_ = 0;
	int64_t lead_us_ = 0;
	rfnm::health h0_{}, last_h_{};
	std::thread feeder_;
	std::atomic<bool> feeder_stop_{ false }, feed_broken_{ false };
	std::atomic<uint64_t> frontier_{ 0 }, fed_samples_{ 0 }, writes_{ 0 };
	uint64_t feed_pos_ = 0;   // feeder thread only
	std::string feed_error_;
	int pmin_ = 0, pmax_ = 0, power_applied_ = 0;
	std::string path_applied_, last_error_;
	uint64_t refusals_ = 0;
};

} // namespace

radio_tx *make_rfnm_tx(void *dev_handle, tx_policy policy) {
	if(policy == tx_policy::NONE) {
		fprintf(stderr, "fpvrxd tx: board TX policy is none - no TX radio object\n");
		return nullptr;
	}
	if(!dev_handle) {
		fprintf(stderr, "fpvrxd tx: no device handle - no TX radio object\n");
		return nullptr;
	}
	return new rfnm_radio_tx(static_cast<rfnm::device *>(dev_handle), policy);
}

} // namespace fpvrx
