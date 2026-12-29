// SPDX-License-Identifier: MPL-2.0
// fpvrxd: librfnm RX source + the process-wide device open/close/describe.
// Compiled only WITH_RFNM=1 (the Makefile swaps in src/rfnm_stubs.cpp otherwise). Together with
// src/tx_rfnm.cpp the only file that includes librfnm.
//
// Adapted from elrsd/src/capture_rfnm.cpp: same open sequence (TRANSPORT_LOCAL,
// CS16, set_samp_rate at rest, stale RX channels recovered, TX ch0 parked on its own apply mask),
// same discontinuity rule (device timestamp vs sample count). Differences: any RX channel index
// (the second radio card is RX channel 1), the channels this process enabled are tracked
// so rfnm_device_close() parks exactly those, and rfnm_device_describe() prints the channel table.
#include "source.h"

#include <librfnm/constants.h>
#include <librfnm/device.h>
#include <librfnm/rx_stream.h>

#include <algorithm>
#include <atomic>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

namespace fpvrx {

// channels this process enabled (bit = channel index); tx_rfnm.cpp marks its TX channels
std::atomic<uint32_t> g_rfnm_rx_used{ 0 }, g_rfnm_tx_used{ 0 };

namespace {

const char *fc_str(rfnm_api_failcode c) { return rfnm::device::failcode_to_string(c); }

// takes a copy: the channel structs are packed, a pointer into them may be unaligned
std::string paths_json(const std::vector<enum rfnm_rf_path> &pp) {
	std::string j = "[";
	for(size_t i = 0; i < pp.size() && pp[i] != RFNM_PATH_NULL; i++) j += std::string(i ? "," : "") + "\"" + rfnm::device::rf_path_to_string(pp[i]) + "\"";
	return j + "]";
}

// antenna name -> RF path advertised by the channel; unknown/unoffered -> preferred.
// strict: the name is taken literally (unknown -> NULL = refuse, unadvertised -> the apply decides)
enum rfnm_rf_path resolve_rx_path(const struct rfnm_api_rx_ch *rx, const std::string &antenna, bool strict) {
	std::string avail;
	for(int i = 0; i < 10 && rx->path_possible[i] != RFNM_PATH_NULL; i++) avail += " " + rfnm::device::rf_path_to_string(rx->path_possible[i]);
	fprintf(stderr, "fpvrxd: rx antenna paths available:%s; preferred %s\n", avail.c_str(), rfnm::device::rf_path_to_string(rx->path_preferred).c_str());
	if(antenna.empty()) return rx->path_preferred;
	// the sysfs name of the on-board antenna is embed_ant, librfnm calls it "embedded"
	std::string a = antenna == "embed" || antenna == "embed_ant" ? "embedded" : antenna;
	enum rfnm_rf_path wanted = rfnm::device::string_to_rf_path(a);
	if(wanted == RFNM_PATH_NULL) {
		if(strict) {
			fprintf(stderr, "fpvrxd: rx path '%s' not understood (strict): refusing\n", antenna.c_str());
			return RFNM_PATH_NULL;
		}
		fprintf(stderr, "fpvrxd: antenna '%s' not understood, using preferred\n", antenna.c_str());
		return rx->path_preferred;
	}
	for(int i = 0; i < 10 && rx->path_possible[i] != RFNM_PATH_NULL; i++)
		if(rx->path_possible[i] == wanted) return wanted;
	if(strict) {
		fprintf(stderr, "fpvrxd: rx path '%s' not advertised (strict): using it anyway, the apply decides\n", antenna.c_str());
		return wanted;
	}
	fprintf(stderr, "fpvrxd: antenna '%s' not offered by this channel, using preferred\n", antenna.c_str());
	return rx->path_preferred;
}

void park_tx_channel(rfnm::device *dev, uint32_t ch, double fc_hint) {
	const struct rfnm_api_tx_ch *tx = dev->get_tx_channel(ch);
	if(!tx || !tx->avail) return;
	// an in-range frequency: a freshly booted TX chain at 0 MHz gets the whole apply rejected
	int64_t f = (int64_t)fc_hint;
	if(f < tx->freq_min || f > tx->freq_max) f = tx->freq_min;
	dev->set_tx_channel_freq(ch, f);
	dev->set_tx_channel_status(ch, RFNM_CH_RF_OFF, RFNM_CH_STREAM_OFF);
	rfnm_api_failcode err = dev->apply(rfnm::tx_channel_apply_flags[ch], true, 20000000);   // TX mask alone
	if(err) fprintf(stderr, "fpvrxd: TX%u park apply: %s (continuing)\n", ch, fc_str(err));
}

class rfnm_rx_source : public sample_source {
public:
	rfnm_rx_source(const rfnm_rx_config &cfg, rfnm::device *dev) : cfg_(cfg), dev_(dev) {}
	double fs_hz() const override { return cfg_.fs_hz; }
	double fc_hz() const override { return cfg_.fc_hz; }
	const char *kind() const override { return "rfnm"; }
	std::string describe() const override {
		char b[200];
		snprintf(b, sizeof b, "rfnm rx%d fs=%.0f fc=%.0f gain=%d agc=%d antenna=%s", cfg_.channel, cfg_.fs_hz, cfg_.fc_hz, gain_applied_.load(), (int)cfg_.agc,
		         path_applied_.empty() ? cfg_.antenna.c_str() : path_applied_.c_str());
		return b;
	}
	void stats(source_stats &out) const override {
		out.samples = samples_.load();
		out.drops = drops_.load();
		out.reads = reads_.load();
		out.empty_reads = empty_.load();
		out.eof = false;
	}

	bool run(std::atomic<bool> &stop, const std::function<void(const source_block &)> &cb) override {
		if(!dev_) {
			fprintf(stderr, "fpvrxd: rfnm rx: no device handle\n");
			return false;
		}
		rfnm_api_failcode err;
		// TX ch0 parked first (an enabled TX chain from a dead session puts the device into
		// duplex). Off in the self-loop: there the TX is live on purpose and was applied first.
		if(cfg_.park_tx) park_tx_channel(dev_, 0, cfg_.fc_hz);
		const uint32_t ch = (uint32_t)std::max(0, cfg_.channel);
		if(ch >= rfnm::MAX_RX_CHANNELS || ch >= dev_->get_rx_channel_count()) {
			fprintf(stderr, "fpvrxd: rfnm rx: channel %u out of range (%u channels)\n", ch, dev_->get_rx_channel_count());
			return false;
		}
		const struct rfnm_api_rx_ch *rx = dev_->get_rx_channel(ch);
		if(!rx || !rx->avail) {
			fprintf(stderr, "fpvrxd: rfnm rx: get_rx_channel(%u) failed / not available\n", ch);
			return false;
		}
		int gain = std::max<int>(rx->gain_range.min, std::min<int>(rx->gain_range.max, cfg_.gain_db));
		if(gain != cfg_.gain_db) fprintf(stderr, "fpvrxd: rx gain %d outside %d..%d, clamped to %d\n", cfg_.gain_db, rx->gain_range.min, rx->gain_range.max, gain);
		enum rfnm_rf_path path = resolve_rx_path(rx, cfg_.antenna, cfg_.strict_path);
		if(path == RFNM_PATH_NULL) return false;
		g_rfnm_rx_used |= 1u << ch;
		dev_->set_rx_channel_status(ch, RFNM_CH_RF_OFF, RFNM_CH_STREAM_AUTO);
		dev_->set_rx_channel_freq(ch, (int64_t)cfg_.fc_hz);
		dev_->set_rx_channel_gain(ch, (int8_t)gain);
		dev_->set_rx_channel_agc(ch, cfg_.agc ? RFNM_AGC_DEFAULT : RFNM_AGC_OFF);
		dev_->set_rx_channel_path(ch, path);
		dev_->set_rx_channel_rfic_lpf_bw(ch, rfnm::device::suggested_lpf_bw((uint64_t)cfg_.fs_hz, dev_->get_hwinfo() ? &dev_->get_hwinfo()->clock : nullptr));
		err = dev_->apply(rfnm::rx_channel_apply_flags[ch], true, 20000000);   // RX mask only, never combined with TX
		if(err) {
			fprintf(stderr, "fpvrxd: rfnm rx%u: apply: %s %s\n", ch, fc_str(err), dev_->get_apply_error((uint8_t)ch, false).c_str());
			apply_error_ = std::string(fc_str(err)) + " " + dev_->get_apply_error((uint8_t)ch, false);
			return false;
		}
		rx = dev_->get_rx_channel(ch);
		gain_applied_ = rx ? rx->gain : gain;
		path_applied_ = rfnm::device::rf_path_to_string(rx ? rx->path : path);
		fprintf(stderr, "fpvrxd: rfnm rx%u: path %s gain %d fc %.3f MHz fs %.3f MSps lpf %d MHz\n", ch, path_applied_.c_str(), gain_applied_.load(),
		        cfg_.fc_hz / 1e6, cfg_.fs_hz / 1e6, rx ? rx->rfic_lpf_bw : -1);

		std::unique_ptr<rfnm::rx_stream> stream(dev_->rx_stream_create(rfnm::channel_flags[ch]));
		if(!stream) {
			fprintf(stderr, "fpvrxd: rfnm rx: rx_stream_create failed\n");
			park_rx();
			return false;
		}
		err = stream->start();
		if(err) {
			fprintf(stderr, "fpvrxd: rfnm rx: stream start: %s\n", fc_str(err));
			park_rx();
			return false;
		}
		const size_t B = 65536;
		std::vector<int16_t> raw(B * 2);
		void *buffs[1] = { raw.data() };
		int dry = 0;
		uint64_t index = 0, expect_ts = 0;
		bool have_ts = false, ok = true;
		const double ns_per_sample = 1e9 / cfg_.fs_hz;
		while(!stop) {
			size_t n = 0;
			uint64_t ts = 0;
			rfnm_api_failcode r = stream->read(buffs, B, n, ts, 100000);
			reads_++;
			if(r != RFNM_API_OK || !n) {
				empty_++;
				// timeouts are normal; a stream that stays silent (unplug/reset/wedge) ends run()
				// with false so systemd Restart=on-failure brings the daemon back
				if(++dry >= cfg_.empty_read_limit) {
					fprintf(stderr, "fpvrxd: rfnm rx: no samples for %d reads (last: %s), giving up\n", dry, fc_str(r));
					ok = false;
					break;
				}
				continue;
			}
			dry = 0;
			// discontinuity = the device timestamp jumps by more than half a block against the
			// sample count; the sample clock skips with it so the receiver's index stays true
			if(have_ts) {
				double gap_ns = (double)ts - (double)expect_ts;
				if(gap_ns > 0.5 * n * ns_per_sample || gap_ns < -0.5 * n * ns_per_sample) {
					drops_++;
					if(gap_ns > 0) index += (uint64_t)(gap_ns / ns_per_sample);
				}
			}
			have_ts = true;
			expect_ts = ts + (uint64_t)(n * ns_per_sample);
			source_block b;
			b.iq = raw.data();
			b.count = n;
			b.sample_index = index;
			b.ts_ns = (int64_t)ts;
			cb(b);
			index += n;
			samples_ += n;
		}
		stream->stop();
		park_rx();
		return ok;
	}

private:
	// RX RF_OFF + STREAM_AUTO on this channel's mask; run() may be called again afterwards
	void park_rx() {
		const uint32_t ch = (uint32_t)std::max(0, cfg_.channel);
		dev_->set_rx_channel_status(ch, RFNM_CH_RF_OFF, RFNM_CH_STREAM_AUTO);
		rfnm_api_failcode err = dev_->apply(rfnm::rx_channel_apply_flags[ch], true, 20000000);
		if(err) fprintf(stderr, "fpvrxd: rfnm rx%u: RF_OFF apply: %s\n", ch, fc_str(err));
	}

	rfnm_rx_config cfg_;
	rfnm::device *dev_;
	std::atomic<uint64_t> samples_{ 0 }, drops_{ 0 }, reads_{ 0 }, empty_{ 0 };
	std::atomic<int> gain_applied_{ 0 };
	std::string path_applied_, apply_error_;
};

} // namespace

// the one rfnm::device per process: TRANSPORT_LOCAL, CS16, rate at rest, stale RX channels
// recovered, TX ch0 parked - shared by the RX source and the TX adapter
void *rfnm_device_open(double fs_hz, std::string &error) {
	rfnm::device *dev = nullptr;
	try {
		dev = new rfnm::device(rfnm::TRANSPORT_LOCAL, "");
	} catch(const std::exception &e) {
		error = std::string("device open failed: ") + e.what();
		return nullptr;
	}
	rfnm_api_failcode err = dev->set_stream_format(rfnm::STREAM_FORMAT_CS16);
	if(err) {
		error = std::string("set_stream_format: ") + fc_str(err);
		delete dev;
		return nullptr;
	}
	err = dev->set_samp_rate((uint64_t)fs_hz, 2000000);   // 2nd arg = timeout_us; rate only at rest
	if(err) {
		error = std::string("set_samp_rate: ") + fc_str(err) + " " + dev->get_apply_error(0, false);
		delete dev;
		return nullptr;
	}
	// channels a killed session left enabled block stream creation; the driver's sweep applies
	// only those (an all-channel mask names never-configured channels and fails the apply)
	err = dev->rx_disable_stale_channels(20000000);
	if(err) {
		error = std::string("rx_disable_stale_channels: ") + fc_str(err);
		delete dev;
		return nullptr;
	}
	park_tx_channel(dev, 0, 2437e6);
	return dev;
}

void rfnm_device_close(void *handle) {
	rfnm::device *dev = static_cast<rfnm::device *>(handle);
	if(!dev) return;
	uint32_t rxm = g_rfnm_rx_used.exchange(0), txm = g_rfnm_tx_used.exchange(0) | 1u;   // TX ch0 was parked at open
	for(uint32_t ch = 0; ch < rfnm::MAX_TX_CHANNELS; ch++) {
		if(!(txm & (1u << ch))) continue;
		dev->set_tx_channel_status(ch, RFNM_CH_RF_OFF, RFNM_CH_STREAM_OFF);
		rfnm_api_failcode e = dev->apply(rfnm::tx_channel_apply_flags[ch], true, 20000000);
		if(e) fprintf(stderr, "fpvrxd: close: TX%u park: %s\n", ch, fc_str(e));
	}
	for(uint32_t ch = 0; ch < rfnm::MAX_RX_CHANNELS; ch++) {
		if(!(rxm & (1u << ch))) continue;
		dev->set_rx_channel_status(ch, RFNM_CH_RF_OFF, RFNM_CH_STREAM_AUTO);
		rfnm_api_failcode e = dev->apply(rfnm::rx_channel_apply_flags[ch], true, 20000000);
		if(e) fprintf(stderr, "fpvrxd: close: RX%u park: %s\n", ch, fc_str(e));
	}
	delete dev;
}

std::string rfnm_device_describe(void *handle) {
	rfnm::device *dev = static_cast<rfnm::device *>(handle);
	if(!dev) return "{}";
	std::string j = "{\"rx\":[";
	char b[400];
	uint32_t nrx = std::min<uint32_t>(dev->get_rx_channel_count(), rfnm::MAX_RX_CHANNELS);
	for(uint32_t ch = 0; ch < nrx; ch++) {
		const struct rfnm_api_rx_ch *r = dev->get_rx_channel(ch);
		if(!r) continue;
		snprintf(b, sizeof b, "%s{\"ch\":%u,\"avail\":%d,\"dgb_id\":%d,\"adc_id\":%d,\"freq_min\":%lld,\"freq_max\":%lld,\"gain_range\":[%d,%d],\"path\":\"%s\",\"preferred\":\"%s\",\"paths\":",
		         ch ? "," : "", ch, (int)r->avail, (int)r->dgb_id, (int)r->adc_id, (long long)r->freq_min, (long long)r->freq_max, (int)r->gain_range.min,
		         (int)r->gain_range.max, rfnm::device::rf_path_to_string(r->path).c_str(), rfnm::device::rf_path_to_string(r->path_preferred).c_str());
		std::vector<enum rfnm_rf_path> pp(10);
		for(int i = 0; i < 10; i++) pp[i] = r->path_possible[i];
		j += b + paths_json(pp) + "}";
	}
	j += "],\"tx\":[";
	uint32_t ntx = std::min<uint32_t>(dev->get_tx_channel_count(), rfnm::MAX_TX_CHANNELS);
	for(uint32_t ch = 0; ch < ntx; ch++) {
		const struct rfnm_api_tx_ch *t = dev->get_tx_channel(ch);
		if(!t) continue;
		snprintf(b, sizeof b, "%s{\"ch\":%u,\"avail\":%d,\"dgb_id\":%d,\"dac_id\":%d,\"freq_min\":%lld,\"freq_max\":%lld,\"power_range\":[%d,%d],\"path\":\"%s\",\"preferred\":\"%s\",\"paths\":",
		         ch ? "," : "", ch, (int)t->avail, (int)t->dgb_id, (int)t->dac_id, (long long)t->freq_min, (long long)t->freq_max, (int)t->power_range.min,
		         (int)t->power_range.max, rfnm::device::rf_path_to_string(t->path).c_str(), rfnm::device::rf_path_to_string(t->path_preferred).c_str());
		std::vector<enum rfnm_rf_path> pp(10);
		for(int i = 0; i < 10; i++) pp[i] = t->path_possible[i];
		j += b + paths_json(pp) + "}";
	}
	return j + "]}";
}

sample_source *make_rfnm_rx_source(const rfnm_rx_config &cfg, void *dev) {
	if(!dev) {
		fprintf(stderr, "fpvrxd: make_rfnm_rx_source: no device handle\n");
		return nullptr;
	}
	return new rfnm_rx_source(cfg, static_cast<rfnm::device *>(dev));
}

} // namespace fpvrx
