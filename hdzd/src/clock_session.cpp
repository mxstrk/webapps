// SPDX-License-Identifier: MPL-2.0
// hdz_clock: the RX-only librfnm session that puts the board on the clock plan of the HDZ-B VSPA image.
//
// 6.75 MS/s on one RX channel makes the driver pick DCS 108 MHz with the ADC at 54 MS/s (rx_dcs 1); the DAC keeps its
// DCS/2 = 54 MS/s. vspa/board/tools/hdz_run.sh starts this program, checks the driver's log for exactly that plan and
// ends it with SIGKILL, on purpose: a clean exit would send a teardown apply and lose the plan.
// It never opens TX: TX channel 0 is only parked (RF off), on its own apply mask.
//
//   hdz_clock --fc HZ [--fs 6.75e6] [--gain DB] [--antenna sma_a|embedded] [--rx-channel 1]
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <string>
#include <vector>

#include <librfnm/constants.h>
#include <librfnm/device.h>
#include <librfnm/rx_stream.h>

static int fail(rfnm::device &dev, const char *what, rfnm_api_failcode e, int ch) {
	fprintf(stderr, "hdz_clock: %s: %s %s\n", what, rfnm::device::failcode_to_string(e), dev.get_apply_error((uint8_t)ch, false).c_str());
	return 1;
}

int main(int argc, char **argv) {
	double fs = 6.75e6, fc = 0;
	int gain = 10, ch = 1;
	std::string ant = "sma_a";
	for(int i = 1; i < argc; i += 2) {
		const std::string a = argv[i];
		if(i + 1 >= argc) { fc = 0; break; }
		if(a == "--fs") fs = atof(argv[i + 1]);
		else if(a == "--fc") fc = atof(argv[i + 1]);
		else if(a == "--gain") gain = atoi(argv[i + 1]);
		else if(a == "--antenna") ant = argv[i + 1];
		else if(a == "--rx-channel") ch = atoi(argv[i + 1]);
		else { fc = 0; break; }
	}
	if(fc <= 0 || fs <= 0) {
		fprintf(stderr, "usage: hdz_clock --fc HZ [--fs 6.75e6] [--gain DB] [--antenna sma_a|embedded] [--rx-channel 1]\n");
		return 2;
	}
	std::unique_ptr<rfnm::device> dev;
	try {
		dev.reset(new rfnm::device(rfnm::TRANSPORT_LOCAL, ""));
	} catch(const std::exception &e) {
		fprintf(stderr, "hdz_clock: device open failed: %s\n", e.what());
		return 1;
	}
	// rate only at rest, then the channels a killed session left enabled
	if(auto e = dev->set_stream_format(rfnm::STREAM_FORMAT_CS16)) return fail(*dev, "set_stream_format", e, 0);
	if(auto e = dev->set_samp_rate((uint64_t)fs, 2000000)) return fail(*dev, "set_samp_rate", e, 0);
	if(auto e = dev->rx_disable_stale_channels(20000000)) return fail(*dev, "rx_disable_stale_channels", e, 0);
	const struct rfnm_api_tx_ch *tx = dev->get_tx_channel(0);
	if(tx && tx->avail) {
		int64_t f = (int64_t)fc;   // in range: a freshly booted TX chain at 0 Hz gets the whole apply rejected
		if(f < tx->freq_min || f > tx->freq_max) f = tx->freq_min;
		dev->set_tx_channel_freq(0, f);
		dev->set_tx_channel_status(0, RFNM_CH_RF_OFF, RFNM_CH_STREAM_OFF);
		if(auto e = dev->apply(rfnm::tx_channel_apply_flags[0], true, 20000000)) fprintf(stderr, "hdz_clock: TX0 park: %s (continuing)\n", rfnm::device::failcode_to_string(e));
	}

	if(ch < 0 || ch >= (int)rfnm::MAX_RX_CHANNELS || ch >= (int)dev->get_rx_channel_count()) {
		fprintf(stderr, "hdz_clock: no RX channel %d (a second radio card is needed for channel 1)\n", ch);
		return 1;
	}
	const struct rfnm_api_rx_ch *rx = dev->get_rx_channel(ch);
	if(!rx || !rx->avail) {
		fprintf(stderr, "hdz_clock: RX channel %d is not available\n", ch);
		return 1;
	}
	const enum rfnm_rf_path path = rfnm::device::string_to_rf_path(ant);
	bool offered = false;
	for(int i = 0; i < 10 && rx->path_possible[i] != RFNM_PATH_NULL; i++) offered |= rx->path_possible[i] == path;
	if(path == RFNM_PATH_NULL || !offered) {
		fprintf(stderr, "hdz_clock: antenna '%s' is not offered by RX channel %d\n", ant.c_str(), ch);
		return 1;
	}
	gain = std::max<int>(rx->gain_range.min, std::min<int>(rx->gain_range.max, gain));
	dev->set_rx_channel_status(ch, RFNM_CH_RF_OFF, RFNM_CH_STREAM_AUTO);
	dev->set_rx_channel_freq(ch, (int64_t)fc);
	dev->set_rx_channel_gain(ch, (int8_t)gain);
	dev->set_rx_channel_agc(ch, RFNM_AGC_OFF);
	dev->set_rx_channel_path(ch, path);
	dev->set_rx_channel_rfic_lpf_bw(ch, rfnm::device::suggested_lpf_bw((uint64_t)fs, dev->get_hwinfo() ? &dev->get_hwinfo()->clock : nullptr));
	if(auto e = dev->apply(rfnm::rx_channel_apply_flags[ch], true, 20000000)) return fail(*dev, "rx apply", e, ch);
	std::unique_ptr<rfnm::rx_stream> st(dev->rx_stream_create(rfnm::channel_flags[ch]));
	if(!st) {
		fprintf(stderr, "hdz_clock: rx_stream_create failed\n");
		return 1;
	}
	if(auto e = st->start()) return fail(*dev, "stream start", e, ch);
	fprintf(stderr, "hdz_clock: rx%d %.3f MHz, %.3f MS/s, gain %d, %s: streaming until killed\n", ch, fc / 1e6, fs / 1e6, gain, ant.c_str());

	std::vector<int16_t> raw(2 * 65536);
	void *buffs[1] = { raw.data() };
	for(int dry = 0; dry < 300;) {   // samples are read and dropped
		size_t n = 0;
		uint64_t ts = 0;
		dry = st->read(buffs, raw.size() / 2, n, ts, 100000) == RFNM_API_OK && n ? 0 : dry + 1;
	}
	fprintf(stderr, "hdz_clock: no samples\n");
	return 1;
}
