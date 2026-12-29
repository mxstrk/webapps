// SPDX-License-Identifier: MPL-2.0
// fpvrxd: host-buildable sources - cs16 replay, the synthetic test-card stream (--loopback,
// --gen, selftest, TX generator) - and the board.conf TX policy helpers.
#include "source.h"
#include "pal.h"
#include "rfnm_boardconf.h"

#include <sys/stat.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <random>
#include <thread>
#include <vector>

namespace fpvrx {

// ---- TX policy -----------------------------------------------------------------------------------
const char *tx_policy_str(tx_policy p) {
	return vsg_tx_policy_str((enum vsg_tx_policy)p);
}

tx_policy tx_policy_from_boardconf(const char *path, std::string *board) {
	char b[64];
	enum vsg_tx_policy p = vsg_boardconf_parse(path, b, sizeof(b));
	if(board) *board = b;
	return (tx_policy)p;
}

// ---- pacing helper -------------------------------------------------------------------------------
namespace {

class pacer {
public:
	explicit pacer(double fs) : fs_(fs), t0_(std::chrono::steady_clock::now()) {}
	// sleep until `delivered` samples are due on the wall clock (keeps <= one block ahead)
	void wait(uint64_t delivered) {
		double due = delivered / fs_;
		double el = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0_).count();
		if(due > el) std::this_thread::sleep_for(std::chrono::duration<double>(due - el));
	}
	// seconds the producer is behind the wall clock
	double lag(uint64_t delivered) const {
		return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0_).count() - delivered / fs_;
	}
	// forget the backlog: `delivered` samples are due now
	void rebase(uint64_t delivered) {
		t0_ = std::chrono::steady_clock::now() - std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(delivered / fs_));
	}

private:
	double fs_;
	std::chrono::steady_clock::time_point t0_;
};

// ---- replay ----------------------------------------------------------------------------------------
class replay_source : public sample_source {
public:
	explicit replay_source(const replay_config &c) : cfg_(c) {
		if(!cfg_.block_samples) cfg_.block_samples = 65536;
	}
	double fs_hz() const override { return cfg_.fs_hz; }
	double fc_hz() const override { return cfg_.fc_hz; }
	const char *kind() const override { return "replay"; }
	std::string describe() const override {
		char b[512];
		snprintf(b, sizeof b, "replay %s fs=%.0f%s%s", cfg_.path.c_str(), cfg_.fs_hz, cfg_.realtime ? " realtime" : "", cfg_.loop ? " loop" : "");
		return b;
	}
	void stats(source_stats &o) const override {
		o = source_stats();
		o.samples = samples_;
		o.reads = reads_;
		o.eof = eof_;
	}
	bool run(std::atomic<bool> &stop, const std::function<void(const source_block &)> &cb) override {
		eof_ = false;
		FILE *f = fopen(cfg_.path.c_str(), "rb");
		if(!f) {
			fprintf(stderr, "fpvrxd: replay: cannot open %s\n", cfg_.path.c_str());
			return false;
		}
		struct stat st;
		if(fstat(fileno(f), &st) != 0 || st.st_size < 4) {
			fprintf(stderr, "fpvrxd: replay: empty or unreadable %s\n", cfg_.path.c_str());
			fclose(f);
			return false;
		}
		std::vector<int16_t> buf(cfg_.block_samples * 2);
		pacer pc(cfg_.fs_hz);
		uint64_t idx = 0;
		do {
			fseeko(f, 0, SEEK_SET);
			while(!stop) {
				size_t got = fread(buf.data(), 4, cfg_.block_samples, f);
				reads_++;
				if(!got) break;
				cb({ buf.data(), got, idx, -1 });
				idx += got;
				samples_ += got;
				if(cfg_.realtime) pc.wait(idx);
			}
		} while(cfg_.loop && !stop);
		fclose(f);
		eof_ = true;
		return true;
	}

private:
	replay_config cfg_;
	std::atomic<uint64_t> samples_{ 0 }, reads_{ 0 };
	std::atomic<bool> eof_{ false };
};

void card_provider(yuv_image &img, int frame_no, void *) { make_test_pattern(img, frame_no); }

} // namespace

// ---- test-card stream ------------------------------------------------------------------------------
struct card_stream::impl {
	synth_config cfg;
	composite_gen gen;
	fm_modulator mod;
	std::vector<float> comp;
	std::vector<float> noise;        // N(0, sigma) table, read at random offsets
	std::mt19937 rng;
	uint64_t pos = 0;
	explicit impl(const synth_config &c)
		: cfg(c), gen(c.fs_hz), mod(c.fs_hz, c.dev_pp_hz, c.offset_hz, c.amplitude), rng(c.seed) {
		gen.set_provider(card_provider, nullptr);
		if(cfg.cnr_db < 200) {
			double sig_p = std::pow(cfg.amplitude * 32767.0, 2) / 2;   // per I/Q component
			double sigma = std::sqrt(sig_p / std::pow(10, cfg.cnr_db / 10));
			std::normal_distribution<float> nd(0.f, (float)sigma);
			noise.resize(1 << 20);
			for(auto &v : noise) v = nd(rng);
		}
	}
};

card_stream::card_stream(const synth_config &cfg) : p_(new impl(cfg)) {}
card_stream::~card_stream() { delete p_; }
uint64_t card_stream::position() const { return p_->pos; }

void card_stream::generate(int16_t *iq, size_t n) {
	impl &s = *p_;
	if(s.comp.size() < n) s.comp.resize(n);
	s.gen.generate(s.comp.data(), n);
	s.mod.run(s.comp.data(), iq, n);
	if(!s.noise.empty()) {
		const size_t N = s.noise.size();
		size_t k = 0;
		while(k < 2 * n) {
			size_t off = s.rng() & (N - 1);
			size_t m = std::min(2 * n - k, std::min<size_t>(N - off, 4096));
			const float *nz = s.noise.data() + off;
			for(size_t i = 0; i < m; i++) {
				float v = iq[k + i] + nz[i];
				iq[k + i] = (int16_t)std::max(-32768.f, std::min(32767.f, v));
			}
			k += m;
		}
	}
	if(s.cfg.conj) {
		for(size_t i = 0; i < n; i++) iq[2 * i + 1] = (int16_t)std::max(-32767, -(int)iq[2 * i + 1]);
	}
	s.pos += n;
}

namespace {

class synth_source : public sample_source {
public:
	explicit synth_source(const synth_config &c) : cfg_(c) {
		if(!cfg_.block_samples) cfg_.block_samples = 65536;
	}
	double fs_hz() const override { return cfg_.fs_hz; }
	double fc_hz() const override { return 0; }
	const char *kind() const override { return "loopback"; }
	std::string describe() const override {
		char b[256];
		snprintf(b, sizeof b, "loopback test card fs=%.0f dev=%.1fMHz offset=%.0fHz cnr=%.0fdB%s", cfg_.fs_hz, cfg_.dev_pp_hz / 1e6,
		         cfg_.offset_hz, cfg_.cnr_db, cfg_.conj ? " conj" : "");
		return b;
	}
	void stats(source_stats &o) const override {
		o = source_stats();
		o.samples = samples_;
		o.reads = reads_;
		o.drops = drops_;
	}
	bool run(std::atomic<bool> &stop, const std::function<void(const source_block &)> &cb) override {
		card_stream cs(cfg_);
		std::vector<int16_t> buf(cfg_.block_samples * 2);
		pacer pc(cfg_.fs_hz);
		uint64_t idx = 0;
		while(!stop) {
			cs.generate(buf.data(), cfg_.block_samples);
			cb({ buf.data(), cfg_.block_samples, idx, -1 });
			idx += cfg_.block_samples;
			samples_ += cfg_.block_samples;
			reads_++;
			if(cfg_.realtime) {
				// a generator slower than real time is a device overrun: count it, drop the backlog
				if(pc.lag(idx) > 0.1) {
					drops_++;
					pc.rebase(idx);
				}
				pc.wait(idx);
			}
		}
		return true;
	}

private:
	synth_config cfg_;
	std::atomic<uint64_t> samples_{ 0 }, reads_{ 0 }, drops_{ 0 };
};

} // namespace

sample_source *make_replay_source(const replay_config &cfg) { return new replay_source(cfg); }
sample_source *make_synth_source(const synth_config &cfg) { return new synth_source(cfg); }

} // namespace fpvrx
