// SPDX-License-Identifier: MPL-2.0
// fpvrxd board test modes. Device access only through source.h, so this file
// builds on the host too (there every mode answers "no radio" with exit 2).
//
//   --selfloop S [--tx 1]  TX the test card on --tx-channel (default 0) and receive it on
//                          --rx-channel (default 1 = the second radio card) in ONE process
//                          on ONE device. Order: TX apply (RF up, session deferred) -> RX apply ->
//                          first RX block -> TX feed session. Prints one JSON report.
//   --selfloop S --tx 0    the same receiver run without any TX object (RX-only survey: levels,
//                          coarse spectrum, receiver state) - the "RX before TX" step
//   --tx-only S --tx 1     TX the test card, no RX path at all; exit 0 when pos_placed > 0
//   --probe                open the device, print the channel table, close
//
// TX gates are the daemon's: board.conf TX_ALLOWED, --tx 1, power <= --tx-cap-dbm <= the
// compiled hard cap, and the adapter refuses a board whose power_range.min lies above the cap.
// Default power request is -100 -> the adapter clamps it UP to power_range.min (the lowest power
// the board offers), never above the caps.
//
// The TX card is pre-generated (--tx-prebuf N frames, multiple of 4 = the PAL 8-field sequence,
// so the loop is seamless except for the FM phase at the seam) and looped, so the A53 cost of
// the transmitter is a memcpy and the CPU numbers belong to the receiver. --tx-prebuf 0 =
// generate live on the feeder thread.
#include "daemon.h"
#include "jpeg.h"
#include "pal.h"

#include <dirent.h>
#include <pthread.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <complex>
#include <condition_variable>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace fpvrx {

namespace {

using clk = std::chrono::steady_clock;
double secs(clk::duration d) { return std::chrono::duration<double>(d).count(); }

std::atomic<bool> g_sig{ false };
void on_sig(int) { g_sig = true; }

std::string jnum(double v, int prec = 2) {
	if(!std::isfinite(v)) return "null";
	char b[64];
	snprintf(b, sizeof b, "%.*f", prec, v);
	return b;
}
std::string jstr(const std::string &s) {
	std::string o = "\"";
	for(char ch : s) {
		if(ch == '"' || ch == '\\') o += '\\';
		if((unsigned char)ch < 0x20) {
			o += ' ';
			continue;
		}
		o += ch;
	}
	return o + "\"";
}

double process_cpu_s() {
	rusage ru;
	getrusage(RUSAGE_SELF, &ru);
	return ru.ru_utime.tv_sec + ru.ru_stime.tv_sec + 1e-6 * (ru.ru_utime.tv_usec + ru.ru_stime.tv_usec);
}

// per-thread CPU seconds by name (/proc/self/task/*/stat utime+stime), threads of one name summed
std::map<std::string, double> thread_cpu() {
	std::map<std::string, double> m;
	const double hz = (double)sysconf(_SC_CLK_TCK);
	DIR *d = opendir("/proc/self/task");
	if(!d) return m;
	while(dirent *e = readdir(d)) {
		if(e->d_name[0] == '.') continue;
		std::string p = std::string("/proc/self/task/") + e->d_name + "/stat";
		FILE *f = fopen(p.c_str(), "r");
		if(!f) continue;
		char buf[1024];
		size_t n = fread(buf, 1, sizeof buf - 1, f);
		fclose(f);
		buf[n] = 0;
		char *l = strchr(buf, '('), *r = strrchr(buf, ')');
		if(!l || !r) continue;
		std::string name(l + 1, r);
		unsigned long ut = 0, st = 0;
		// fields after ")": state(3) ... utime(14) stime(15)
		if(sscanf(r + 2, "%*c %*d %*d %*d %*d %*d %*u %*u %*u %*u %*u %lu %lu", &ut, &st) == 2) m[name] += (ut + st) / hz;
	}
	closedir(d);
	return m;
}

// ---- bounded block queue (drop-oldest, counts drops) - same policy as the daemon ----------------
struct qblock {
	std::vector<int16_t> iq;
	uint64_t index = 0;
};
class bqueue {
public:
	explicit bqueue(size_t cap) : cap_(cap) {}
	void push(const source_block &b) {
		std::unique_lock<std::mutex> lk(m_);
		qblock it;
		if(!pool_.empty()) {
			it = std::move(pool_.back());
			pool_.pop_back();
		}
		lk.unlock();
		it.iq.assign(b.iq, b.iq + 2 * b.count);
		it.index = b.sample_index;
		lk.lock();
		if(q_.size() >= cap_) {
			pool_.push_back(std::move(q_.front()));
			q_.pop_front();
			drops_++;
		}
		q_.push_back(std::move(it));
		peak_ = std::max(peak_, q_.size());
		cv_.notify_one();
	}
	bool pop(qblock &out, int ms) {
		std::unique_lock<std::mutex> lk(m_);
		cv_.wait_for(lk, std::chrono::milliseconds(ms), [&] { return closed_ || !q_.empty(); });
		if(q_.empty()) return false;
		if(!out.iq.empty() && pool_.size() < cap_) pool_.push_back(std::move(out));
		out = std::move(q_.front());
		q_.pop_front();
		return true;
	}
	void close() {
		std::lock_guard<std::mutex> lk(m_);
		closed_ = true;
		cv_.notify_all();
	}
	bool closed() const {
		std::lock_guard<std::mutex> lk(m_);
		return closed_ && q_.empty();
	}
	uint64_t drops() const {
		std::lock_guard<std::mutex> lk(m_);
		return drops_;
	}
	size_t peak() const {
		std::lock_guard<std::mutex> lk(m_);
		return peak_;
	}

private:
	mutable std::mutex m_;
	std::condition_variable cv_;
	std::deque<qblock> q_;
	std::vector<qblock> pool_;
	size_t cap_, peak_ = 0;
	bool closed_ = false;
	uint64_t drops_ = 0;
};

// ---- IQ level + coarse spectrum meter (cheap: a 512-point FFT on every 8th block) ----------------
class level_meter {
public:
	static constexpr int N = 512, BINS = 32;
	level_meter() : win_(N), acc_(N, 0.0) {
		for(int i = 0; i < N; i++) win_[i] = (float)(0.5 - 0.5 * std::cos(2 * M_PI * i / (N - 1)));
		double wp = 0;
		for(float w : win_) wp += (double)w * w;
		wpow_ = wp;
	}
	void add(const int16_t *iq, size_t n) {
		// levels on a stride (every 4th sample) - enough for rms/peak/clip statistics
		for(size_t i = 0; i < n; i += 4) {
			int a = iq[2 * i], b = iq[2 * i + 1];
			p_ += (double)a * a + (double)b * b;
			int m = std::max(std::abs(a), std::abs(b));
			peak_ = std::max(peak_, m);
			if(m >= 32000) clip_++;
			cnt_++;
		}
		if((blocks_++ % 8) == 0 && n >= (size_t)N) fft_add(iq);
	}
	std::string json(double fs) const {
		std::string j = "{";
		double ms = cnt_ ? p_ / cnt_ : 0;
		j += "\"rms_dbfs\":" + jnum(ms > 0 ? 10 * std::log10(ms / (32768.0 * 32768.0)) : -200, 1);
		j += ",\"peak\":" + std::to_string(peak_);
		j += ",\"clip_frac\":" + jnum(cnt_ ? (double)clip_ / cnt_ : 0, 6);
		j += ",\"ffts\":" + std::to_string(nfft_);
		if(nfft_) {
			// power per 1/BINS of the band (dBFS, bin 0 = -fs/2), the floor (median bin), the peak
			std::vector<double> band(BINS, 0.0);
			for(int k = 0; k < N; k++) {
				int ks = (k + N / 2) % N;   // fftshift
				band[ks * BINS / N] += acc_[k] / nfft_;
			}
			const double norm = (double)N * wpow_ * 32768.0 * 32768.0;
			std::vector<double> db(BINS);
			for(int b = 0; b < BINS; b++) db[b] = 10 * std::log10(std::max(band[b], 1e-30) / norm);
			std::vector<double> s = db;
			std::sort(s.begin(), s.end());
			int pk = (int)(std::max_element(db.begin(), db.end()) - db.begin());
			j += ",\"band_mhz\":" + jnum(fs / BINS / 1e6, 3);
			j += ",\"floor_db\":" + jnum(s[BINS / 2], 1);
			j += ",\"peak_db\":" + jnum(db[pk], 1);
			j += ",\"peak_offset_mhz\":" + jnum((pk + 0.5 - BINS / 2) * fs / BINS / 1e6, 2);
			// bins more than 10 dB above the floor = occupied bandwidth estimate
			int occ = 0;
			for(double v : db) occ += v > s[BINS / 2] + 10;
			j += ",\"occupied_mhz\":" + jnum(occ * fs / BINS / 1e6, 2);
			j += ",\"spectrum_db\":[";
			for(int b = 0; b < BINS; b++) j += (b ? "," : "") + jnum(db[b], 1);
			j += "]";
		}
		return j + "}";
	}

private:
	void fft_add(const int16_t *iq) {
		std::vector<std::complex<float>> x(N);
		for(int i = 0; i < N; i++) x[i] = std::complex<float>(iq[2 * i] * win_[i], iq[2 * i + 1] * win_[i]);
		// iterative radix-2
		for(int i = 1, j = 0; i < N; i++) {
			int bit = N >> 1;
			for(; j & bit; bit >>= 1) j ^= bit;
			j ^= bit;
			if(i < j) std::swap(x[i], x[j]);
		}
		for(int len = 2; len <= N; len <<= 1) {
			std::complex<float> wl(std::cos(-2 * M_PI / len), std::sin(-2 * M_PI / len));
			for(int i = 0; i < N; i += len) {
				std::complex<float> w(1, 0);
				for(int k = 0; k < len / 2; k++) {
					std::complex<float> u = x[i + k], v = x[i + k + len / 2] * w;
					x[i + k] = u + v;
					x[i + k + len / 2] = u - v;
					w *= wl;
				}
			}
		}
		for(int k = 0; k < N; k++) acc_[k] += std::norm(x[k]);
		nfft_++;
	}
	std::vector<float> win_;
	std::vector<double> acc_;
	double wpow_ = 1, p_ = 0;
	int peak_ = 0;
	uint64_t clip_ = 0, cnt_ = 0, blocks_ = 0, nfft_ = 0;
};

std::string health_json(const tx_health &h) {
	char b[700];
	snprintf(b, sizeof b,
	         "{\"session\":%s,\"samples\":%llu,\"writes\":%llu,\"packets\":%llu,\"stalls\":%llu,\"drops\":%llu,\"pos_placed\":%llu,\"pos_late\":%llu,"
	         "\"pos_stale\":%llu,\"pos_misaligned\":%llu,\"underruns\":%llu,\"timed_rejects\":%llu,\"refusals\":%llu,\"pace_lead_us\":%u,\"lead_us\":%lld,"
	         "\"feed_broken\":%s,\"last_error\":%s}",
	         h.session ? "true" : "false", (unsigned long long)h.samples, (unsigned long long)h.writes, (unsigned long long)h.packets, (unsigned long long)h.stalls,
	         (unsigned long long)h.drops, (unsigned long long)h.pos_placed, (unsigned long long)h.pos_late, (unsigned long long)h.pos_stale,
	         (unsigned long long)h.pos_misaligned, (unsigned long long)h.underruns, (unsigned long long)h.timed_rejects, (unsigned long long)h.refusals, h.pace_lead_us,
	         (long long)h.lead_us, h.feed_broken ? "true" : "false", jstr(h.last_error).c_str());
	return b;
}

// the test card as a looped buffer (frames multiple of 4) or a live generator
struct tx_card {
	std::vector<int16_t> buf;   // empty = live
	std::unique_ptr<card_stream> live;
	int frames = 0;
	void build(const app_config &c) {
		synth_config sc = c.synth;
		sc.fs_hz = c.fs_hz;
		sc.cnr_db = 1000;   // nothing added on air
		sc.conj = false;
		sc.realtime = false;
		frames = c.tx_prebuf_frames;
		if(frames <= 0) {
			live.reset(new card_stream(sc));
			return;
		}
		card_stream cs(sc);
		size_t n = (size_t)std::llround(frames * 0.04 * c.fs_hz);
		buf.resize(2 * n);
		cs.generate(buf.data(), n);
	}
	tx_generator gen() {
		if(buf.empty()) {
			card_stream *cs = live.get();
			return [cs](int16_t *iq, size_t n, uint64_t) { cs->generate(iq, n); };
		}
		const int16_t *b = buf.data();
		const size_t L = buf.size() / 2;
		return [b, L](int16_t *iq, size_t n, uint64_t pos) {
			size_t off = (size_t)(pos % L);
			while(n) {
				size_t m = std::min(n, L - off);
				memcpy(iq, b + 2 * off, 4 * m);
				iq += 2 * m;
				n -= m;
				off = 0;
			}
		};
	}
};

// frame quality against the test card: static part (bars + ramp, rows 0..447, frame-independent)
// and the full frame against the best-matching frame number of the transmitted loop
struct card_ref {
	std::vector<uint8_t> Y, Cb, Cr;
	card_ref() {
		yuv_image img;
		make_test_pattern(img, 0);
		yuv_to_ycc8(img, Y, Cb, Cr);
	}
	double static_y(const frame_out &f) const { return psnr_u8(Y, f.y, 720, 576, 16, 0, 704, 448); }
	double static_c(const frame_out &f) const {
		return std::min(psnr_u8(Cb, f.cb, 720, 576, 16, 0, 704, 384), psnr_u8(Cr, f.cr, 720, 576, 16, 0, 704, 384));
	}
};

struct full_match {
	int fn = -1;
	double y = 0, c = 0;
};
full_match match_full(const frame_out &f, int candidates) {
	full_match m;
	yuv_image img;
	std::vector<uint8_t> Y, Cb, Cr;
	for(int fn = 0; fn < candidates; fn++) {
		make_test_pattern(img, fn);
		yuv_to_ycc8(img, Y, Cb, Cr);
		double p = psnr_u8(Y, f.y, 720, 576, 16, 0, 704, 576);
		if(p > m.y) {
			m.y = p;
			m.fn = fn;
			m.c = std::min(psnr_u8(Cb, f.cb, 720, 576, 16, 0, 704, 576), psnr_u8(Cr, f.cr, 720, 576, 16, 0, 704, 576));
		}
	}
	return m;
}

bool write_jpeg(const std::string &path, const frame_out &f, int q) {
	jpeg_encoder enc;
	std::vector<uint8_t> out;
	if(!enc.encode(f.y.data(), f.cb.data(), f.cr.data(), f.w, f.h, q, out, f.c422)) return false;
	FILE *o = fopen(path.c_str(), "wb");
	if(!o) return false;
	bool ok = fwrite(out.data(), 1, out.size(), o) == out.size();
	fclose(o);
	return ok;
}

void copy_frame(frame_out &d, const frame_out &s) {
	d.w = s.w;
	d.h = s.h;
	d.y = s.y;
	d.cb = s.cb;
	d.cr = s.cr;
	d.c422 = s.c422;
	d.seq = s.seq;
	d.sample_index = s.sample_index;
	d.colour = s.colour;
}

// frames of one decode run: count, per-frame static PSNR, first/best/last kept for the report
struct frame_collector {
	const card_ref &ref;
	explicit frame_collector(const card_ref &r) : ref(r) {}
	frame_out first, best, last;
	double best_static = -1;
	std::vector<double> sy;
	uint64_t frames = 0;
	void on(const frame_out &f) {
		double y = ref.static_y(f);
		if(!frames) copy_frame(first, f);
		if(y > best_static) {
			best_static = y;
			copy_frame(best, f);
		}
		copy_frame(last, f);
		sy.push_back(y);
		frames++;
	}
	std::string frame_json(const frame_out &f, int cand) const {
		full_match m = match_full(f, cand);
		return "{\"seq\":" + std::to_string(f.seq) + ",\"colour\":" + (f.colour ? "true" : "false") + ",\"static_y_db\":" + jnum(ref.static_y(f), 1) +
		       ",\"static_chroma_db\":" + jnum(ref.static_c(f), 1) + ",\"full_y_db\":" + jnum(m.y, 1) + ",\"full_chroma_db\":" + jnum(m.c, 1) +
		       ",\"card_frame\":" + std::to_string(m.fn) + "}";
	}
	// quality JSON; dumps first/best/last as DIR/PREFIX_{first,best,last}.jpg when dir is set
	std::string json(int cand, const std::string &dir, const char *prefix, int quality, std::vector<std::string> &jpegs) const {
		if(!frames) return "null";
		std::vector<double> s = sy;
		std::sort(s.begin(), s.end());
		std::string q = "{\"frames\":" + std::to_string(frames) + ",\"static_y_db\":{\"min\":" + jnum(s.front(), 1) + ",\"median\":" + jnum(s[s.size() / 2], 1) +
		                ",\"max\":" + jnum(s.back(), 1) + "}";
		q += ",\"best\":" + frame_json(best, cand) + ",\"last\":" + frame_json(last, cand) + "}";
		if(!dir.empty()) {
			const char *names[3] = { "first", "best", "last" };
			const frame_out *fs[3] = { &first, &best, &last };
			for(int k = 0; k < 3; k++) {
				std::string p = dir + "/" + prefix + "_" + names[k] + ".jpg";
				if(write_jpeg(p, *fs[k], quality)) jpegs.push_back(p);
			}
		}
		return q;
	}
};

int refuse_json(const char *mode, const std::string &why) {
	printf("{\"mode\":\"%s\",\"ok\":false,\"err\":%s}\n", mode, jstr(why).c_str());
	return 2;
}

// gates before any device access: board policy and --tx 1
bool tx_gates(const app_config &c, tx_policy &pol, std::string &board, std::string &why) {
	pol = tx_policy_from_boardconf(c.boardconf.c_str(), &board);
	if(pol == tx_policy::NONE) {
		why = "tx not available: " + c.boardconf + " TX_ALLOWED absent/0";
		return false;
	}
	if(!c.tx_enabled) {
		why = "tx not available: started without --tx 1";
		return false;
	}
	if(c.tx_power_dbm > c.tx_cap_dbm || c.tx_power_dbm > FPVRXD_TX_HARD_CAP_DBM) {
		why = "--tx-power " + std::to_string(c.tx_power_dbm) + " above the cap " + std::to_string(std::min(c.tx_cap_dbm, FPVRXD_TX_HARD_CAP_DBM));
		return false;
	}
	return true;
}

tx_start_params tx_params(const app_config &c, bool defer) {
	tx_start_params p;
	p.fs_hz = c.fs_hz;
	p.fc_hz = c.fc_hz;
	p.power_dbm = c.tx_power_dbm;
	p.power_cap_dbm = std::min(c.tx_cap_dbm, FPVRXD_TX_HARD_CAP_DBM);
	p.antenna = c.tx_antenna;
	p.channel = c.tx_channel;
	p.defer_session = defer;
	return p;
}

std::string tx_side_json(radio_tx *radio, const app_config &c, const tx_card &card) {
	tx_health h;
	radio->health(h);
	int lo = 0, hi = 0;
	bool rng = radio->power_range(&lo, &hi);
	std::string j = "{\"channel\":" + std::to_string(c.tx_channel);
	j += ",\"path\":" + jstr(radio->path_applied());
	j += ",\"power_requested\":" + std::to_string(c.tx_power_dbm);
	j += ",\"power_applied\":" + std::to_string(radio->power_applied_dbm());
	j += ",\"power_range\":" + (rng ? "[" + std::to_string(lo) + "," + std::to_string(hi) + "]" : std::string("null"));
	j += ",\"power_cap\":" + std::to_string(std::min(c.tx_cap_dbm, FPVRXD_TX_HARD_CAP_DBM));
	j += ",\"hard_cap\":" + std::to_string(FPVRXD_TX_HARD_CAP_DBM);
	j += ",\"freq_lo_hz\":" + jnum(c.fc_hz, 0);
	j += ",\"card\":{\"prebuf_frames\":" + std::to_string(card.frames) + ",\"dev_pp_hz\":" + jnum(c.synth.dev_pp_hz, 0) + ",\"offset_hz\":" + jnum(c.synth.offset_hz, 0) +
	     ",\"amplitude\":" + jnum(c.synth.amplitude, 3) + "}";
	j += ",\"health\":" + health_json(h);
	return j + "}";
}

std::string cpu_json(const std::map<std::string, double> &a, const std::map<std::string, double> &b, double wall, double proc) {
	std::string j = "{\"cores\":" + std::to_string(sysconf(_SC_NPROCESSORS_ONLN)) + ",\"process\":" + jnum(proc / wall, 3) + ",\"threads\":{";
	bool first = true;
	for(const auto &kv : b) {
		auto it = a.find(kv.first);
		double d = kv.second - (it != a.end() ? it->second : 0.0);
		if(d / wall < 0.005) continue;
		j += std::string(first ? "" : ",") + jstr(kv.first) + ":" + jnum(d / wall, 3);
		first = false;
	}
	return j + "}}";
}

} // namespace

// ---- --probe ---------------------------------------------------------------------------------------
int run_probe(const app_config &c) {
	std::string e;
	void *dev = rfnm_device_open(c.fs_hz, e);
	if(!dev) return refuse_json("probe", "no radio: " + e);
	std::string d = rfnm_device_describe(dev);
	rfnm_device_close(dev);
	printf("{\"mode\":\"probe\",\"ok\":true,\"fs_hz\":%.0f,\"device\":%s}\n", c.fs_hz, d.c_str());
	return 0;
}

// ---- --tx-only ------------------------------------------------------------------------------------
int run_tx_only(const app_config &c) {
	tx_policy pol;
	std::string board, why;
	if(!tx_gates(c, pol, board, why)) return refuse_json("tx-only", why);
	signal(SIGINT, on_sig);
	signal(SIGTERM, on_sig);
	tx_card card;
	card.build(c);
	std::string e;
	void *dev = rfnm_device_open(c.fs_hz, e);
	if(!dev) return refuse_json("tx-only", "no radio: " + e);
	std::string devdesc = rfnm_device_describe(dev);
	std::unique_ptr<radio_tx> radio(make_rfnm_tx(dev, pol));
	if(!radio) {
		rfnm_device_close(dev);
		return refuse_json("tx-only", "no TX adapter");
	}
	auto c0 = thread_cpu();
	double p0 = process_cpu_s();
	auto t0 = clk::now();
	if(!radio->start(tx_params(c, false), card.gen(), e)) {
		radio.reset();
		rfnm_device_close(dev);
		return refuse_json("tx-only", "tx start refused: " + e);
	}
	auto tlast = clk::now();
	while(!g_sig && secs(clk::now() - t0) < c.run_seconds) {
		std::this_thread::sleep_for(std::chrono::milliseconds(100));
		if(secs(clk::now() - tlast) >= 5) {
			tlast = clk::now();
			tx_health h;
			radio->health(h);
			fprintf(stderr, "fpvrxd tx-only: t %.0f s placed %llu late %llu underruns %llu lead %lld us\n", secs(clk::now() - t0), (unsigned long long)h.pos_placed,
			        (unsigned long long)h.pos_late, (unsigned long long)h.underruns, (long long)h.lead_us);
		}
	}
	double wall = secs(clk::now() - t0);
	auto c1 = thread_cpu();
	double proc = process_cpu_s() - p0;
	tx_health h;
	radio->health(h);   // before stop: live device counters
	std::string txj = tx_side_json(radio.get(), c, card);
	radio->stop();
	radio.reset();
	rfnm_device_close(dev);
	bool ok = h.pos_placed > 0 && !h.feed_broken;
	printf("{\"mode\":\"tx-only\",\"ok\":%s,\"pos_placed\":%llu,\"board\":%s,\"fs_hz\":%.0f,\"fc_hz\":%.0f,\"seconds\":%.2f,\"tx\":%s,\"cpu\":%s,\"device\":%s}\n",
	       ok ? "true" : "false", (unsigned long long)h.pos_placed, jstr(board).c_str(), c.fs_hz, c.fc_hz, wall, txj.c_str(), cpu_json(c0, c1, wall, proc).c_str(),
	       devdesc.c_str());
	return ok ? 0 : 1;
}

// ---- --selfloop -----------------------------------------------------------------------------------
int run_selfloop(const app_config &c) {
	const bool with_tx = c.tx_enabled;
	tx_policy pol = tx_policy::NONE;
	std::string board, why;
	if(with_tx && !tx_gates(c, pol, board, why)) return refuse_json("selfloop", why);
	if(!with_tx) tx_policy_from_boardconf(c.boardconf.c_str(), &board);
	if(with_tx && c.tx_channel == c.rx_channel)
		fprintf(stderr, "fpvrxd selfloop: warning: TX and RX on channel index %d - one-card duplex (needs 50..100 MS/s and RX on embed)\n", c.tx_channel);
	signal(SIGINT, on_sig);
	signal(SIGTERM, on_sig);
	if(!c.dump_dir.empty()) mkdir(c.dump_dir.c_str(), 0755);

	// --replay FILE: the same receiver/report on a cs16 capture (host test + offline re-analysis
	// of a --dump-iq file); no device, no TX
	const bool replay = !c.replay_path.empty();
	if(replay && with_tx) return refuse_json("selfloop", "--replay and --tx 1 exclude each other");
	tx_card card;
	if(with_tx) card.build(c);
	std::string e;
	void *dev = nullptr;
	std::string devdesc = "{}";
	if(!replay) {
		dev = rfnm_device_open(c.fs_hz, e);
		if(!dev) return refuse_json("selfloop", "no radio: " + e);
		devdesc = rfnm_device_describe(dev);
		fprintf(stderr, "fpvrxd selfloop: device %s\n", devdesc.c_str());
	}

	// 1. TX apply (RF up, session deferred)
	std::unique_ptr<radio_tx> radio;
	if(with_tx) {
		radio.reset(make_rfnm_tx(dev, pol));
		if(!radio || !radio->start(tx_params(c, true), card.gen(), e)) {
			if(!radio) e = "no TX adapter";
			radio.reset();
			rfnm_device_close(dev);
			return refuse_json("selfloop", "tx start refused: " + e);
		}
	}
	// 2. RX apply (inside run()), TX not parked
	rfnm_rx_config rc;
	rc.fs_hz = c.fs_hz;
	rc.fc_hz = c.fc_hz;
	rc.gain_db = c.gain_db;
	rc.agc = c.agc;
	rc.antenna = c.antenna;
	rc.channel = c.rx_channel;
	rc.strict_path = c.strict_path;
	rc.park_tx = !with_tx;
	rc.empty_read_limit = 50;   // 5 s of silence ends the run
	std::unique_ptr<sample_source> src;
	if(replay) {
		replay_config rp;
		rp.path = c.replay_path;
		rp.fs_hz = c.fs_hz;
		rp.fc_hz = c.fc_hz;
		rp.realtime = true;
		rp.loop = c.loop;
		src.reset(make_replay_source(rp));
	} else {
		src.reset(make_rfnm_rx_source(rc, dev));
	}
	if(!src) {
		if(radio) radio->stop();
		radio.reset();
		if(dev) rfnm_device_close(dev);
		return refuse_json("selfloop", "rx source unavailable");
	}

	uint64_t off_frames_ = 0;
	bool off_lock_ = false;
	bqueue queue(96);   // 96 x 64 k samples = 250 ms at 25 MS/s
	std::atomic<bool> src_stop{ false }, src_done{ false }, src_ok{ true }, first_block{ false }, dsp_stop{ false };
	std::atomic<uint64_t> gap_drops{ 0 }, busy_ns{ 0 }, dsp_samples{ 0 };
	// contiguous raw capture, taken in the capture thread before the queue (so it has no queue
	// drops): armed right away without TX, 300 ms after the TX session started with TX
	const size_t cap_want = (size_t)(c.capture_seconds * c.fs_hz);
	std::vector<int16_t> cap;
	cap.reserve(2 * cap_want);
	std::atomic<bool> cap_arm{ !with_tx };
	uint64_t cap_gaps = 0;   // capture thread only until joined
	auto c0 = thread_cpu();
	double p0 = process_cpu_s();
	auto t0 = clk::now();
	std::thread th_src([&] {
		pthread_setname_np(pthread_self(), "fpv-cap");
		uint64_t expect = 0;
		bool first = true;
		bool ok = src->run(src_stop, [&](const source_block &b) {
			bool gap = !first && b.sample_index != expect;
			if(gap) gap_drops++;
			if(first) first_block = true;
			first = false;
			expect = b.sample_index + b.count;
			if(cap_want && cap_arm && cap.size() < 2 * cap_want) {
				if(gap && !cap.empty()) cap_gaps++;
				size_t m = std::min(b.count, cap_want - cap.size() / 2);
				cap.insert(cap.end(), b.iq, b.iq + 2 * m);
			}
			queue.push(b);
		});
		src_ok = ok;
		src_done = true;
		queue.close();
	});

	// live DSP thread: levels + receiver on whatever the queue delivers
	rx_config rxc = c.rx;
	rxc.fs_hz = c.fs_hz;
	card_ref ref;
	std::mutex fmx;
	rx_stats st;
	frame_collector live(ref);
	level_meter lv;
	std::thread th_dsp([&] {
		pthread_setname_np(pthread_self(), "fpv-dsp");
		pal_receiver rx(rxc);
		rx.on_frame = [&](const frame_out &f) {
			std::lock_guard<std::mutex> lk(fmx);
			live.on(f);
		};
		qblock it;
		while(!dsp_stop) {
			if(!queue.pop(it, 100)) {
				if(queue.closed()) break;
				continue;
			}
			size_t n = it.iq.size() / 2;
			auto a = clk::now();
			lv.add(it.iq.data(), n);
			rx.push(it.iq.data(), n);
			busy_ns += (uint64_t)std::chrono::duration_cast<std::chrono::nanoseconds>(clk::now() - a).count();
			dsp_samples += n;
			std::lock_guard<std::mutex> lk(fmx);
			st = rx.stats();
		}
	});

	// 3. first RX block -> 4. TX feed session
	std::string tx_session_err;
	double t_first = -1, t_session = -1;
	while(!g_sig && !src_done && !first_block && secs(clk::now() - t0) < 10) std::this_thread::sleep_for(std::chrono::milliseconds(5));
	if(first_block) t_first = secs(clk::now() - t0);
	if(radio && first_block && !g_sig) {
		if(radio->session_start(tx_session_err)) {
			t_session = secs(clk::now() - t0);
			std::this_thread::sleep_for(std::chrono::milliseconds(300));
			cap_arm = true;
		} else {
			fprintf(stderr, "fpvrxd selfloop: TX session refused: %s\n", tx_session_err.c_str());
		}
	}
	auto tlast = clk::now();
	while(!g_sig && !src_done && secs(clk::now() - t0) < c.run_seconds) {
		std::this_thread::sleep_for(std::chrono::milliseconds(100));
		if(secs(clk::now() - tlast) >= 5) {
			tlast = clk::now();
			rx_stats s;
			uint64_t fr;
			{
				std::lock_guard<std::mutex> lk(fmx);
				s = st;
				fr = live.frames;
			}
			char tb[200] = "";
			if(radio) {
				tx_health h;
				radio->health(h);
				snprintf(tb, sizeof tb, " | tx placed %llu late %llu underruns %llu lead %lld us", (unsigned long long)h.pos_placed, (unsigned long long)h.pos_late,
				         (unsigned long long)h.underruns, (long long)h.lead_us);
			}
			double el = secs(clk::now() - t0);
			fprintf(stderr, "fpvrxd selfloop: t %.0f s frames %llu line %d field %d snr %.1f | qdrops %llu gaps %llu | dsp %.2f%s\n", el, (unsigned long long)fr,
			        (int)s.line_lock, (int)s.field_lock, s.snr_db, (unsigned long long)queue.drops(), (unsigned long long)gap_drops.load(), busy_ns * 1e-9 / el, tb);
		}
	}
	double wall = secs(clk::now() - t0);
	auto c1 = thread_cpu();
	double proc = process_cpu_s() - p0;
	// teardown: TX RF_OFF first, then RX
	std::string txj = "null";
	tx_health h;
	if(radio) {
		radio->health(h);
		txj = tx_side_json(radio.get(), c, card);
		radio->stop();
	}
	src_stop = true;
	th_src.join();
	dsp_stop = true;   // whatever is still queued is discarded
	th_dsp.join();
	source_stats ss;
	src->stats(ss);
	std::string srcdesc = src->describe();
	radio.reset();
	src.reset();
	if(dev) rfnm_device_close(dev);

	const int cand = std::min(1300, card.frames > 0 ? card.frames : (int)(c.run_seconds * 25 + 25));
	std::vector<std::string> jpegs;
	std::string live_q = live.json(cand, c.dump_dir, "selfloop_live", c.quality, jpegs);

	// offline decode of the contiguous capture (not real time): what the receiver makes of a
	// gap-free stretch of the same signal, independent of the A53 keeping up
	std::string off = "null";
	if(!cap.empty()) {
		if(!c.dump_iq.empty()) {
			FILE *o = fopen(c.dump_iq.c_str(), "wb");
			if(o) {
				fwrite(cap.data(), 4, cap.size() / 2, o);
				fclose(o);
			}
		}
		pal_receiver rx(rxc);
		frame_collector fc(ref);
		rx.on_frame = [&](const frame_out &f) { fc.on(f); };
		level_meter clv;
		const size_t n = cap.size() / 2, B = 65536;
		auto a = clk::now();
		for(size_t i = 0; i < n; i += B) {
			size_t m = std::min(B, n - i);
			clv.add(cap.data() + 2 * i, m);
			rx.push(cap.data() + 2 * i, m);
		}
		if(rxc.pipeline) rx.push(nullptr, 0);   // flush the worker's last block
		double ps = secs(clk::now() - a);
		off = "{\"samples\":" + std::to_string(n) + ",\"seconds\":" + jnum(n / c.fs_hz, 3) + ",\"gaps\":" + std::to_string(cap_gaps) +
		      ",\"decode_s\":" + jnum(ps, 2) + ",\"realtime_factor\":" + jnum(ps > 0 ? n / c.fs_hz / ps : 0, 3) + ",\"levels\":" + clv.json(c.fs_hz) +
		      ",\"receiver\":{" + rx_stats_fields(rx.stats()) + "},\"quality\":" + fc.json(cand, c.dump_dir, "selfloop_offline", c.quality, jpegs);
		if(!c.dump_iq.empty()) off += ",\"iq_dump\":" + jstr(c.dump_iq);
		off += "}";
		if(fc.frames) {
			off_frames_ = fc.frames;
			off_lock_ = rx.stats().field_lock;
		}
	}
	uint64_t sdrops = ss.drops + gap_drops;
	double rtf = busy_ns ? (dsp_samples / c.fs_hz) / (busy_ns * 1e-9) : 0;
	bool rx_ok = (live.frames > 0 && st.field_lock) || (off_frames_ > 0 && off_lock_);
	bool ok = rx_ok && (!with_tx || h.pos_placed > 0);
	std::string j = "{\"mode\":\"selfloop\",\"ok\":" + std::string(ok ? "true" : "false");
	j += ",\"board\":" + jstr(board);
	j += ",\"fs_hz\":" + jnum(c.fs_hz, 0) + ",\"fc_hz\":" + jnum(c.fc_hz, 0) + ",\"seconds\":" + jnum(wall, 2);
	j += ",\"rx_pipeline\":" + std::string(rxc.pipeline ? "true" : "false");
	j += ",\"t_first_block_s\":" + jnum(t_first, 3) + ",\"t_tx_session_s\":" + jnum(t_session, 3);
	if(!tx_session_err.empty()) j += ",\"tx_session_err\":" + jstr(tx_session_err);
	j += ",\"frames_live\":" + std::to_string(live.frames) + ",\"frames_offline\":" + std::to_string(off_frames_);
	j += ",\"rx\":{\"channel\":" + std::to_string(c.rx_channel) + ",\"source\":" + jstr(srcdesc) + ",\"source_ok\":" + (src_ok ? "true" : "false");
	j += ",\"samples\":" + std::to_string(ss.samples) + ",\"reads\":" + std::to_string(ss.reads) + ",\"empty_reads\":" + std::to_string(ss.empty_reads);
	j += ",\"source_drops\":" + std::to_string(sdrops) + ",\"queue_drops\":" + std::to_string(queue.drops()) + ",\"queue_peak\":" + std::to_string(queue.peak());
	j += ",\"dsp_samples\":" + std::to_string(dsp_samples.load()) + ",\"dsp_busy\":" + jnum(busy_ns * 1e-9 / wall, 3) + ",\"realtime_factor\":" + jnum(rtf, 2);
	j += ",\"levels\":" + lv.json(c.fs_hz);
	j += ",\"receiver\":{" + rx_stats_fields(st) + "},\"quality\":" + live_q + "}";
	j += ",\"offline\":" + off;
	j += ",\"tx\":" + txj;
	j += ",\"cpu\":" + cpu_json(c0, c1, wall, proc);
	j += ",\"jpegs\":[";
	for(size_t k = 0; k < jpegs.size(); k++) j += (k ? "," : "") + jstr(jpegs[k]);
	j += "]";
	j += ",\"device\":" + devdesc + "}";
	printf("%s\n", j.c_str());
	fflush(stdout);
	return ok ? 0 : 1;
}

} // namespace fpvrx
