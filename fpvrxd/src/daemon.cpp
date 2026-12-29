// SPDX-License-Identifier: MPL-2.0
// fpvrxd: the daemon - source thread -> bounded queue -> DSP thread (pal_receiver) -> JPEG
// thread (latest frame only, so the DSP never waits for the encoder) -> HTTP (/status,
// /frame.jpg, /config, /tx/*) on 127.0.0.1:port and the optional MJPEG port.
//
// Threads and ownership:
//   source  : sample_source::run, copies each block into the queue (drop-oldest when full)
//   dsp     : owns the pal_receiver; rebuilds it when /config changed; on_frame copies the
//             frame into the single "pending" slot (a busy encoder = the frame is skipped)
//   jpeg    : encodes the pending frame, publishes a shared_ptr (HTTP + MJPEG read it)
//   http    : rfnm_httpd accept thread; reads snapshots under `mtx`
//   main    : 4 Hz housekeeping (CPU/fps windows, TX auto-disarm, source end, signals)
//
// Records mode (--records, the VSPA path): no IQ, no queue, no DSP thread. The record source
// thread runs the line_decoder itself (a few us per line); frames go the same way to JPEG.
// Ring mode (--ring) is the same with the running VSPA image's record ring as the source. It never ends:
// without an image, or when the image stops, the state is "waiting" until records come again.
#include "daemon.h"
#include "jpeg.h"
#include "line_source.h"
#include "mjpeg.h"
#include "pal.h"
#include "rfnm_httpd.h"
#include "rfnm_json.h"
#include "ring_source.h"
#include "vspa_ctl.h"

#include <sys/resource.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <deque>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

namespace fpvrx {

namespace {

std::atomic<bool> g_stop{ false };
void on_signal(int) { g_stop = true; }

using clk = std::chrono::steady_clock;
double secs(clk::duration d) { return std::chrono::duration<double>(d).count(); }

std::string num(double v, int prec = 3) {
	if(!std::isfinite(v)) return "null";
	char b[64];
	snprintf(b, sizeof b, "%.*f", prec, v);
	return b;
}
std::string u64(uint64_t v) { return std::to_string(v); }
const char *tf(bool b) { return b ? "true" : "false"; }

rfnm::http_resp err(int code, const std::string &m) { return { code, "{\"err\":\"" + rfnm::jesc(m) + "\"}" }; }

double process_cpu_s() {
	rusage ru;
	getrusage(RUSAGE_SELF, &ru);
	return ru.ru_utime.tv_sec + ru.ru_stime.tv_sec + 1e-6 * (ru.ru_utime.tv_usec + ru.ru_stime.tv_usec);
}

// ---- bounded block queue: drop-oldest, counts drops ----------------------------------------------
struct block_item {
	std::vector<int16_t> iq;
	uint64_t sample_index = 0;
};
class block_queue {
public:
	explicit block_queue(size_t cap) : cap_(cap) {}
	void push(const source_block &b) {
		std::unique_lock<std::mutex> lk(m_);
		if(closed_) return;
		block_item it;
		if(!pool_.empty()) {
			it = std::move(pool_.back());
			pool_.pop_back();
		}
		lk.unlock();
		it.iq.assign(b.iq, b.iq + 2 * b.count);
		it.sample_index = b.sample_index;
		lk.lock();
		if(q_.size() >= cap_) {
			pool_.push_back(std::move(q_.front()));
			q_.pop_front();
			drops_++;
		}
		q_.push_back(std::move(it));
		cv_.notify_one();
	}
	bool pop(block_item &out, int timeout_ms) {
		std::unique_lock<std::mutex> lk(m_);
		cv_.wait_for(lk, std::chrono::milliseconds(timeout_ms), [&] { return closed_ || !q_.empty(); });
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
		return closed_;
	}
	uint64_t drops() const {
		std::lock_guard<std::mutex> lk(m_);
		return drops_;
	}
	size_t depth() const {
		std::lock_guard<std::mutex> lk(m_);
		return q_.size();
	}

private:
	mutable std::mutex m_;
	std::condition_variable cv_;
	std::deque<block_item> q_;
	std::vector<block_item> pool_;
	size_t cap_;
	bool closed_ = false;
	uint64_t drops_ = 0;
};

// ---- daemon state --------------------------------------------------------------------------------
struct daemon_state {
	app_config cfg;
	std::string source_kind;          // what was asked for
	std::mutex mtx;                   // guards the fields marked (m)
	clk::time_point t_start = clk::now();

	// (m) status
	std::string state = "idle";
	std::string last_error;
	std::string board = "unknown";
	tx_policy policy = tx_policy::NONE;
	rx_config rxc;                    // (m) current receiver config
	bool rx_dirty = false;            // (m) DSP rebuilds the receiver
	rx_stats stats;                   // (m) snapshot after every block

	// source
	void *dev = nullptr;
	std::unique_ptr<sample_source> src;
	std::unique_ptr<vspa_ctl> vspa;      // --vspa
	std::unique_ptr<line_source> lsrc;   // records mode (src stays null)
	std::atomic<bool> src_stop{ false };
	std::atomic<bool> src_done{ false }, src_failed{ false };
	block_queue queue{ 96 };          // 96 x 64 k samples = 250 ms at 25 MS/s
	std::atomic<uint64_t> gap_drops{ 0 };
	std::thread th_src, th_dsp, th_jpeg;

	// dsp accounting (written by the DSP thread)
	std::atomic<uint64_t> busy_ns{ 0 }, dsp_samples{ 0 };

	// frame hand-off DSP -> JPEG
	std::mutex fm;
	std::condition_variable fcv;
	frame_out pending;
	bool has_pending = false;
	std::atomic<uint64_t> jpeg_skipped{ 0 };

	// (m) latest JPEG
	std::shared_ptr<const std::vector<uint8_t>> jpeg;
	uint64_t jpeg_seq = 0;
	double jpeg_ms = 0;               // EWMA
	size_t jpeg_bytes = 0;
	std::string jpeg_backend = "own";
	std::unique_ptr<mjpeg_server> mjpeg;

	// (m) windowed rates, updated by the main loop
	double fps = 0, cpu_busy = 0, rt_factor = 0, cpu_process = 0;

	// TX (m)
	std::unique_ptr<radio_tx> radio;
	bool tx_armed = false;
	clk::time_point tx_until;
	std::string tx_antenna;
	double tx_freq = 0;
	std::string tx_error;
	std::shared_ptr<card_stream> tx_card;

	// ---- threads ----
	void start_source() {
		th_src = std::thread([this] {
			uint64_t expect = 0;
			bool first = true;
			bool ok = src->run(src_stop, [&](const source_block &b) {
				if(!first && b.sample_index != expect) gap_drops++;
				first = false;
				expect = b.sample_index + b.count;
				queue.push(b);
			});
			if(!ok && !src_stop) src_failed = true;
			src_done = true;
			queue.close();
		});
	}

	// records mode: source thread = decoder thread
	void start_records() {
		th_src = std::thread([this] {
			std::unique_ptr<line_decoder> dec;
			uint64_t n = 0;
			bool ok = lsrc->run(src_stop, [&](const fpv_rec_hdr &h, const uint16_t *s) {
				bool rebuild = !dec;
				line_decoder_config dc;
				{
					std::lock_guard<std::mutex> lk(mtx);
					if(rx_dirty) rebuild = true;
					rx_dirty = false;
					dc.colour = rxc.colour;
					dc.pal_d = rxc.pal_d;
				}
				if(rebuild) {
					dc.vfs_hz = cfg.vfs_hz;
					dc.in_per_video = (uint32_t)cfg.in_per_video;
					dc.unit_hz = cfg.vfs_hz / 32768;
					dc.native = !cfg.px720;
					dec.reset(new line_decoder(dc));
					dec->on_frame = [this](const frame_out &f) { on_frame(f); };
				}
				uint64_t v0 = dec->video_index();
				auto t0 = clk::now();
				dec->push(h, s);
				busy_ns += (uint64_t)std::chrono::duration_cast<std::chrono::nanoseconds>(clk::now() - t0).count();
				// signal time in input samples (cfg.fs_hz = vfs * in_per_video in this mode)
				uint64_t v1 = dec->video_index();
				if(v0 && v1 > v0 && v1 - v0 < 1u << 20) dsp_samples += (v1 - v0) * (uint64_t)cfg.in_per_video;
				if((++n & 63) == 0 || h.line == pal_timing::f2_last) {
					std::lock_guard<std::mutex> lk(mtx);
					stats = dec->stats();
				}
			});
			if(dec) {
				std::lock_guard<std::mutex> lk(mtx);
				stats = dec->stats();
			}
			if(!ok && !src_stop) src_failed = true;
			src_done = true;
		});
	}

	void dsp_loop() {
		std::unique_ptr<pal_receiver> rx;
		block_item it;
		for(;;) {
			if(!queue.pop(it, 100)) {
				if(queue.closed() || g_stop) break;
				continue;
			}
			bool rebuild = !rx;
			rx_config rc;
			{
				std::lock_guard<std::mutex> lk(mtx);
				if(rx_dirty) rebuild = true;
				rx_dirty = false;
				rc = rxc;
			}
			if(rebuild) {
				rx.reset(new pal_receiver(rc));
				rx->on_frame = [this](const frame_out &f) { on_frame(f); };
			}
			auto t0 = clk::now();
			rx->push(it.iq.data(), it.iq.size() / 2);
			busy_ns += (uint64_t)std::chrono::duration_cast<std::chrono::nanoseconds>(clk::now() - t0).count();
			dsp_samples += it.iq.size() / 2;
			std::lock_guard<std::mutex> lk(mtx);
			stats = rx->stats();
		}
	}

	void on_frame(const frame_out &f) {
		std::lock_guard<std::mutex> lk(fm);
		if(has_pending) jpeg_skipped++;   // encoder still busy with an older frame: replace it
		pending.w = f.w;
		pending.h = f.h;
		pending.y = f.y;
		pending.cb = f.cb;
		pending.cr = f.cr;
		pending.seq = f.seq;
		pending.sample_index = f.sample_index;
		pending.colour = f.colour;
		pending.c422 = f.c422;
		has_pending = true;
		fcv.notify_one();
	}

	void jpeg_loop() {
		jpeg_encoder enc;
		frame_out f;
		for(;;) {
			{
				std::unique_lock<std::mutex> lk(fm);
				fcv.wait_for(lk, std::chrono::milliseconds(200), [&] { return has_pending || g_stop; });
				if(g_stop) break;
				if(!has_pending) continue;
				std::swap(f, pending);
				has_pending = false;
			}
			auto t0 = clk::now();
			auto out = std::make_shared<std::vector<uint8_t>>();
			int q;
			{
				std::lock_guard<std::mutex> lk(mtx);
				q = cfg.quality;
			}
			if(!enc.encode(f.y.data(), f.cb.data(), f.cr.data(), f.w, f.h, q, *out, f.c422)) continue;
			double ms = secs(clk::now() - t0) * 1e3;
			std::shared_ptr<const std::vector<uint8_t>> pub = out;
			uint64_t seq;
			{
				std::lock_guard<std::mutex> lk(mtx);
				seq = ++jpeg_seq;   // monotonic across receiver rebuilds; 0 = "no frame yet"
				jpeg = pub;
				jpeg_ms = jpeg_ms > 0 ? 0.8 * jpeg_ms + 0.2 * ms : ms;
				jpeg_bytes = pub->size();
				jpeg_backend = enc.backend_name();
			}
			if(mjpeg) mjpeg->publish(pub, seq);
		}
	}

	// ---- JSON ----
	std::string config_json_locked() const {
		std::string j = "{";
		bool f = true;
		rfnm::jkv_raw(j, "colour", tf(rxc.colour), f);
		rfnm::jkv_raw(j, "pal_d", tf(rxc.pal_d), f);
		rfnm::jkv_raw(j, "polarity", std::to_string(rxc.polarity), f);
		rfnm::jkv_raw(j, "nco_hz", num(rxc.nco_hz, 1), f);
		return j + "}";
	}

	std::string tx_json_locked() {
		std::string j = "{";
		bool f = true;
		rfnm::jkv_raw(j, "enabled", tf(cfg.tx_enabled && radio), f);
		rfnm::jkv(j, "policy", tx_policy_str(policy), f);
		rfnm::jkv(j, "board", board, f);
		rfnm::jkv_raw(j, "armed", tf(tx_armed), f);
		double rem = tx_armed ? std::max(0.0, secs(tx_until - clk::now())) : 0;
		rfnm::jkv_raw(j, "armed_remaining_s", num(rem, 1), f);
		rfnm::jkv_raw(j, "power_cap_dbm", std::to_string(cfg.tx_cap_dbm), f);
		rfnm::jkv_raw(j, "hard_cap_dbm", std::to_string(FPVRXD_TX_HARD_CAP_DBM), f);
		int lo, hi;
		rfnm::jkv_raw(j, "power_range", radio && radio->power_range(&lo, &hi) ? "[" + std::to_string(lo) + "," + std::to_string(hi) + "]" : "null", f);
		rfnm::jkv_raw(j, "power_dbm_applied", radio && tx_armed ? std::to_string(radio->power_applied_dbm()) : "null", f);
		rfnm::jkv(j, "antenna", radio && tx_armed ? radio->path_applied() : tx_antenna, f);
		rfnm::jkv_raw(j, "freq_lo_hz", num(tx_freq, 0), f);
		std::string le = tx_error;
		if(radio) {
			tx_health h;
			radio->health(h);
			if(le.empty()) le = h.last_error;
			rfnm::jkv_raw(j, "health",
			              "{\"samples\":" + u64(h.samples) + ",\"writes\":" + u64(h.writes) + ",\"underruns\":" + u64(h.underruns) +
			                  ",\"drops\":" + u64(h.drops) + ",\"refusals\":" + u64(h.refusals) + ",\"lead_us\":" + std::to_string(h.lead_us) + "}",
			              f);
		}
		rfnm::jkv(j, "last_error", le, f);
		return j + "}";
	}

	std::string status_json() {
		source_stats ss;
		line_source_stats ls;
		if(src) src->stats(ss);
		if(lsrc) {
			lsrc->stats(ls);
			ss.drops = ls.drops;
		}
		std::lock_guard<std::mutex> lk(mtx);
		std::string j = "{";
		bool f = true;
		rfnm::jkv(j, "state", state, f);
		rfnm::jkv_raw(j, "uptime", num(secs(clk::now() - t_start), 1), f);
		rfnm::jkv(j, "board", board, f);
		rfnm::jkv(j, "source", src ? src->kind() : lsrc ? lsrc->kind() : "none", f);
		rfnm::jkv(j, "source_desc", src ? src->describe() : lsrc ? lsrc->describe() : "", f);
		rfnm::jkv_raw(j, "fc_hz", num(src && src->fc_hz() > 0 ? src->fc_hz() : cfg.fc_hz, 0), f);
		rfnm::jkv_raw(j, "fs_hz", num(cfg.fs_hz, 0), f);
		rfnm::jkv_raw(j, "config", config_json_locked(), f);
		uint64_t sdrops = ss.drops + gap_drops, qdrops = queue.drops();
		rx_stats rs = stats;
		if(ls.ring.valid) {
			// the decoder only sees records, and there are none without field lock: the locks come from the ring head
			const uint32_t y = ls.ring.live ? ls.ring.sync_state : 0;
			rs.line_lock = y & 0x10;
			rs.field_lock = y & 0x20;
			rs.polarity = (y & 3) == 1 ? 1 : (y & 3) == 3 ? -1 : 0;
			rs.colour = rs.colour && rs.field_lock;
		}
		std::string r = "{" + rx_stats_fields(rs);
		r += ",\"fps\":" + num(fps, 2);
		r += ",\"drops\":" + u64(sdrops + qdrops);
		r += ",\"source_drops\":" + u64(sdrops);
		r += ",\"queue_drops\":" + u64(qdrops);
		r += ",\"queue_depth\":" + u64(queue.depth());
		r += ",\"cpu_busy\":" + num(cpu_busy, 3);
		r += ",\"cpu_process\":" + num(cpu_process, 3);
		r += ",\"realtime_factor\":" + num(rt_factor, 2);
		r += ",\"jpeg_ms\":" + num(jpeg_ms, 2);
		r += ",\"jpeg_bytes\":" + u64(jpeg_bytes);
		r += ",\"jpeg_backend\":\"" + jpeg_backend + "\"";
		r += ",\"jpeg_quality\":" + std::to_string(cfg.quality);
		r += ",\"jpeg_skipped\":" + u64(jpeg_skipped);
		r += ",\"frame_seq\":" + u64(jpeg_seq);
		r += ",\"mjpeg_clients\":" + std::to_string(mjpeg ? mjpeg->clients() : 0);
		r += "}";
		rfnm::jkv_raw(j, "rx", r, f);
		if(vspa) rfnm::jkv_raw(j, "vspa", vspa->json(), f);
		if(ls.ring.valid) {
			const ring_status &g = ls.ring;
			rfnm::jkv_raw(j, "ring",
			              "{\"state\":\"" + std::string(g.state) + "\",\"format\":" + u64(g.format) + ",\"slots\":" + u64(g.slots) + ",\"records\":" +
			                  u64(ls.records) + ",\"prod\":" + u64(g.prod) + ",\"lapped\":" + u64(g.lapped) + ",\"image_lost\":" + u64(g.image_lost) +
			                  ",\"restarts\":" + u64(g.restarts) + ",\"rx_ovr\":" + u64(g.rx_ovr) + ",\"tx_under\":" + u64(g.tx_under) + ",\"lines\":" +
			                  u64(g.lines) + ",\"reacqs\":" + u64(g.reacqs) + ",\"line_budget\":" + num(g.cyc_line_max / 47186.0, 3) + "}",
			              f);
		}
		rfnm::jkv_raw(j, "tx", tx_json_locked(), f);
		rfnm::jkv(j, "last_error", last_error, f);
		return j + "}";
	}

	// ---- TX ----
	void disarm_locked(const char *why) {
		if(!tx_armed) return;
		if(radio) radio->stop();
		tx_armed = false;
		tx_card.reset();
		fprintf(stderr, "fpvrxd: tx disarmed (%s)\n", why);
	}

	rfnm::http_resp tx_arm(const std::string &body) {
		rfnm::jv b;
		if(!body.empty() && !rfnm::jparse(body, b)) return err(400, "bad json");
		std::lock_guard<std::mutex> lk(mtx);
		if(policy == tx_policy::NONE) return err(403, "tx not available (board.conf TX_ALLOWED absent/0)");
		if(!cfg.tx_enabled) return err(403, "tx not available (daemon started without --tx 1)");
		if(!radio) return err(403, "tx not available (no radio adapter: built without librfnm or device open failed)");
		if(tx_armed) return err(409, "already armed");
		const rfnm::jv *pp = b.get("power_dbm");
		if(!pp || pp->t != rfnm::jv::NUM) return err(400, "power_dbm required");
		int pwr = (int)std::lround(pp->n);
		if(pwr > cfg.tx_cap_dbm || pwr > FPVRXD_TX_HARD_CAP_DBM) return err(409, "power_dbm above cap " + std::to_string(cfg.tx_cap_dbm));
		double dur = b.num("duration_s", 30);
		if(!(dur > 0 && dur <= 120)) return err(400, "duration_s must be 0 < d <= 120");
		std::string ant = b.str("antenna", cfg.antenna);
		tx_start_params p;
		p.fs_hz = cfg.fs_hz;
		p.fc_hz = b.num("freq_lo_hz", cfg.fc_hz);
		p.power_dbm = pwr;
		p.power_cap_dbm = cfg.tx_cap_dbm;
		p.antenna = ant;
		synth_config sc = cfg.synth;
		sc.fs_hz = cfg.fs_hz;
		sc.cnr_db = 1000;      // no noise on air
		sc.conj = false;
		auto card = std::make_shared<card_stream>(sc);
		std::string e;
		if(!radio->start(p, [card](int16_t *iq, size_t n, uint64_t) { card->generate(iq, n); }, e)) {
			tx_error = e;
			return err(409, "tx start refused: " + e);
		}
		tx_card = card;
		tx_armed = true;
		tx_until = clk::now() + std::chrono::milliseconds((int64_t)(dur * 1000));
		tx_antenna = ant;
		tx_freq = p.fc_hz;
		tx_error.clear();
		fprintf(stderr, "fpvrxd: tx armed %d dBm %s %.0f Hz for %.0f s\n", pwr, ant.c_str(), p.fc_hz, dur);
		return { 200, "{\"ok\":true,\"tx\":" + tx_json_locked() + "}" };
	}

	// ---- HTTP ----
	rfnm::http_resp handle(const rfnm::http_req &r) {
		if(r.method == "GET" && r.path == "/status") return { 200, status_json() };
		if(r.method == "GET" && r.path == "/frame.jpg") {
			std::shared_ptr<const std::vector<uint8_t>> j;
			uint64_t seq;
			{
				std::lock_guard<std::mutex> lk(mtx);
				j = jpeg;
				seq = jpeg_seq;
			}
			rfnm::http_resp resp;
			if(!j) {
				resp.code = 204;
				return resp;
			}
			resp.code = 200;
			resp.body.assign((const char *)j->data(), j->size());
			resp.content_type = "image/jpeg";
			resp.extra_headers = "X-Frame-Seq: " + u64(seq) + "\r\n";
			return resp;
		}
		if((r.method == "PUT" || r.method == "POST") && r.path == "/config") {
			rfnm::jv b;
			if(!rfnm::jparse(r.body, b) || b.t != rfnm::jv::OBJ) return err(400, "bad json");
			std::lock_guard<std::mutex> lk(mtx);
			rx_config n = rxc;
			for(const auto &kv : b.o) {
				const std::string &k = kv.first;
				const rfnm::jv &v = kv.second;
				if(k == "colour" || k == "pal_d") {
					if(v.t != rfnm::jv::BOO) return err(400, k + " must be bool");
					(k == "colour" ? n.colour : n.pal_d) = v.b;
				} else if(k == "polarity") {
					if(v.t != rfnm::jv::NUM || (v.n != 0 && v.n != 1 && v.n != -1)) return err(400, "polarity must be -1, 0 or 1");
					n.polarity = (int)v.n;
				} else if(k == "nco_hz") {
					if(v.t != rfnm::jv::NUM || !(std::fabs(v.n) < cfg.fs_hz / 2)) return err(400, "nco_hz must be |f| < fs/2");
					n.nco_hz = v.n;
				} else if(k == "quality") {
					if(v.t != rfnm::jv::NUM || v.n < 1 || v.n > 100) return err(400, "quality must be 1..100");
					cfg.quality = (int)v.n;
				} else {
					return err(400, "unknown key " + k);
				}
			}
			rxc = n;
			rx_dirty = true;
			return { 200, "{\"ok\":true,\"config\":" + config_json_locked() + "}" };
		}
		if(r.method == "POST" && (r.path == "/rx/start" || r.path == "/rx/stop")) {
			if(!vspa) return err(409, "start/stop needs a daemon in --vspa mode");
			std::string e;
			if(!(r.path == "/rx/start" ? vspa->start(e) : vspa->stop(e))) return err(409, e);
			return { 200, "{\"ok\":true,\"vspa\":" + vspa->json() + "}" };
		}
		if(r.method == "GET" && r.path == "/tx/status") {
			std::lock_guard<std::mutex> lk(mtx);
			return { 200, tx_json_locked() };
		}
		if(r.method == "POST" && r.path == "/tx/arm") return tx_arm(r.body);
		if(r.method == "POST" && r.path == "/tx/disarm") {
			std::lock_guard<std::mutex> lk(mtx);
			if(!radio) return err(403, "tx not available");
			disarm_locked("request");
			return { 200, "{\"ok\":true,\"tx\":" + tx_json_locked() + "}" };
		}
		return {};
	}
};

} // namespace

std::string rx_stats_fields(const rx_stats &s) {
	std::string j;
	j += "\"samples\":" + u64(s.samples);
	j += ",\"polarity\":" + std::to_string(s.polarity);
	j += ",\"line_lock\":" + std::string(tf(s.line_lock));
	j += ",\"field_lock\":" + std::string(tf(s.field_lock));
	j += ",\"colour\":" + std::string(tf(s.colour));
	j += ",\"lines\":" + u64(s.lines);
	j += ",\"lines_hit\":" + u64(s.lines_hit);
	j += ",\"lines_missed\":" + u64(s.lines_missed);
	j += ",\"relocks\":" + u64(s.relocks);
	j += ",\"vsyncs\":" + u64(s.vsyncs);
	j += ",\"field_resyncs\":" + u64(s.field_resyncs);
	j += ",\"frames\":" + u64(s.frames);
	j += ",\"sync_mhz\":" + num(s.sync_mhz);
	j += ",\"blank_mhz\":" + num(s.blank_mhz);
	j += ",\"depth_mhz\":" + num(s.depth_mhz);
	j += ",\"burst_rel\":" + num(s.burst_rel);
	j += ",\"line_us\":" + num(s.line_us, 4);
	j += ",\"edge_jitter_ns\":" + num(s.edge_jitter_ns, 1);
	j += ",\"snr_db\":" + num(s.snr_db, 1);
	return j;
}

int run_daemon(const app_config &cfg_in, const std::string &kind) {
	signal(SIGINT, on_signal);
	signal(SIGTERM, on_signal);
	signal(SIGPIPE, SIG_IGN);
	g_stop = false;
	auto d = std::make_unique<daemon_state>();
	d->cfg = cfg_in;
	d->cfg.tx_cap_dbm = std::min(d->cfg.tx_cap_dbm, FPVRXD_TX_HARD_CAP_DBM);
	d->source_kind = kind;
	d->rxc = cfg_in.rx;
	d->rxc.fs_hz = cfg_in.fs_hz;
	d->policy = tx_policy_from_boardconf(d->cfg.boardconf.c_str(), &d->board);

	// source
	if(kind == "loopback") {
		synth_config sc = d->cfg.synth;
		sc.fs_hz = d->cfg.fs_hz;
		sc.realtime = true;
		d->src.reset(make_synth_source(sc));
	} else if(kind == "records") {
		record_replay_config rc;
		rc.path = d->cfg.records_path;
		rc.vfs_hz = d->cfg.vfs_hz;
		rc.realtime = true;
		rc.loop = d->cfg.loop;
		d->lsrc.reset(make_record_replay_source(rc));
		d->cfg.fs_hz = d->cfg.vfs_hz * d->cfg.in_per_video;   // the VSPA's input rate, for /status and the rt factor
	} else if(kind == "ring") {
		ring_source_config rc;
		rc.mem = d->cfg.ring_mem;
		rc.phys = d->cfg.ring_phys;
		rc.vfs_hz = d->cfg.vfs_hz;
		d->lsrc.reset(make_ring_source(rc));
		d->cfg.fs_hz = d->cfg.vfs_hz * d->cfg.in_per_video;
	} else if(kind == "replay") {
		replay_config rc;
		rc.path = d->cfg.replay_path;
		rc.fs_hz = d->cfg.fs_hz;
		rc.fc_hz = d->cfg.fc_hz;
		rc.realtime = true;
		rc.loop = d->cfg.loop;
		d->src.reset(make_replay_source(rc));
	} else {
		std::string e;
		d->dev = rfnm_device_open(d->cfg.fs_hz, e);
		if(d->dev) {
			rfnm_rx_config rc;
			rc.fs_hz = d->cfg.fs_hz;
			rc.fc_hz = d->cfg.fc_hz;
			rc.gain_db = d->cfg.gain_db;
			rc.agc = d->cfg.agc;
			rc.antenna = d->cfg.antenna;
			rc.channel = d->cfg.rx_channel;
			d->src.reset(make_rfnm_rx_source(rc, d->dev));
			if(!d->src) d->last_error = "rx source unavailable";
			if(d->cfg.tx_enabled && d->policy != tx_policy::NONE) d->radio.reset(make_rfnm_tx(d->dev, d->policy));
		} else {
			d->last_error = "no radio: " + e;
		}
		if(!d->src) fprintf(stderr, "fpvrxd: %s - serving the API idle\n", d->last_error.c_str());
	}

	std::vector<rfnm::endpoint_desc> eps = {
		{ "GET", "/status", "receiver, source, JPEG and TX state" },
		{ "GET", "/frame.jpg", "latest decoded frame (image/jpeg, X-Frame-Seq; 204 before the first)" },
		{ "PUT", "/config", "{colour,pal_d,polarity,nco_hz,quality} partial" },
		{ "POST", "/rx/start", "--vspa: load and start the VSPA receiver (asynchronous, see vspa in /status)" },
		{ "POST", "/rx/stop", "--vspa: stop it and restore the stock image" },
		{ "GET", "/tx/status", "TX gates and adapter state" },
		{ "POST", "/tx/arm", "{power_dbm,antenna,duration_s} transmit the test card (gated)" },
		{ "POST", "/tx/disarm", "stop transmitting" },
	};
	daemon_state *dp = d.get();
	rfnm::httpd http(d->cfg.port, "fpv", 1, eps, [dp](const rfnm::http_req &r) { return dp->handle(r); });
	if(!http.ok()) {
		fprintf(stderr, "fpvrxd: cannot listen on 127.0.0.1:%d\n", d->cfg.port);
		return 1;
	}
	if(d->cfg.mjpeg_port > 0) {
		d->mjpeg.reset(new mjpeg_server(d->cfg.mjpeg_port));
		if(!d->mjpeg->ok()) d->mjpeg.reset();
	}
	fprintf(stderr, "fpvrxd: http 127.0.0.1:%d%s, source %s, tx policy %s%s\n", d->cfg.port,
	        d->mjpeg ? (", mjpeg :" + std::to_string(d->cfg.mjpeg_port)).c_str() : "",
	        d->src ? d->src->describe().c_str() : d->lsrc ? d->lsrc->describe().c_str() : "none",
	        tx_policy_str(d->policy), d->cfg.tx_enabled ? " (--tx 1)" : "");

	d->th_jpeg = std::thread([dp] { dp->jpeg_loop(); });
	if(d->src) {
		d->state = "receiving";
		d->start_source();
		d->th_dsp = std::thread([dp] { dp->dsp_loop(); });
	} else if(d->lsrc) {
		d->state = "receiving";
		d->start_records();
	}

	if(d->cfg.vspa) {
		vspa_ctl::config vc;
		char b[32];
		snprintf(b, sizeof b, "%.0f", d->cfg.fc_hz);
		vc.script = d->cfg.vspa_script;
		vc.env = { { "FPV_FC", b }, { "FPV_VSPA_GAIN", std::to_string(d->cfg.vspa_gain_db) }, { "FPV_VSPA_ANTENNA", d->cfg.vspa_antenna },
		           { "FPV_TX_CARD", d->cfg.vspa_tx_card } };
		vc.run_limit_s = d->cfg.vspa_seconds;
		vc.test_card = !d->cfg.vspa_tx_card.empty();
		auto v = std::make_unique<vspa_ctl>(vc);
		std::string e;
		if(d->cfg.vspa_autostart) v->start(e);
		std::lock_guard<std::mutex> lk(d->mtx);
		d->vspa = std::move(v);
	}

	// housekeeping
	int rc = 0;
	auto tw = clk::now();
	uint64_t busy0 = 0, samp0 = 0, frames0 = 0;
	double cpu0 = process_cpu_s();
	while(!g_stop) {
		std::this_thread::sleep_for(std::chrono::milliseconds(250));
		double el = secs(clk::now() - tw);
		if(el >= 1.0) {
			uint64_t busy = d->busy_ns, samp = d->dsp_samples;
			double cpu = process_cpu_s();
			std::lock_guard<std::mutex> lk(d->mtx);
			uint64_t fr = d->stats.frames;
			if(fr < frames0) frames0 = 0;   // receiver rebuilt
			d->fps = (fr - frames0) / el;
			d->cpu_busy = (busy - busy0) * 1e-9 / el;
			d->rt_factor = busy > busy0 ? ((samp - samp0) / d->cfg.fs_hz) / ((busy - busy0) * 1e-9) : 0;
			d->cpu_process = (cpu - cpu0) / el;
			busy0 = busy;
			samp0 = samp;
			frames0 = fr;
			cpu0 = cpu;
			tw = clk::now();
		}
		line_source_stats ls;
		if(d->lsrc) d->lsrc->stats(ls);
		if(d->vspa) d->vspa->tick(ls.ring.live);
		std::lock_guard<std::mutex> lk(d->mtx);
		if(ls.ring.valid && !d->src_done) d->state = ls.ring.live ? "receiving" : "waiting";
		if(d->tx_armed && clk::now() >= d->tx_until) d->disarm_locked("duration elapsed");
		if((d->src || d->lsrc) && d->src_done && (d->state == "receiving" || d->state == "waiting")) {
			d->state = "idle";
			if(d->src_failed) {
				d->last_error = "source failed";
				if(kind == "rfnm" || kind == "ring") {   // let systemd restart us
					rc = 1;
					g_stop = true;
				}
			} else {
				d->last_error = "source ended";
			}
		}
	}
	fprintf(stderr, "fpvrxd: stopping\n");
	{
		std::lock_guard<std::mutex> lk(d->mtx);
		d->disarm_locked("shutdown");
	}
	if(d->vspa) d->vspa->shutdown();   // stock image back before anything else; /status still answers
	d->src_stop = true;
	g_stop = true;
	if(d->th_src.joinable()) d->th_src.join();
	d->queue.close();
	if(d->th_dsp.joinable()) d->th_dsp.join();
	d->fcv.notify_all();
	if(d->th_jpeg.joinable()) d->th_jpeg.join();
	d->mjpeg.reset();
	d->radio.reset();
	d->src.reset();
	d->lsrc.reset();
	if(d->dev) rfnm_device_close(d->dev);
	return rc;
}

} // namespace fpvrx
