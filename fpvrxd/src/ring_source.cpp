// SPDX-License-Identifier: MPL-2.0
// fpvrxd: the live record-ring source (see ring_source.h).
#include "ring_source.h"

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstdio>
#include <mutex>
#include <thread>

namespace fpvrx {

namespace {

using clk = std::chrono::steady_clock;

class ring_source : public line_source {
public:
	explicit ring_source(const ring_source_config &c) : cfg_(c) {}
	double vfs_hz() const override { return cfg_.vfs_hz; }
	const char *kind() const override { return "ring"; }
	std::string describe() const override {
		line_source_stats s;
		stats(s);
		char b[256];
		if(s.ring.slots)
			snprintf(b, sizeof b, "VSPA record ring %#llx format %u, %u slots", (unsigned long long)cfg_.phys, s.ring.format, s.ring.slots);
		else
			snprintf(b, sizeof b, "VSPA record ring %#llx", (unsigned long long)cfg_.phys);
		return b;
	}
	void stats(line_source_stats &o) const override {
		std::lock_guard<std::mutex> lk(m_);
		o = st_;
	}

	bool run(std::atomic<bool> &stop, const std::function<void(const fpv_rec_hdr &, const uint16_t *)> &cb) override {
		const int fd = open(cfg_.mem.c_str(), O_RDONLY | O_SYNC);
		if(fd < 0) {
			fprintf(stderr, "fpvrxd: ring: cannot open %s: %s\n", cfg_.mem.c_str(), strerror(errno));
			return false;
		}
		struct stat sb;
		if(fstat(fd, &sb) == 0 && S_ISREG(sb.st_mode) && (uint64_t)sb.st_size < cfg_.phys + FPV_RING_MAP) {
			fprintf(stderr, "fpvrxd: ring: %s is shorter than offset + %zu bytes\n", cfg_.mem.c_str(), FPV_RING_MAP);
			close(fd);
			return false;
		}
		void *m = mmap(nullptr, FPV_RING_MAP, PROT_READ, MAP_SHARED, fd, (off_t)cfg_.phys);
		close(fd);
		if(m == MAP_FAILED) {
			fprintf(stderr, "fpvrxd: ring: mmap %s at %#llx: %s\n", cfg_.mem.c_str(), (unsigned long long)cfg_.phys, strerror(errno));
			return false;
		}
		const volatile uint8_t *base = static_cast<const volatile uint8_t *>(m);
		const volatile fpv_ring_head *h = reinterpret_cast<const volatile fpv_ring_head *>(base);
		ring_reader rd;
		uint32_t beat = h->rx_done;
		clk::time_point t_beat;                 // epoch: an old head that does not move is not "live"
		bool moved = false;
		clk::time_point t_pub{};
		while(!stop) {
			size_t n = 0;
			const ring_reader::result r = rd.poll(base, FPV_RING_MAP, n, cb);
			const auto now = clk::now();
			// the image rewrites the head at least every 8192 segments (45.5 ms), also without lock
			const uint32_t b = h->rx_done;
			if(b != beat || n) {
				beat = b;
				t_beat = now;
				moved = true;
			}
			const bool live = r == ring_reader::OK && moved && now - t_beat < std::chrono::milliseconds(500);
			if(now - t_pub >= std::chrono::milliseconds(50)) {
				t_pub = now;
				publish(rd, r, live, h);
			}
			// ~31 records per 2 ms; idle: 20 ms is enough to see a stream start (the ring holds 140 ms)
			if(!n) std::this_thread::sleep_for(std::chrono::milliseconds(live ? 2 : 20));
		}
		munmap(m, FPV_RING_MAP);
		return true;
	}

private:
	void publish(const ring_reader &rd, ring_reader::result r, bool live, const volatile fpv_ring_head *h) {
		line_source_stats s;
		s.records = rd.delivered;
		s.bytes = rd.delivered * rd.slot_bytes;
		s.drops = rd.lapped + rd.image_lost;
		ring_status &g = s.ring;
		g.valid = true;
		g.state = r == ring_reader::BAD_RING ? "bad_ring" : live ? "live" : r == ring_reader::OK ? "stopped" : "no_ring";
		g.live = live;
		g.lapped = rd.lapped;
		g.image_lost = rd.image_lost;
		g.restarts = rd.restarts;
		if(r == ring_reader::OK) {
			g.format = rd.format;
			g.slots = rd.slots;
			g.prod = h->prod;
			g.rx_ovr = h->rx_ovr;
			g.tx_under = h->tx_under;
			g.lines = h->lines;
			g.cyc_line_max = h->cyc_line_max;
			g.sync_state = h->sync_state;
			g.reacqs = h->reacqs;
			g.rx_done = h->rx_done;
		}
		std::lock_guard<std::mutex> lk(m_);
		st_ = s;
	}
	ring_source_config cfg_;
	mutable std::mutex m_;
	line_source_stats st_;
};

} // namespace

line_source *make_ring_source(const ring_source_config &cfg) { return new ring_source(cfg); }

} // namespace fpvrx
