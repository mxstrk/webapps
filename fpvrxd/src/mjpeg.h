// SPDX-License-Identifier: MPL-2.0
// fpvrxd: tiny MJPEG server (multipart/x-mixed-replace) on a loopback port, for low-latency
// viewing next to the polled /frame.jpg. One thread per client, at most max_clients (more are
// answered 503 and closed). Any request path gets the stream. A slow client simply skips
// frames: it always gets the newest JPEG when it is ready for the next one.
#pragma once

#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

namespace fpvrx {

class mjpeg_server {
public:
	mjpeg_server(int port, int max_clients = 4);
	~mjpeg_server();
	mjpeg_server(const mjpeg_server &) = delete;
	mjpeg_server &operator=(const mjpeg_server &) = delete;
	bool ok() const { return fd_ >= 0; }
	void publish(std::shared_ptr<const std::vector<uint8_t>> jpeg, uint64_t seq);
	int clients() const;

private:
	void accept_loop();
	void client(int fd);
	int fd_ = -1, max_;
	volatile bool stop_ = false;
	mutable std::mutex mtx_;
	std::condition_variable cv_;
	std::shared_ptr<const std::vector<uint8_t>> jpeg_;
	uint64_t seq_ = 0;
	std::vector<int> cfds_;
	int active_ = 0;
	std::thread th_;
};

} // namespace fpvrx
