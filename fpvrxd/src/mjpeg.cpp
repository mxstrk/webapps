// SPDX-License-Identifier: MPL-2.0
#include "mjpeg.h"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <string>

namespace fpvrx {

namespace {
bool send_all(int fd, const void *p, size_t n) {
	const char *c = (const char *)p;
	while(n) {
		ssize_t w = send(fd, c, n, MSG_NOSIGNAL);
		if(w <= 0) return false;
		c += w;
		n -= (size_t)w;
	}
	return true;
}
} // namespace

mjpeg_server::mjpeg_server(int port, int max_clients) : max_(max_clients) {
	fd_ = socket(AF_INET, SOCK_STREAM, 0);
	int one = 1;
	setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
	sockaddr_in a;
	memset(&a, 0, sizeof(a));
	a.sin_family = AF_INET;
	a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
	a.sin_port = htons((uint16_t)port);
	if(bind(fd_, (sockaddr *)&a, sizeof(a)) < 0 || listen(fd_, 8) < 0) {
		perror("fpvrxd mjpeg bind/listen");
		close(fd_);
		fd_ = -1;
		return;
	}
	th_ = std::thread([this] { accept_loop(); });
}

mjpeg_server::~mjpeg_server() {
	stop_ = true;
	if(fd_ >= 0) {
		shutdown(fd_, SHUT_RDWR);
		close(fd_);
	}
	if(th_.joinable()) th_.join();
	std::unique_lock<std::mutex> lk(mtx_);
	for(int c : cfds_) shutdown(c, SHUT_RDWR);
	cv_.notify_all();
	cv_.wait_for(lk, std::chrono::seconds(2), [this] { return active_ == 0; });
}

int mjpeg_server::clients() const {
	std::lock_guard<std::mutex> lk(mtx_);
	return active_;
}

void mjpeg_server::publish(std::shared_ptr<const std::vector<uint8_t>> jpeg, uint64_t seq) {
	std::lock_guard<std::mutex> lk(mtx_);
	jpeg_ = std::move(jpeg);
	seq_ = seq;
	cv_.notify_all();
}

void mjpeg_server::accept_loop() {
	while(!stop_) {
		int c = accept(fd_, nullptr, nullptr);
		if(c < 0) {
			if(stop_) break;
			continue;
		}
		std::unique_lock<std::mutex> lk(mtx_);
		if(active_ >= max_) {
			lk.unlock();
			const char *r = "HTTP/1.1 503 Busy\r\nContent-Length: 0\r\nConnection: close\r\n\r\n";
			send_all(c, r, strlen(r));
			close(c);
			continue;
		}
		active_++;
		cfds_.push_back(c);
		lk.unlock();
		std::thread([this, c] { client(c); }).detach();
	}
}

void mjpeg_server::client(int fd) {
	// read (and ignore) the request header, bounded in time
	timeval tv = { 0, 500000 };
	setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
	timeval stv = { 2, 0 };   // a stuck client is dropped instead of blocking forever
	setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &stv, sizeof(stv));
	char buf[1024];
	std::string req;
	while(req.find("\r\n\r\n") == std::string::npos && req.size() < 8192) {
		ssize_t r = recv(fd, buf, sizeof(buf), 0);
		if(r <= 0) break;
		req.append(buf, (size_t)r);
	}
	const char *hdr = "HTTP/1.1 200 OK\r\nContent-Type: multipart/x-mixed-replace; boundary=fpvframe\r\n"
	                  "Cache-Control: no-store\r\nConnection: close\r\n\r\n";
	bool alive = send_all(fd, hdr, strlen(hdr));
	uint64_t last = 0;
	while(alive && !stop_) {
		std::shared_ptr<const std::vector<uint8_t>> j;
		uint64_t seq;
		{
			std::unique_lock<std::mutex> lk(mtx_);
			cv_.wait_for(lk, std::chrono::seconds(1), [&] { return stop_ || (jpeg_ && seq_ != last); });
			if(stop_) break;
			if(!jpeg_ || seq_ == last) continue;
			j = jpeg_;
			seq = seq_;
		}
		last = seq;
		char ph[160];
		int n = snprintf(ph, sizeof ph, "--fpvframe\r\nContent-Type: image/jpeg\r\nContent-Length: %zu\r\nX-Frame-Seq: %llu\r\n\r\n", j->size(),
		                 (unsigned long long)seq);
		alive = send_all(fd, ph, (size_t)n) && send_all(fd, j->data(), j->size()) && send_all(fd, "\r\n", 2);
	}
	std::lock_guard<std::mutex> lk(mtx_);
	cfds_.erase(std::remove(cfds_.begin(), cfds_.end(), fd), cfds_.end());
	close(fd);
	active_--;
	cv_.notify_all();
}

} // namespace fpvrx
