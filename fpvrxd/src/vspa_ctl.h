// SPDX-License-Identifier: MPL-2.0
// fpvrxd --vspa: starts and stops the VSPA receiver by running vspa/board/tools/fpv_vspa.sh (up / down) in a
// worker thread and keeps its state for /status. The script owns every board step and the way back; this class
// only decides when, reports the current step, and takes the image down when its heartbeat stops.
#pragma once

#include <chrono>
#include <condition_variable>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace fpvrx {

class vspa_ctl {
public:
	struct config {
		std::string script;
		std::vector<std::pair<std::string, std::string>> env;   // for the script, on top of our own
		bool test_card = false;                                 // only reported in json()
		double run_limit_s = 0;                                 // stop by itself after this time (0 = never)
	};
	explicit vspa_ctl(const config &c);
	~vspa_ctl();                          // = shutdown()
	bool start(std::string &err);         // asynchronous; refused unless off / error
	bool stop(std::string &err);          // asynchronous; also aborts a start in progress
	void tick(bool ring_live);            // call a few times per second
	void shutdown();                      // blocking: aborts, runs down, joins
	std::string json() const;             // {"state":"off|starting|running|stopping|error","step":..,"error":..,"since_s":..}
	std::string state() const;

private:
	enum st { OFF, STARTING, RUNNING, STOPPING, ERROR_ };
	void loop();
	bool run_script(const char *verb, std::string &error);
	void set(st s);                       // m_ held
	config cfg_;
	mutable std::mutex m_;
	std::condition_variable cv_;
	st st_ = OFF;
	std::chrono::steady_clock::time_point since_, live_;
	std::string step_, error_, fault_;    // fault_: why a running image is taken down
	bool want_up_ = false, want_down_ = false, quit_ = false;
	int pid_ = 0;                         // running script (valid while m_ is held and != 0)
	bool pid_up_ = false;
	std::thread th_;
};

} // namespace fpvrx
