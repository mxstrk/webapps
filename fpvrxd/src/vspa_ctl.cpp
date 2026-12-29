// SPDX-License-Identifier: MPL-2.0
#include "vspa_ctl.h"

#include "rfnm_json.h"

#include <fcntl.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

#include <cerrno>
#include <csignal>
#include <cstdio>
#include <cstring>

extern char **environ;

namespace fpvrx {

using clk = std::chrono::steady_clock;
static double since_s(clk::time_point t) { return std::chrono::duration<double>(clk::now() - t).count(); }

vspa_ctl::vspa_ctl(const config &c) : cfg_(c), since_(clk::now()), live_(clk::now()) {
	th_ = std::thread([this] { loop(); });
}
vspa_ctl::~vspa_ctl() { shutdown(); }

void vspa_ctl::set(st s) {
	st_ = s;
	since_ = live_ = clk::now();
	step_.clear();
}

bool vspa_ctl::start(std::string &err) {
	std::lock_guard<std::mutex> lk(m_);
	if(quit_ || want_up_ || want_down_ || (st_ != OFF && st_ != ERROR_)) {
		err = "receiver is not off";
		return false;
	}
	want_up_ = true;
	error_.clear();
	fault_.clear();
	set(STARTING);
	cv_.notify_all();
	return true;
}

bool vspa_ctl::stop(std::string &err) {
	std::lock_guard<std::mutex> lk(m_);
	if(st_ == OFF) {
		err = "receiver is off";
		return false;
	}
	want_up_ = false;
	want_down_ = true;                         // from "error" too: repeats a failed way back
	if(pid_ && pid_up_) kill(pid_, SIGTERM);   // the script undoes what it has done
	cv_.notify_all();
	return true;
}

void vspa_ctl::tick(bool ring_live) {
	std::lock_guard<std::mutex> lk(m_);
	if(st_ != RUNNING || want_down_) return;
	if(ring_live) live_ = clk::now();
	if(since_s(live_) > 3) fault_ = "the VSPA image stopped responding";   // head heartbeat: 45 ms
	else if(cfg_.run_limit_s > 0 && since_s(since_) > cfg_.run_limit_s) fault_.clear();
	else return;
	want_down_ = true;
	cv_.notify_all();
}

void vspa_ctl::shutdown() {
	{
		std::lock_guard<std::mutex> lk(m_);
		if(!quit_) {
			quit_ = true;
			want_up_ = false;
			if(pid_ && pid_up_) kill(pid_, SIGTERM);
			cv_.notify_all();
		}
	}
	if(th_.joinable()) th_.join();
}

bool vspa_ctl::run_script(const char *verb, std::string &error) {
	int p[2];
	if(pipe2(p, O_CLOEXEC) != 0) {
		error = strerror(errno);
		return false;
	}
	std::vector<std::string> ev;
	for(char **e = environ; *e; e++) {
		bool over = false;
		for(const auto &kv : cfg_.env) over = over || !strncmp(*e, (kv.first + "=").c_str(), kv.first.size() + 1);
		if(!over) ev.push_back(*e);
	}
	for(const auto &kv : cfg_.env) ev.push_back(kv.first + "=" + kv.second);
	std::vector<char *> envp;
	for(auto &s : ev) envp.push_back(&s[0]);
	envp.push_back(nullptr);
	char *argv[] = { &cfg_.script[0], const_cast<char *>(verb), nullptr };
	posix_spawn_file_actions_t fa;
	posix_spawn_file_actions_init(&fa);
	posix_spawn_file_actions_addopen(&fa, 0, "/dev/null", O_RDONLY, 0);
	posix_spawn_file_actions_adddup2(&fa, p[1], 1);
	posix_spawn_file_actions_adddup2(&fa, p[1], 2);
	// own process group: a Ctrl-C on the terminal must reach the daemon only, not the script's children
	posix_spawnattr_t at;
	posix_spawnattr_init(&at);
	sigset_t def;
	sigemptyset(&def);
	for(int s : { SIGPIPE, SIGINT, SIGTERM }) sigaddset(&def, s);
	posix_spawnattr_setsigdefault(&at, &def);
	posix_spawnattr_setpgroup(&at, 0);
	posix_spawnattr_setflags(&at, POSIX_SPAWN_SETSIGDEF | POSIX_SPAWN_SETPGROUP);
	pid_t pid = 0;
	int rc;
	{
		std::lock_guard<std::mutex> lk(m_);
		const bool up = !strcmp(verb, "up");
		if(up && (quit_ || want_down_)) rc = ECANCELED;   // stopped before it began
		else rc = posix_spawn(&pid, cfg_.script.c_str(), &fa, &at, argv, envp.data());
		if(rc == 0) {
			pid_ = pid;
			pid_up_ = up;
		}
	}
	posix_spawn_file_actions_destroy(&fa);
	posix_spawnattr_destroy(&at);
	close(p[1]);
	if(rc != 0) {
		close(p[0]);
		error = cfg_.script + ": " + strerror(rc);
		return false;
	}
	std::string line;
	char b[512];
	ssize_t n;
	while((n = read(p[0], b, sizeof b)) > 0 || (n < 0 && errno == EINTR)) {
		for(ssize_t i = 0; i < n; i++) {
			if(b[i] != '\n') {
				line += b[i];
				continue;
			}
			fprintf(stderr, "fpvrxd: vspa %s: %s\n", verb, line.c_str());
			if(!line.compare(0, 5, "STEP ")) {
				std::lock_guard<std::mutex> lk(m_);
				step_ = line.substr(5);
			} else if(!line.compare(0, 6, "ERROR ")) {
				if(!error.empty()) error += "; ";
				error += line.substr(6);
			}
			line.clear();
		}
	}
	close(p[0]);
	siginfo_t si;                               // wait without reaping: pid_ stays ours until it is cleared
	while(waitid(P_PID, (id_t)pid, &si, WEXITED | WNOWAIT) < 0 && errno == EINTR) {}
	int ws = 0;
	{
		std::lock_guard<std::mutex> lk(m_);
		pid_ = 0;
		while(waitpid(pid, &ws, 0) < 0 && errno == EINTR) {}
	}
	const bool ok = WIFEXITED(ws) && WEXITSTATUS(ws) == 0;
	if(!ok && error.empty()) error = std::string("fpv_vspa.sh ") + verb + " failed";
	return ok;
}

void vspa_ctl::loop() {
	std::unique_lock<std::mutex> lk(m_);
	for(;;) {
		cv_.wait(lk, [&] { return quit_ || want_up_ || want_down_; });
		if(quit_ || want_down_) {
			const bool last = quit_, had_error = st_ == ERROR_;
			want_down_ = false;
			if(!(last && st_ == OFF)) {
				set(STOPPING);
				lk.unlock();
				std::string e;
				const bool ok = run_script("down", e);
				lk.lock();
				if(!ok) error_ = e;
				else if(!fault_.empty()) error_ = fault_;
				else if(had_error) error_.clear();   // the user's stop acknowledges it
				fault_.clear();
				set(ok && error_.empty() ? OFF : ERROR_);
			}
			if(last) return;
			continue;
		}
		want_up_ = false;
		lk.unlock();
		std::string e;
		const bool ok = run_script("up", e);
		lk.lock();
		if(ok) set(RUNNING);
		else if(quit_ || want_down_) continue;   // aborted on request; `down` follows
		else {
			error_ = e;
			set(ERROR_);
		}
	}
}

std::string vspa_ctl::state() const {
	static const char *n[] = { "off", "starting", "running", "stopping", "error" };
	std::lock_guard<std::mutex> lk(m_);
	return n[st_];
}

std::string vspa_ctl::json() const {
	const std::string s = state();
	std::lock_guard<std::mutex> lk(m_);
	return "{\"state\":\"" + s + "\",\"step\":\"" + rfnm::jesc(step_) + "\",\"error\":\"" + rfnm::jesc(error_) +
	       "\",\"since_s\":" + std::to_string((long long)since_s(since_)) + ",\"run_limit_s\":" + std::to_string((long long)cfg_.run_limit_s) +
	       ",\"test_card\":" + (cfg_.test_card ? "true" : "false") + "}";
}

} // namespace fpvrx
