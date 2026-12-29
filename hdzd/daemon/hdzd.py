#!/usr/bin/env python3
# SPDX-License-Identifier: MPL-2.0
"""hdzd: appd app around vspa/hdz_run.sh: one receiver run at a time, JSON status and the latest picture over HTTP.

GET /status, GET /frame.jpg (X-Frame-Seq; 204 = none yet), POST /rx/start, POST /rx/stop. Listens on 127.0.0.1 only.
"""
import argparse, json, os, re, shutil, signal, subprocess, threading, time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
STAT = re.compile(r"\[ring .*?rec/s ([\d.]+) frames ok/s ([\d.]+) \| total frames (\d+) ok (\d+) bad (\d+) lock (\w+) \| "
                  r"lapped (\d+).*?rx_ovr (\d+) sym_lost (\d+) \| cpu ([\d.]+)")
STEPS = (("radio owner", "preparing"), ("registry", "clock plan"), ("rx0 after", "loading the VSPA image"),
         ("post-swap", "starting the transmitter"), ("tx0:", "acquiring the signal"))


class Rx:
    def __init__(self, a):
        self.a, self.lock = a, threading.RLock()
        self.p, self.state, self.step, self.error, self.dir, self.t_run, self.want = None, "off", "", "", None, 0.0, False
        self.th = None

    def start(self):
        with self.lock:
            if self.th and self.th.is_alive():
                return "receiver is %s" % self.state
            if os.environ.get("HDZ_TEST_CARD") != "on":
                self.state, self.error = "error", "test_card is off: there is no other HDZ-B transmitter to receive"
                return self.error
            if not tx_allowed(self.a.board_conf):
                self.state, self.error = "error", "the board TX policy does not allow transmitting (TX_ALLOWED in board.conf)"
                return self.error
            self.want, self.state, self.step, self.error = True, "starting", "preparing", ""
            self.th = threading.Thread(target=self.run)
            self.th.start()
            return ""

    def stop(self):
        with self.lock:
            self.want = False
            if self.p and self.p.poll() is None and self.state != "stopping":
                self.state, self.step = "stopping", "restoring the stock image"
                try:
                    os.killpg(self.p.pid, signal.SIGTERM)     # once: hdz_run.sh's trap parks, swaps back, TX off
                except ProcessLookupError:
                    pass

    def run(self):
        for attempt in (1, 2):                                # the clock-plan check can miss right after another app
            why, was_running = self.once()
            with self.lock:
                if not self.want or not why:
                    self.state, self.step = "off", ""
                    return
                if was_running or attempt == 2:
                    self.state, self.step, self.error = "error", "", why
                    return
                self.step = "retrying: " + why
            time.sleep(5)

    def once(self):
        tag = "app%d" % time.time()
        shutil.rmtree(self.a.out, ignore_errors=True)
        os.makedirs(self.a.out)
        env = dict(os.environ, HDZ_DIR=self.a.vspa, HDZ_OUT=self.a.out, LEASE="0", REACQ="1", JPEG_EVERY="0",
                   LATEST_EVERY="12", ANT="sma_a", GAIN="10", FC=str(int(float(os.environ.get("HDZ_FC", "2442e6")))),
                   HOSTACQ_OPT="--dc --lat 1500 --samples 1080000", HDZ_CLOCK=os.path.join(self.a.vspa, "hdz_clock"))
        with self.lock:
            if not self.want:
                return "", False
            self.dir = os.path.join(self.a.out, tag + ".live")
            self.p = subprocess.Popen(["/bin/sh", os.path.join(self.a.vspa, "hdz_run.sh"), str(self.a.seconds), tag,
                                       os.path.join(self.a.vspa, "loop_c.cs16"), "0"], env=env, stdin=subprocess.DEVNULL,
                                      stdout=subprocess.PIPE, stderr=subprocess.STDOUT, start_new_session=True)
        why = ""
        with open(os.path.join(self.a.out, "run.log"), "w") as log:
            for raw in self.p.stdout:
                line = raw.decode(errors="replace")
                log.write(line)
                log.flush()
                if "STOP:" in line:
                    why = line.split("STOP:", 1)[1].strip()[:200]
                with self.lock:
                    if self.state == "starting":
                        for k, s in STEPS:
                            if k in line:
                                self.step = s
        rc = self.p.wait()
        ran = self.t_run > 0
        self.t_run = 0.0
        return why or ("hdz_run.sh ended with code %d, see run.log" % rc if rc else ""), ran

    def status(self):
        d = {}
        try:
            with open(os.path.join(self.dir or "", "status.log"), "rb") as f:
                f.seek(max(0, os.fstat(f.fileno()).st_size - 600))
                m = list(STAT.finditer(f.read().decode(errors="replace")))
                age = time.time() - os.fstat(f.fileno()).st_mtime
            if m:
                g = m[-1]
                d = {"records_s": float(g[1]), "fps": float(g[2]), "frames": int(g[3]), "frames_ok": int(g[4]),
                     "frames_bad": int(g[5]), "lock": g[6] == "yes" and age < 3, "lapped": int(g[7]), "rx_ovr": int(g[8]),
                     "sym_lost": int(g[9]), "cpu": float(g[10]), "age_s": round(age, 1)}
            with open(os.path.join(self.dir, "reacq.log")) as f:
                d["reacquired"] = sum(l.startswith("REACQ") for l in f)
        except (OSError, TypeError):
            pass
        with self.lock:
            if d and self.state == "starting":
                self.state, self.step, self.t_run = "running", "", time.time()
            if self.state != "running":
                d = {}
            left = max(0, self.a.seconds - (time.time() - self.t_run)) if self.state == "running" else None
            return {"state": self.state, "step": self.step, "last_error": self.error, "rx": d,
                    "fc_hz": float(os.environ.get("HDZ_FC", "2442e6")), "run_limit_s": self.a.seconds,
                    "remaining_s": left, "test_card": os.environ.get("HDZ_TEST_CARD") == "on"}

    def frame(self):
        try:
            with open(os.path.join(self.dir or "", "latest.jpg"), "rb") as f:
                return f.read(), os.fstat(f.fileno()).st_mtime_ns // 1000000
        except OSError:
            return None, 0


def tx_allowed(path):
    try:
        with open(path) as f:
            return any(l.strip() == "TX_ALLOWED=1" for l in f)
    except OSError:
        return False


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--port", type=int, default=7697)
    ap.add_argument("--vspa", default=os.path.join(HERE, "vspa"))
    ap.add_argument("--out", default="/run/hdz-app")
    ap.add_argument("--seconds", type=int, default=300)
    ap.add_argument("--board-conf", default="/rfnm/board.conf")
    rx = Rx(ap.parse_args())

    class H(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def out(self, code, body=b"", ct="application/json", **h):
            self.send_response(code)
            for k, v in dict({"Content-Type": ct, "Content-Length": str(len(body)), "Cache-Control": "no-store"}, **h).items():
                self.send_header(k.replace("_", "-"), v)
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            p = self.path.split("?")[0]
            if p == "/status":
                self.out(200, json.dumps(rx.status()).encode())
            elif p == "/frame.jpg":
                j, seq = rx.frame()
                self.out(200, j, "image/jpeg", X_Frame_Seq=str(seq)) if j else self.out(204)
            else:
                self.out(404, b'{"error":"not found"}')

        def do_POST(self):
            self.rfile.read(int(self.headers.get("Content-Length") or 0))
            if self.path == "/rx/start":
                e = rx.start()
                self.out(409 if e else 200, json.dumps({"error": e} if e else {"ok": True}).encode())
            elif self.path == "/rx/stop":
                rx.stop()
                self.out(200, b'{"ok":true}')
            else:
                self.out(404, b'{"error":"not found"}')

        def log_message(self, *a):
            pass

    srv = ThreadingHTTPServer(("127.0.0.1", rx.a.port), H)
    done = threading.Event()
    for s in (signal.SIGTERM, signal.SIGINT):
        signal.signal(s, lambda *_: done.set())
    threading.Thread(target=srv.serve_forever, daemon=True).start()

    def tick():                                               # state changes also without a client
        while not done.wait(1):
            rx.status()
    threading.Thread(target=tick, daemon=True).start()
    print("hdzd: 127.0.0.1:%d, start: %s" % (rx.a.port, rx.start() or "ok"), flush=True)
    done.wait()
    rx.stop()
    if rx.th:
        rx.th.join(80)


if __name__ == "__main__":
    main()
