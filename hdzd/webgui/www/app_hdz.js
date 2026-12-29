// SPDX-License-Identifier: MPL-2.0
// HDZ-B panel (hdzd.py). Digital FPV link HDZ-B on the LA9310 VSPA: live picture, frame lock, counters, start/stop.
// Data: GET /api/app/hdz/status (parent poll) + /frame.jpg (own loop while the panel is shown).
"use strict";
(function() {

const BASE = "/api/app/hdz";
const ICON = '<svg viewBox="0 0 16 16" fill="none" stroke="currentColor" stroke-width="1.2">' +
	'<rect x="1.5" y="3.5" width="13" height="9" rx="1.2"/><path d="M4 6v4M7 6v4M4 8h3M9.5 6h3l-3 4h3"/></svg>';
const S = { posting: false, err: "", loop: false, last: 0, timer: 0, url: "", seq: "", shown: [] };

function style() {
	if(document.getElementById("hdz-style")) { return; }
	const st = document.createElement("style");
	st.id = "hdz-style";
	st.textContent = `
	.hdz-row { display:flex; align-items:center; gap:10px; flex-wrap:wrap; margin-bottom:10px; }
	.hdz-btn { background:#12341f; color:#7fe0a6; border:1px solid #1d5a38; border-radius:5px; font:inherit; font-size:13px; padding:6px 14px; cursor:pointer; }
	.hdz-btn:disabled { opacity:0.4; cursor:default; }
	.hdz-btn.off { background:#0d1421; color:#7c8ba0; border-color:#223148; }
	.hdz-badge { font-size:10px; letter-spacing:1px; text-transform:uppercase; padding:3px 9px; border-radius:5px; }
	.hdz-badge.ok { color:#10b981; background:#0d2a23; border:1px solid #1d5244; }
	.hdz-badge.warn { color:#e4b664; background:#201c0c; border:1px solid #4f421f; }
	.hdz-badge.err { color:#f66a85; background:#2a1113; border:1px solid #5c2a28; }
	.hdz-badge.off { color:#7c8ba0; background:#0d1421; border:1px solid #223148; }
	.hdz-note { color:#7c8ba0; font-size:12px; line-height:1.5; }
	.hdz-err { color:#f66a85; font-size:12px; margin:6px 0; }
	.hdz-main { display:flex; gap:12px; flex-wrap:wrap; align-items:flex-start; }
	.hdz-screen { position:relative; flex:1 1 480px; max-width:960px; aspect-ratio:4 / 3; background:#05080d; border:1px solid #1c2c40; border-radius:6px; overflow:hidden; }
	.hdz-screen img { position:absolute; inset:0; width:100%; height:100%; object-fit:contain; }
	.hdz-screen.stale img { opacity:0.35; }
	.hdz-ov { position:absolute; inset:0; display:flex; align-items:center; justify-content:center; text-align:center; padding:20px; color:#9ab0c4; font-size:13px; }
	.hdz-side { flex:0 1 330px; min-width:260px; }
	.hdz-tiles { display:flex; gap:8px; flex-wrap:wrap; margin-bottom:12px; }
	.hdz-tile { background:#101a2b; border:1px solid #1c2c40; border-radius:6px; padding:7px 11px; min-width:96px; }
	.hdz-tile label { display:block; font-size:11px; color:#7c8ba0; }
	.hdz-tile b { font-size:16px; color:#dae3ec; font-variant-numeric:tabular-nums; font-weight:600; }`;
	document.head.appendChild(st);
}

function badge(el, cls, text) { el.className = "hdz-badge " + cls; el.textContent = text; }

function visible(id) {
	const ce = window.RFNM_APPS.ui[id];
	return !!(ce && ce.live && ce.live.isConnected && ce.live.offsetParent !== null) &&
		document.visibilityState === "visible" && performance.now() - S.last < 6000;
}

function step(id) {
	const p = (window.RFNM_APPS.ui[id] || {}).panel;
	if(!p || !visible(id)) { S.loop = false; return; }
	const next = ms => { S.timer = setTimeout(() => step(id), ms); };
	const ctl = new AbortController(), to = setTimeout(() => ctl.abort(), 4000);
	fetch(BASE + "/frame.jpg", { cache: "no-store", signal: ctl.signal }).then(r => {
		const seq = r.headers.get("X-Frame-Seq") || "";
		return r.status !== 200 || seq === S.seq ? null : r.blob().then(b => ({ b, seq }));
	}).then(f => {
		const now = performance.now();
		if(f) {
			const old = S.url;
			S.url = URL.createObjectURL(f.b); S.seq = f.seq; S.shown.push(now);
			p.img.onload = p.img.onerror = () => { if(old) { URL.revokeObjectURL(old); } };
			p.img.src = S.url; p.img.style.display = "";
		}
		while(S.shown.length && now - S.shown[0] > 3000) { S.shown.shift(); }
		p.screen.classList.toggle("stale", !S.shown.length);
		next(f ? 60 : 100);
	}).catch(() => next(500)).finally(() => clearTimeout(to));
}

function ensure(id) {
	const A = window.RFNM_APPS, ce = A.ui[id];
	if(ce.panel) { return ce.panel; }
	style();
	clearTimeout(S.timer); S.loop = false; S.seq = ""; S.shown = [];
	ce.live.textContent = "";
	const p = {}, head = A.el("div", "hdz-row"), main = A.el("div", "hdz-main"), side = A.el("div", "hdz-side"), tiles = A.el("div", "hdz-tiles");
	p.btn = A.el("button", "hdz-btn", "start");
	p.btn.onclick = () => {
		if(S.posting) { return; }
		S.posting = true; p.btn.disabled = true;
		A.fetchJSON(BASE + "/rx/" + (p.on ? "stop" : "start"), { method: "POST" }, 8000)
			.then(() => { S.err = ""; }).catch(e => { S.err = e.message; }).finally(() => { S.posting = false; });
	};
	p.state = A.el("span", "hdz-badge off", "—");
	p.lock = A.el("span", "hdz-badge off", "no lock");
	p.info = A.el("span", "hdz-note", "");
	head.append(p.btn, p.state, p.lock, p.info);
	p.err = A.el("div", "hdz-err", "");
	p.screen = A.el("div", "hdz-screen");
	p.img = document.createElement("img"); p.img.alt = "received picture"; p.img.style.display = "none";
	p.ov = A.el("div", "hdz-ov", "");
	p.screen.append(p.img, p.ov);
	p.t = {};
	for(const [k, name] of [["fps", "good frames/s"], ["shown", "pictures/s shown"], ["ok", "frames good"], ["bad", "frames bad"], ["re", "re-acquired"], ["lapped", "records missed"], ["cpu", "CPU core"]]) {
		const t = A.el("div", "hdz-tile"); p.t[k] = A.el("b", null, "—");
		t.append(A.el("label", null, name), p.t[k]); tiles.append(t);
	}
	side.append(tiles, A.el("div", "hdz-note", "Test picture from the board's own transmitter (card 0, about -4 dBm), received over the air on card 1 (antennas on SMA A). " +
		"The receiver handles 60 frames/s; about 5 per second are shown. If the lock is lost, it re-acquires by itself, which takes a few seconds."));
	main.append(p.screen, side);
	ce.live.append(head, p.err, main);
	ce.panel = p;
	return p;
}

function render(id) {
	const A = window.RFNM_APPS, p = ensure(id);
	S.last = performance.now();
	if(!S.loop && visible(id)) { S.loop = true; step(id); }
	if(A.liveBusy[id]) { return; }
	A.liveBusy[id] = true;
	A.fetchJSON(BASE + "/status", undefined, 6000).then(d => {
		const r = d.rx || {}, run = d.state === "running";
		p.on = run || d.state === "starting";
		badge(p.state, run ? "ok" : d.state === "error" ? "err" : d.state === "off" ? "off" : "warn", run ? "receiving" : d.state);
		badge(p.lock, run && r.lock ? "ok" : run ? "warn" : "off", run && r.lock ? "frame lock" : run ? "re-acquiring" : "no lock");
		p.btn.textContent = run ? "stop" : d.state === "starting" ? "cancel" : d.state === "stopping" ? "stopping…" : "start";
		p.btn.className = "hdz-btn" + (p.on ? " off" : "");
		p.btn.disabled = S.posting || d.state === "stopping";
		p.info.textContent = (d.fc_hz / 1e6).toFixed(0) + " MHz" + (run ? " · transmitting, stops in " + Math.round(d.remaining_s) + " s" : "");
		p.err.textContent = S.err || d.last_error || "";
		p.ov.textContent = run && S.url && S.shown.length ? "" : run ? "waiting for a picture" : d.state === "off" ? "receiver is off, press start"
			: d.state === "error" ? "receiver failed" : d.state + (d.step ? ": " + d.step : "");
		const n = x => x === undefined ? "—" : String(x);
		p.t.fps.textContent = n(r.fps); p.t.ok.textContent = n(r.frames_ok); p.t.bad.textContent = n(r.frames_bad);
		p.t.re.textContent = n(r.reacquired); p.t.lapped.textContent = n(r.lapped);
		p.t.cpu.textContent = r.cpu === undefined ? "—" : Math.round(r.cpu * 100) + " %";
		p.t.shown.textContent = run ? (S.shown.length / 3).toFixed(1) : "—";
	}).catch(() => badge(p.state, "off", "no daemon")).finally(() => { A.liveBusy[id] = false; });
}

(window.__RFNM_APP_MODULES = window.__RFNM_APP_MODULES || []).push({
	id: "hdz", title: "HDZ-B video", icon: ICON,
	desc: "Digital FPV link (own HDZ-B waveform) on the LA9310 VSPA: live picture, frame lock and counters. Transmits its own test picture from card 0 while it runs.",
	live: render,
});

})();
