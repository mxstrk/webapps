// SPDX-License-Identifier: MPL-2.0
// FPV panel (fpvrxd). Analog FPV video receiver (PAL, FM, 2.4 GHz): live picture, lock badges
// (line / field / colour / polarity), receiver tiles (sync depth, burst, jitter, SNR, frames, fps,
// lines missed, drops, CPU, JPEG time), colour + PAL-D switches, and the TX block for the built-in
// test-card transmitter (arm/disarm behind the board policy, --tx 1 and a power cap).
// Data: GET /api/app/fpv/status (2 s parent poll) + /frame.jpg (own loop while the panel is shown);
// actions PUT /config, POST /tx/arm|disarm. No framework; liveBusy guard, a focused control is
// never overwritten. The picture loop stops by itself when the panel is hidden, the tab is in the
// background, or the parent stops calling render() (app stopped / other app shown).
"use strict";
(function() {

const BASE = "/api/app/fpv";
const FRAME_TIMEOUT_MS = 4000;
const MIN_FRAME_GAP_MS = 20;      // cap the poll at ~50/s; the daemon delivers at most 25
const IDLE_BACKOFF_MS = 500;      // no frame yet (204), error, or same frame again
const SAME_FRAME_MS = 15;         // same X-Frame-Seq again: ask again soon (frame period is 40 ms)
const HEARTBEAT_MS = 6000;        // render() not called for this long -> panel considered gone

// ring mode (fpvrxd --ring): why there are no records
const RING_TEXT = {
	no_ring: "waiting for the VSPA receiver — the image has not been started",
	stopped: "the VSPA receiver is stopped",
	bad_ring: "the VSPA image uses a record format this daemon does not know",
};

const ICON = '<svg viewBox="0 0 16 16" fill="none" stroke="currentColor" stroke-width="1.2">' +
	'<rect x="1.5" y="4" width="10" height="8" rx="1.2"/><path d="M11.5 7 l3 -2 v6 l-3 -2"/>' +
	'<path d="M3.5 2 l2 2 M8 2 l-2 2"/></svg>';

const S = {
	posting: false, err: "",
	loop: false, lastRender: 0, timer: 0, ctl: null,
	url: "", seq: -1, shown: [], dispFps: 0,
	aspect: (function() { try { return localStorage.getItem("fpv.aspect") || "4:3"; } catch(e) { return "4:3"; } })(),
	paused: false,
};

function injectStyle() {
	if(document.getElementById("fpv-style")) { return; }
	const st = document.createElement("style");
	st.id = "fpv-style";
	st.textContent = `
	.fpv-head { display:flex; align-items:center; gap:10px; flex-wrap:wrap; margin-bottom:10px; }
	.fpv-field { display:flex; flex-direction:column; gap:3px; }
	.fpv-field label { font-size:10px; text-transform:uppercase; letter-spacing:1px; color:#62798f; }
	.fpv-in { background:#16283f; color:#dae3ec; border:1px solid #2a4260; border-radius:5px; font:inherit;
		font-size:13px; padding:5px 8px; font-variant-numeric:tabular-nums; }
	.fpv-in:focus { border-color:#3f6f9e; outline:none; }
	.fpv-in.num { width:70px; }
	.fpv-btn { background:#12341f; color:#7fe0a6; border:1px solid #1d5a38; border-radius:5px; font:inherit;
		font-size:13px; padding:6px 14px; cursor:pointer; }
	.fpv-btn:hover:not(:disabled) { border-color:#2fbd6c; color:#a6f6c8; }
	.fpv-btn:disabled { opacity:0.4; cursor:default; }
	.fpv-btn.off { background:#0d1421; color:#7c8ba0; border-color:#223148; }
	.fpv-btn.off:hover:not(:disabled) { border-color:#3f6f9e; color:#dae3ec; }
	.fpv-btn.arm { background:#2a1113; color:#ef8ba1; border-color:#5c2a28; }
	.fpv-btn.arm:hover:not(:disabled) { border-color:#f43f5e; color:#ff9d94; }
	.fpv-btn.sm { font-size:11px; padding:3px 9px; }
	.fpv-badge { font-size:10px; letter-spacing:1px; text-transform:uppercase; padding:3px 9px; border-radius:5px;
		display:inline-flex; align-items:center; gap:6px; }
	.fpv-badge.ok { color:#10b981; background:#0d2a23; border:1px solid #1d5244; }
	.fpv-badge.warn { color:#e4b664; background:#201c0c; border:1px solid #4f421f; }
	.fpv-badge.err { color:#f66a85; background:#2a1113; border:1px solid #5c2a28; }
	.fpv-badge.idle { color:#8fbfe6; background:#0d1a2a; border:1px solid #234258; }
	.fpv-badge.off { color:#7c8ba0; background:#0d1421; border:1px solid #223148; }
	.fpv-row { display:flex; align-items:center; gap:10px; flex-wrap:wrap; margin:4px 0 10px; color:#9ab0c4; font-size:12px; }
	.fpv-main { display:flex; gap:12px; flex-wrap:wrap; align-items:flex-start; }
	.fpv-view { flex:1 1 480px; max-width:960px; }
	.fpv-screen { position:relative; width:100%; aspect-ratio:4 / 3; background:#05080d; border:1px solid #1c2c40;
		border-radius:6px; overflow:hidden; }
	.fpv-screen.wide { aspect-ratio:16 / 9; }
	.fpv-screen img { position:absolute; inset:0; width:100%; height:100%; object-fit:fill; display:block; }
	.fpv-screen .fpv-ov { position:absolute; inset:0; display:flex; align-items:center; justify-content:center;
		color:#62798f; font-size:13px; text-align:center; padding:20px; }
	.fpv-screen .fpv-osd { position:absolute; left:8px; bottom:6px; font-size:11px; color:#dae3ec; background:rgba(5,8,13,0.6);
		padding:2px 7px; border-radius:4px; font-variant-numeric:tabular-nums; }
	.fpv-screen .fpv-osd:empty { display:none; }
	.fpv-screen.stale img { opacity:0.45; }
	.fpv-vbar { display:flex; gap:8px; align-items:center; margin-top:6px; color:#62798f; font-size:11px; flex-wrap:wrap; }
	.fpv-vbar a { color:#8fbfe6; }
	.fpv-side { flex:0 1 330px; min-width:260px; }
	.fpv-tiles { display:flex; gap:8px; flex-wrap:wrap; margin-bottom:12px; }
	.fpv-tile { background:#101a2b; border:1px solid #1c2c40; border-radius:6px; padding:7px 11px; min-width:84px; }
	.fpv-tile label { display:block; font-size:9px; text-transform:uppercase; letter-spacing:1px; color:#62798f; }
	.fpv-tile b { font-size:16px; color:#dae3ec; font-variant-numeric:tabular-nums; font-weight:600; }
	.fpv-tile small { color:#62798f; font-size:10px; margin-left:3px; }
	.fpv-sec { font-size:10px; text-transform:uppercase; letter-spacing:1px; color:#62798f; margin:0 0 5px; }
	.fpv-tx { background:#101a2b; border:1px solid #2a4260; border-radius:6px; padding:10px 12px; margin-top:12px; }
	.fpv-tx.armed { border-color:#f43f5e; box-shadow:0 0 0 1px #5c2a28 inset; }
	.fpv-warn { color:#e4b664; font-size:11px; margin:6px 0 0; }
	.fpv-err { color:#f66a85; font-size:12px; margin:6px 0; display:flex; gap:10px; align-items:center; }
	.fpv-err button { background:none; border:1px solid #5c2a28; color:#ef8ba1; border-radius:4px; font:inherit; font-size:11px; cursor:pointer; padding:1px 7px; }
	.fpv-note { color:#62798f; font-size:11px; line-height:1.5; }
	`;
	document.head.appendChild(st);
}

function f1(x) { const v = Number(x); return x !== null && x !== undefined && isFinite(v) ? v.toFixed(1) : "—"; }
function f2(x) { const v = Number(x); return x !== null && x !== undefined && isFinite(v) ? v.toFixed(2) : "—"; }
function n0(x) { const v = Number(x); return x !== null && x !== undefined && isFinite(v) ? String(Math.round(v)) : "—"; }

function tile(A, label, value, unit) {
	const t = A.el("div", "fpv-tile");
	t.append(A.el("label", null, label));
	const b = A.el("b", null, value);
	t.append(b);
	if(unit) { t.append(A.el("small", null, unit)); }
	t._b = b;
	return t;
}

function showErr(p, msg) { S.err = msg; p.errTxt.textContent = msg; p.err.style.display = msg ? "flex" : "none"; }

function badge(el, cls, text) {
	const c = "fpv-badge " + cls;
	if(el.className !== c) { el.className = c; }
	if(el.textContent !== text) { el.textContent = text; }
}

function putConfig(p, body, what) {
	if(S.posting) { return; }
	S.posting = true;
	window.RFNM_APPS.fetchJSON(BASE + "/config", { method: "PUT", body: JSON.stringify(body) }, 8000)
		.then(() => showErr(p, ""))
		.catch(e => showErr(p, what + " rejected: " + e.message))
		.finally(() => { S.posting = false; });
}

// start/stop of the VSPA receiver (fpvrxd --vspa only); the daemon answers at once, /status shows the steps
function rxPower(p) {
	if(S.posting) { return; }
	const what = p.vspaOn ? "stop" : "start";
	S.posting = true;
	p.rxBtn.disabled = true;
	window.RFNM_APPS.fetchJSON(BASE + "/rx/" + what, { method: "POST" }, 8000)
		.then(() => showErr(p, ""))
		.catch(e => showErr(p, what + " refused: " + e.message))
		.finally(() => { S.posting = false; });
}

function setAspect(p, a) {
	S.aspect = a === "16:9" ? "16:9" : "4:3";
	try { localStorage.setItem("fpv.aspect", S.aspect); } catch(e) { /* private mode */ }
	p.screen.classList.toggle("wide", S.aspect === "16:9");
	p.aspBtn.textContent = S.aspect === "16:9" ? "16:9 (anamorphic)" : "4:3";
	p.aspBtn.title = "display only: a 16:9 camera sends an anamorphic 4:3 frame; this stretches it back";
}

// ---- picture loop ---------------------------------------------------------------------------
// fetch -> blob -> object URL on the <img>; the previous URL is revoked once the new one has
// decoded (or failed). The next fetch starts after the decode, so the browser never queues frames.

function panelVisible(id) {
	const ce = window.RFNM_APPS.ui[id];
	if(!ce || !ce.live || !ce.live.isConnected || ce.live.offsetParent === null) { return false; }
	if(document.visibilityState !== "visible") { return false; }
	return performance.now() - S.lastRender < HEARTBEAT_MS;
}

function stopLoop() {
	S.loop = false;
	if(S.timer) { clearTimeout(S.timer); S.timer = 0; }
	if(S.ctl) { S.ctl.abort(); S.ctl = null; }
}

function startLoop(id) {
	if(S.loop || S.paused) { return; }
	S.loop = true;
	frameStep(id);
}

function noteShown() {
	const now = performance.now();
	S.shown.push(now);
	while(S.shown.length && now - S.shown[0] > 2000) { S.shown.shift(); }
	S.dispFps = S.shown.length > 1 ? (S.shown.length - 1) * 1000 / (now - S.shown[0]) : 0;
}

function frameStep(id) {
	if(!S.loop) { return; }
	const ce = window.RFNM_APPS.ui[id];
	const p = ce && ce.panel;
	if(!p || S.paused || !panelVisible(id)) { stopLoop(); return; }
	const t0 = performance.now();
	const next = (gap) => {
		if(!S.loop) { return; }
		const wait = Math.max(gap, MIN_FRAME_GAP_MS - (performance.now() - t0));
		S.timer = setTimeout(() => { S.timer = 0; frameStep(id); }, wait);
	};
	const ctl = new AbortController();
	S.ctl = ctl;
	const to = setTimeout(() => ctl.abort(), FRAME_TIMEOUT_MS);
	fetch(BASE + "/frame.jpg", { cache: "no-store", signal: ctl.signal }).then(r => {
		if(r.status !== 200) { return { none: true }; }
		const h = r.headers.get("X-Frame-Seq");
		const seq = h === null ? -1 : Number(h);
		if(h !== null && seq === S.seq) { return { same: true }; }   // the daemon has no newer frame yet
		return r.blob().then(b => ({ b, seq }));
	}).then(res => {
		clearTimeout(to);
		if(S.ctl === ctl) { S.ctl = null; }
		if(!res.b) {
			const last = S.shown.length ? S.shown[S.shown.length - 1] : 0;
			p.screen.classList.toggle("stale", !!S.url && performance.now() - last > 2000);
			next(res.same ? SAME_FRAME_MS : IDLE_BACKOFF_MS);
			return;
		}
		const url = URL.createObjectURL(res.b);
		const old = S.url;
		S.url = url;
		S.seq = res.seq;
		p.img.onload = () => {
			if(old) { URL.revokeObjectURL(old); }
			p.img.style.display = "block";
			p.ov.style.display = "none";
			p.screen.classList.remove("stale");
			noteShown();
			p.osd.textContent = (S.seq >= 0 ? "#" + S.seq + " · " : "") + f1(S.dispFps) + " fps shown";
			next(0);
		};
		p.img.onerror = () => {
			if(old) { URL.revokeObjectURL(old); }
			next(IDLE_BACKOFF_MS);
		};
		p.img.src = url;
	}).catch(() => {
		clearTimeout(to);
		if(S.ctl === ctl) { S.ctl = null; }
		next(IDLE_BACKOFF_MS);
	});
}

document.addEventListener("visibilitychange", () => {
	if(document.visibilityState !== "visible") { stopLoop(); }
	// restarted by the next render() from the parent poll
});

// ---- panel ----------------------------------------------------------------------------------

function ensurePanel(id) {
	const A = window.RFNM_APPS, ce = A.ui[id];
	if(ce.panel) { return ce.panel; }
	injectStyle();
	stopLoop();
	if(S.url) { URL.revokeObjectURL(S.url); S.url = ""; }
	S.seq = -1; S.shown = []; S.dispFps = 0;
	ce.live.textContent = "";
	const p = {};

	// ---- head: badges + switches ----
	const head = A.el("div", "fpv-head");
	p.stateBadge = A.el("span", "fpv-badge idle", "idle");
	p.lineBadge = A.el("span", "fpv-badge off", "line —");
	p.fieldBadge = A.el("span", "fpv-badge off", "field —");
	p.colBadge = A.el("span", "fpv-badge off", "colour —");
	p.polBadge = A.el("span", "fpv-badge off", "polarity —");
	p.colBtn = A.el("button", "fpv-btn sm", "colour on");
	p.paldBtn = A.el("button", "fpv-btn sm", "PAL-D on");
	p.colBtn.title = "decode the PAL colour subcarrier (off = luma only)";
	p.paldBtn.title = "PAL delay line: average U/V with the previous line of the field (cancels phase errors, halves vertical chroma resolution)";
	p.colOn = true; p.paldOn = true;
	p.colBtn.onclick = () => putConfig(p, { colour: !p.colOn }, "colour");
	p.paldBtn.onclick = () => putConfig(p, { pal_d: !p.paldOn }, "PAL-D");
	p.tune = A.el("span", "fpv-note", "");
	p.rxBtn = A.el("button", "fpv-btn", "start");
	p.rxBtn.style.display = "none";
	p.rxBtn.onclick = () => rxPower(p);
	head.append(p.rxBtn, p.stateBadge, p.lineBadge, p.fieldBadge, p.colBadge, p.polBadge, p.colBtn, p.paldBtn, p.tune);

	const err = A.el("div", "fpv-err");
	const errTxt = A.el("span");
	const dismiss = A.el("button", null, "dismiss");
	dismiss.onclick = () => showErr(p, "");
	err.append(errTxt, dismiss);
	err.style.display = "none";
	p.err = err; p.errTxt = errTxt;

	// ---- picture ----
	const main = A.el("div", "fpv-main");
	const view = A.el("div", "fpv-view");
	p.screen = A.el("div", "fpv-screen");
	p.img = document.createElement("img");
	p.img.alt = "received FPV frame";
	p.img.style.display = "none";
	p.ov = A.el("div", "fpv-ov", "waiting for the first frame — the picture appears once the receiver has field lock");
	p.osd = A.el("div", "fpv-osd", "");
	p.screen.append(p.img, p.ov, p.osd);
	const vbar = A.el("div", "fpv-vbar");
	p.aspBtn = A.el("button", "fpv-btn off sm", "4:3");
	p.aspBtn.onclick = () => setAspect(p, S.aspect === "4:3" ? "16:9" : "4:3");
	p.pauseBtn = A.el("button", "fpv-btn off sm", S.paused ? "resume" : "pause");
	p.pauseBtn.onclick = () => {
		S.paused = !S.paused;
		p.pauseBtn.textContent = S.paused ? "resume" : "pause";
		if(S.paused) { stopLoop(); p.osd.textContent = "paused"; } else { startLoop(id); }
	};
	const snap = A.el("a", null, "open frame.jpg");
	snap.href = BASE + "/frame.jpg";
	snap.target = "_blank";
	snap.rel = "noopener";
	vbar.append(A.el("span", null, "aspect"), p.aspBtn, p.pauseBtn, snap);
	view.append(p.screen, vbar);

	// ---- tiles ----
	const side = A.el("div", "fpv-side");
	const tiles = A.el("div", "fpv-tiles");
	p.tDepth = tile(A, "sync depth", "—", "MHz");
	p.tBurst = tile(A, "burst", "—", "%");
	p.tJit = tile(A, "sync jitter", "—", "ns");
	p.tSnr = tile(A, "SNR", "—", "dB");
	p.tFrames = tile(A, "frames", "—", "");
	p.tFps = tile(A, "fps rx / shown", "—", "");
	p.tMiss = tile(A, "lines missed", "—", "");
	p.tDrop = tile(A, "drops", "—", "");
	p.tCpu = tile(A, "CPU (DSP)", "—", "%");
	p.tJpeg = tile(A, "JPEG", "—", "ms");
	tiles.append(p.tDepth, p.tBurst, p.tJit, p.tSnr, p.tFrames, p.tFps, p.tMiss, p.tDrop, p.tCpu, p.tJpeg);
	p.detail = A.el("div", "fpv-note", "");
	side.append(A.el("div", "fpv-sec", "receiver"), tiles, p.detail);
	main.append(view, side);

	// ---- TX block ----
	const tx = A.el("div", "fpv-tx");
	const txHead = A.el("div", "fpv-row");
	p.txBadge = A.el("span", "fpv-badge off", "tx off");
	p.txPolicy = A.el("span", null, "");
	txHead.append(A.el("b", null, "TX test card"), p.txBadge, p.txPolicy);
	const txRow = A.el("div", "fpv-row");
	const pwField = A.el("div", "fpv-field");
	pwField.append(A.el("label", null, "power dBm"));
	p.txPower = A.el("input", "fpv-in num");
	p.txPower.type = "number"; p.txPower.value = "-40"; p.txPower.step = "1";
	pwField.append(p.txPower);
	const antField = A.el("div", "fpv-field");
	antField.append(A.el("label", null, "antenna"));
	p.txAnt = A.el("input", "fpv-in num");
	p.txAnt.type = "text"; p.txAnt.value = "sma_a";
	antField.append(p.txAnt);
	const durField = A.el("div", "fpv-field");
	durField.append(A.el("label", null, "duration s"));
	p.txDur = A.el("input", "fpv-in num");
	p.txDur.type = "number"; p.txDur.value = "30"; p.txDur.min = "1";
	durField.append(p.txDur);
	p.armBtn = A.el("button", "fpv-btn arm", "ARM");
	p.disarmBtn = A.el("button", "fpv-btn", "disarm");
	txRow.append(pwField, antField, durField, p.armBtn, p.disarmBtn);
	p.txStats = A.el("div", "fpv-row", "");
	p.txWarn = A.el("div", "fpv-warn",
		"Arming transmits the PAL test card as a continuous FM video carrier (several MHz wide) on the tuned 2.4 GHz channel. " +
		"Only with the board's TX policy, --tx 1 and a power at or below the daemon cap (compiled hard cap 0 dBm); auto-disarm after the duration. " +
		"Cable or terminated port first; never with a receive-side LNA on that port.");
	tx.append(txHead, txRow, p.txStats, p.txWarn);

	p.armBtn.onclick = () => {
		if(S.posting) { return; }
		const body = { power_dbm: Number(p.txPower.value), antenna: p.txAnt.value || "sma_a",
			duration_s: Number(p.txDur.value) || 30 };
		// second confirmation: arming radiates. Repeat the exact parameters back to the operator.
		if(!window.confirm("ARM the FPV test-card transmitter?\n\n" +
			"power " + body.power_dbm + " dBm on " + body.antenna + " for " + body.duration_s + " s" +
			(p.fcMHz ? " at " + p.fcMHz + " MHz" : "") + ".\n" +
			"Continuous FM video carrier. Make sure no receive-side LNA is on that port.")) { return; }
		S.posting = true;
		A.fetchJSON(BASE + "/tx/arm", { method: "POST", body: JSON.stringify(body) }, 10000)
			.then(() => showErr(p, ""))
			.catch(e => showErr(p, "arm refused: " + e.message))
			.finally(() => { S.posting = false; });
	};
	p.disarmBtn.onclick = () => {
		A.fetchJSON(BASE + "/tx/disarm", { method: "POST" }, 10000)
			.catch(e => showErr(p, "disarm failed: " + e.message));
	};
	p.tx = tx;

	ce.live.append(head, err, main, tx);
	ce.panel = p;
	setAspect(p, S.aspect);
	return p;
}

function render(id) {
	const A = window.RFNM_APPS;
	S.lastRender = performance.now();
	const p = ensurePanel(id);
	if(!S.paused && panelVisible(id)) { startLoop(id); }
	if(A.liveBusy[id]) { return; }
	A.liveBusy[id] = true;
	A.fetchJSON(BASE + "/status", undefined, 6000).then(d => {
		const rx = d.rx || {}, cfg = d.config || {};

		// state + lock badges
		const st = d.state || "idle";
		badge(p.stateBadge, st === "receiving" ? "ok" : st === "tx_armed" ? "err" : st === "waiting" ? "warn" : "idle",
			st + (d.source && d.source !== "rfnm" && d.source !== "none" ? " · " + d.source : ""));
		p.stateBadge.title = d.source_desc || "";
		badge(p.lineBadge, rx.line_lock ? "ok" : rx.lines ? "warn" : "off", rx.line_lock ? "line lock" : "no line lock");
		badge(p.fieldBadge, rx.field_lock ? "ok" : rx.line_lock ? "warn" : "off", rx.field_lock ? "field lock" : "no field lock");
		const colWanted = cfg.colour !== false;
		badge(p.colBadge, !colWanted ? "off" : rx.colour ? "ok" : rx.field_lock ? "warn" : "off",
			!colWanted ? "colour off" : rx.colour ? "colour" : "no burst");
		const pol = Number(rx.polarity) || 0;
		const forced = Number(cfg.polarity) || 0;
		badge(p.polBadge, pol ? "ok" : "off",
			"polarity " + (pol > 0 ? "+" : pol < 0 ? "− (inverted)" : "?") + (forced ? " forced" : pol ? " auto" : ""));

		// switches (reflect the daemon's config, not the click)
		p.colOn = colWanted;
		p.paldOn = cfg.pal_d !== false;
		p.colBtn.textContent = p.colOn ? "colour on" : "colour off";
		p.colBtn.className = "fpv-btn sm" + (p.colOn ? "" : " off");
		p.paldBtn.textContent = p.paldOn ? "PAL-D on" : "PAL-D off";
		p.paldBtn.className = "fpv-btn sm" + (p.paldOn ? "" : " off");
		p.paldBtn.disabled = !p.colOn;
		p.fcMHz = d.fc_hz ? (d.fc_hz / 1e6).toFixed(1) : "";
		p.tune.textContent = (p.fcMHz ? p.fcMHz + " MHz" : "") + (d.fs_hz ? " · " + f2(d.fs_hz / 1e6) + " MS/s" : "");

		// VSPA receiver on/off
		const v = d.vspa;
		p.rxBtn.style.display = v ? "" : "none";
		p.tx.style.display = v ? "none" : "";   // the librfnm test-card TX does not exist in this mode
		if(v && v.test_card) {
			p.tune.textContent += v.state === "running" ? " · TEST CARD ON AIR (stops after " + v.run_limit_s + " s)" : " · test card enabled";
		}
		if(v) {
			p.vspaOn = v.state === "running" || v.state === "starting";
			p.rxBtn.textContent = v.state === "running" ? "stop" : v.state === "starting" ? "cancel" : v.state === "stopping" ? "stopping…" : "start";
			p.rxBtn.className = "fpv-btn" + (p.vspaOn ? " off" : "");
			p.rxBtn.disabled = v.state === "stopping" || S.posting;
			p.rxBtn.title = "loads the receiver onto the LA9310 VSPA (about 15 s); stop puts the stock image back";
			if(v.state !== "running") {
				badge(p.stateBadge, v.state === "error" ? "err" : v.state === "off" ? "off" : "warn", v.state);
			}
			if(v.error && !S.err) { p.errTxt.textContent = v.error; p.err.style.display = "flex"; }
			else if(!v.error && !S.err && !d.last_error) { p.err.style.display = "none"; }
		}

		if(!S.url) {
			p.ov.textContent = v && v.state === "starting" ? "starting: " + (v.step || "…")
				: v && v.state === "stopping" ? "stopping: " + (v.step || "…")
				: v && v.state === "error" ? "receiver failed: " + v.error
				: v && v.state === "off" ? "receiver is off — press start"
				: st === "tx_armed" ? "receiver stopped while the transmitter is armed"
				: st === "idle" ? "receiver idle"
				: st === "waiting" ? RING_TEXT[(d.ring || {}).state] || "waiting for the VSPA receiver"
				: !rx.line_lock ? "no line lock — no PAL FM signal at " + (p.fcMHz || "the tuned") + " MHz?"
				: !rx.field_lock ? "line lock, waiting for field sync" : "field lock, waiting for the first frame";
		}

		// tiles
		p.tDepth._b.textContent = f2(rx.depth_mhz);
		p.tDepth.title = "discriminator: sync tip " + f2(rx.sync_mhz) + " MHz, blanking " + f2(rx.blank_mhz) + " MHz";
		p.tBurst._b.textContent = rx.burst_rel === undefined || rx.burst_rel === null ? "—" : n0(rx.burst_rel * 100);
		p.tBurst.title = "colour burst amplitude relative to nominal";
		p.tJit._b.textContent = f1(rx.edge_jitter_ns);
		p.tJit.title = "rms phase error of the line-sync hits; line period " + f2(rx.line_us) + " µs (nominal 64.00)";
		p.tSnr._b.textContent = f1(rx.snr_db);
		p.tSnr.title = "sync-tip flatness against the sync depth";
		p.tFrames._b.textContent = n0(rx.frames);
		p.tFps._b.textContent = f1(rx.fps) + " / " + f1(S.loop ? S.dispFps : 0);
		p.tFps.title = "decoded by the daemon / displayed in this browser";
		p.tMiss._b.textContent = n0(rx.lines_missed);
		p.tMiss.title = "lines " + n0(rx.lines) + " · hit " + n0(rx.lines_hit) + " · relocks " + n0(rx.relocks);
		p.tDrop._b.textContent = n0(rx.drops);
		const ring = d.ring;
		p.tDrop.title = ring ? "lapped " + n0(ring.lapped) + " (host too slow) · dropped by the VSPA image " + n0(ring.image_lost) +
			" · VSPA RX overruns " + n0(ring.rx_ovr) : "source drops " + n0(rx.source_drops) + " + queue drops " + n0(rx.queue_drops) + " · queue depth " + n0(rx.queue_depth);
		p.tCpu._b.textContent = rx.cpu_busy === undefined || rx.cpu_busy === null ? "—" : f1(rx.cpu_busy * 100);
		p.tCpu.title = "DSP thread busy fraction of wall time · realtime factor " + f2(rx.realtime_factor) + "×";
		p.tJpeg._b.textContent = f1(rx.jpeg_ms);
		p.tJpeg.title = (rx.jpeg_backend || "?") + " encoder · q " + n0(rx.jpeg_quality) + " · " +
			(rx.jpeg_bytes ? (rx.jpeg_bytes / 1024).toFixed(1) + " KiB" : "—");
		p.detail.textContent = "vsyncs " + n0(rx.vsyncs) + " · field resyncs " + n0(rx.field_resyncs) +
			" · relocks " + n0(rx.relocks) + " · line " + f2(rx.line_us) + " µs · realtime " + f2(rx.realtime_factor) + "×" +
			(d.source_desc ? " · " + d.source_desc : "") +
			(ring && ring.format ? " · VSPA line budget max " + n0(ring.line_budget * 100) + " % · RX overruns " + n0(ring.rx_ovr) : "");

		if(d.last_error && !S.err) { p.errTxt.textContent = d.last_error; p.err.style.display = "flex"; }

		// tx block
		const t = d.tx || {};
		const canArm = t.policy && t.policy !== "none" && t.enabled;
		p.tx.className = "fpv-tx" + (t.armed ? " armed" : "");
		badge(p.txBadge, t.armed ? "err" : canArm ? "warn" : "off",
			t.armed ? "ARMED · " + f1(t.armed_remaining_s) + " s left" : canArm ? "ready (disarmed)" : "off");
		p.txPolicy.textContent = "board " + (t.board || d.board || "?") + " · policy " + (t.policy || "none") + " · --tx " + (t.enabled ? "1" : "0") +
			" · cap " + n0(t.power_cap_dbm) + " dBm" + (t.hard_cap_dbm !== undefined ? " (hard " + n0(t.hard_cap_dbm) + ")" : "") +
			(Array.isArray(t.power_range) ? " · range " + t.power_range[0] + ".." + t.power_range[1] : "");
		p.armBtn.disabled = !canArm || t.armed || S.posting;
		p.armBtn.title = !canArm ? "disabled: board policy none or daemon started without --tx 1" : "";
		p.disarmBtn.disabled = !t.armed;
		if(document.activeElement !== p.txPower && t.power_cap_dbm !== undefined && Number(p.txPower.value) > Number(t.power_cap_dbm)) {
			p.txPower.value = String(t.power_cap_dbm);
		}
		p.txStats.textContent = t.armed
			? "LO " + f1((t.freq_lo_hz || 0) / 1e6) + " MHz · " + (t.antenna || "—") + " · " + n0(t.power_dbm_applied) + " dBm applied"
			: "";
		if(t.last_error && !S.err) { p.errTxt.textContent = "tx: " + t.last_error; p.err.style.display = "flex"; }
	}).catch(() => {
		badge(p.stateBadge, "off", "no daemon");
	}).finally(() => { A.liveBusy[id] = false; });
}

(window.__RFNM_APP_MODULES = window.__RFNM_APP_MODULES || []).push({
	id: "fpv", title: "FPV video", icon: ICON,
	desc: "Analog FPV video receiver (PAL, FM) at 2.4 GHz: live picture, line/field/colour lock, sync and SNR figures. TX of the built-in test card only when armed via the API and the board allows it.",
	live: render,
});

})();
