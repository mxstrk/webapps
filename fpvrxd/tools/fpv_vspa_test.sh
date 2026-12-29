#!/bin/bash
# SPDX-License-Identifier: MPL-2.0
# Desk test of vspa/board/tools/fpv_vspa.sh and of fpvrxd --vspa against a pretended board (tools/fake_board.sh).
# Every scenario must end with the board as it was found. Runs the scenarios in parallel, ~40 s.
#   make fpvrxd tools/ring_sim && tools/fpv_vspa_test.sh [RECORDS.bin for the daemon test]
cd "$(dirname "$0")/.." || exit 1
TOP=$PWD; W=$(mktemp -d); REC=${1:-}
SH=${SH:-$TOP/vspa/board/tools/fpv_vspa.sh}
new() {   # NAME: a fresh board
	export B=$W/$1 FPV_VSPA_TESTLIB=$TOP/tools/fake_board.sh
	mkdir -p $B/{sysfs,fpv,tx0,rx0,fw/rfnm/fpv,run,app}
	printf 'la9310shiva\nla9310rfnm\nrfnm_qec\n' > $B/mods
	echo stock > $B/img; echo fpv > $B/owner; echo 0 > $B/bad_swaps; echo off > $B/tx0/enable
	echo "vspa registry[1]: apm-stock abi 1 caps 03 rank 10 x (1 bytes, csum 1)" > $B/sysfs/vspa_registry
	echo "init_eps_q20=1 init_phi_q20=-2 init_tau_q20=3" > $B/qec.model
	printf 'BOARD=x\nTX_ALLOWED=1\n' > $B/board.conf
	touch $B/rfnm_qec.ko $B/dmesg $B/trace $B/app/fpv_vspa.ko $B/app/card; echo rx > $B/app/fpv-img-rx.eld; echo tx > $B/app/fpv-img.eld
	echo old > $B/fw/rfnm/fpv/fpv-img.eld       # somebody else's file: stays as it is
	cat > $B/app/fake_rxd <<-X
		#!/bin/bash
		echo "[1.0] stream: -> reclocking dcs frequency from 128000 kHz to \$([ -e $B/bad_dcs ] && echo 200000 || echo 184320) kHz" >> $B/dmesg
		echo "[1.0] stream: -> applied tx <0> dcs 0 upsampling 0; rx: <0 0 1 0> dcs 1 decimation 3" >> $B/dmesg
		(exec 9>&-; while kill -0 \$\$ 2>/dev/null; do sleep 0.1; done; echo "[1.0] RFNM: rx producer standing down, no live consumer" >> $B/dmesg) &
		trap '[ -e $B/never_back ] || { rm -f $B/wedged $B/running; echo stock > $B/img; echo "running_has_10 0 running_has_03 1" > $B/fpv/status; }; exit 0' TERM
		echo plan >> $B/trace
		for i in \$(seq 300); do sleep 0.1; done
	X
	chmod +x $B/app/fake_rxd
}
restored() {
	[ "$(cat $B/img)" = stock ] && [ "$(sort $B/mods | tr '\n' ' ')" = "la9310rfnm la9310shiva rfnm_qec " ] && [ "$(cat $B/tx0/enable)" = off ] && [ "$(cat $B/rx0/enable 2>/dev/null || echo off)" = off ] &&
		[ ! -e $B/run/fpv_vspa.state ] && [ ! -e $B/running ] && [ "$(grep -c '^insmod rfnm_qec' $B/trace)" = "$(grep -c '^rmmod rfnm_qec' $B/trace)" ]
}
ok() { if eval "$2"; then echo "  [PASS] $1"; else echo "  [FAIL] $1"; tail -20 $B/trace $B/out 2>/dev/null | sed 's/^/      /'; fi; }
up() { $SH up > $B/out 2>&1; }
down() { $SH down >> $B/out 2>&1; }

t_normal() { new normal; up; rc=$?
	ok "up: receiver running, qec out, only our own firmware file written" '[ $rc = 0 ] && [ -e $B/running ] && [ $(cat $B/rx0/enable) = on ] && ! grep -q qec $B/mods && cmp -s $B/fw/rfnm/fpv/fpv-run.eld $B/app/fpv-img-rx.eld && [ $(cat $B/fw/rfnm/fpv/fpv-img.eld) = old ] && ! grep -q "^tx on" $B/trace'
	down; ok "down: restored, qec with its model" 'restored && grep -q "init_tau_q20=3" $B/qec_args'
	n=$(wc -l < $B/trace); down; ok "second down does nothing" '[ $(wc -l < $B/trace) = $n ]'; }
t_badswap() { new badswap; echo 1 > $B/bad_swaps; up; rc=$?
	ok "damaged swap: swapped again without a new session" '[ $rc = 0 ] && [ $(cat $B/img) = fpv ] && [ $(grep -c ^plan $B/trace) = 1 ] && [ $(grep -c ^swap_in $B/trace) = 2 ]'; down; ok "damaged swap: restored" restored; }
t_wedge() { new wedge; echo 1 > $B/bad_swaps; touch $B/wedge_on_bad; up; rc=$?; rm -f $B/wedge_on_bad
	ok "wedged image: chip reset through a new session, then good" '[ $rc = 0 ] && [ $(cat $B/img) = fpv ] && [ $(grep -c ^plan $B/trace) = 2 ]'; down; ok "wedged image: restored" restored; }
t_runwedge() { new runwedge; up; touch $B/wedged; down; ok "image wedged while running: down resets and restores" restored; }
t_owner() { new owner; echo lora > $B/owner; up; rc=$?; ok "foreign lease: refused, nothing touched" '[ $rc = 1 ] && [ ! -s $B/trace ] && grep -q "belongs to .lora" $B/out'; }
t_hdz() { new hdz; echo hdz > $B/img; echo hdz_vspa >> $B/mods; up; rc=$?; down; ok "HDZ-B image running: up refused, down does nothing" '[ $rc = 1 ] && [ ! -s $B/trace ] && [ $(cat $B/img) = hdz ]'; }
t_foreign() { new foreign; echo "2 fpv-img abi 1 caps 10 rank 90 x 1 bytes csum 0bad" >> $B/sysfs/vspa_registry; up; rc=$?; ok "other caps-10 image registered: refused before the swap, restored" '[ $rc = 1 ] && ! grep -q swap_in $B/trace && restored'; }
t_dcs() { new dcs; touch $B/bad_dcs; up; rc=$?; ok "wrong clock: refused before the swap, restored" '[ $rc = 1 ] && ! grep -q swap_in $B/trace && restored && grep -q "not 184320" $B/out'; }
t_term() { new term; $SH up > $B/out 2>&1 & p=$!; sleep 1.5; kill $p; wait $p; rc=$?; ok "SIGTERM during the clock plan: restored" '[ $rc != 0 ] && restored'; }
t_kill9() { new kill9; $SH up > $B/out 2>&1 & p=$!; for i in $(seq 200); do grep -q ^swap_in $B/trace && break; sleep 0.05; done; kill -9 $p; wait $p 2>/dev/null; down; ok "kill -9 after the swap, then down: restored" restored; }
t_txbusy() { new txbusy; touch $B/ebusy; export FPV_TX_CARD=$B/app/card; up; rc=$?; sleep 1.2
	ok "TX test after a refused swap: transmitter stays on" '[ $rc = 0 ] && [ $(cat $B/tx0/enable) = on ]'; down; ok "TX test after a refused swap: restored" restored; }
t_tx() { new tx; export FPV_TX_CARD=$B/app/card; up; rc=$?
	ok "TX test: on after the swap, before start; power index 0" '[ $rc = 0 ] && [ "$(cat $B/tx0/power)" = 0 ] && [ "$(grep -E "^(swap_in|tx on|start)" $B/trace | cut -d" " -f1 | tr "\n" " ")" = "swap_in tx start " ] && cmp -s $B/fw/rfnm/fpv/fpv-run.eld $B/app/fpv-img.eld'
	down; ok "TX test: off and restored" restored
	new txno; echo TX_ALLOWED=embed > $B/board.conf; FPV_TX_CARD=$B/app/card up; rc=$?; ok "TX test: refused by board.conf" '[ $rc = 1 ] && [ ! -s $B/trace ]'; }
t_never() { new never; up; touch $B/wedged $B/never_back; down; rc=$?
	ok "stock image cannot be restored: error, qec stays out, state kept" '[ $rc = 1 ] && ! grep -q qec $B/mods && [ -e $B/run/fpv_vspa.state ] && grep -q "^ERROR" $B/out'
	rm $B/never_back; down; ok "repeated down succeeds" restored; }

st() { curl -s -m 2 --retry 5 --retry-connrefused --retry-delay 1 localhost:$PORT/status | python3 -c 'import json,sys; d=json.load(sys.stdin); print(d["vspa"]["state"], d["state"], d["vspa"]["error"])'; }
await() { for i in $(seq ${2:-150}); do st | grep -qE "$1" && return 0; sleep 0.1; done; echo "  timeout, want $1, is: $(st)"; return 1; }
post() { curl -s -m 2 -X POST localhost:$PORT$1; }
dstart() { export FAKE_SIM="$TOP/tools/ring_sim $REC $B/ring --seconds 60"; truncate -s 8M $B/ring
	$TOP/fpvrxd --ring 0 --ring-mem $B/ring --vspa --vspa-script $SH --port $PORT "$@" 2> $B/derr & D=$!; }
t_daemon() { [ -n "$REC" ] || { echo "  [SKIP] daemon (no record file given)"; return; }
	new daemon; PORT=17811; dstart; await "running receiving"; a=$?; sleep 1
	ok "daemon: autostart to a live picture" '[ $a = 0 ] && [ "$(curl -s -o /dev/null -w "%{http_code}" localhost:$PORT/frame.jpg)" = 200 ]'
	c=$(curl -s -o /dev/null -w "%{http_code}" -X POST localhost:$PORT/rx/start); post /rx/stop >/dev/null; await "^off waiting"; a=$?
	ok "daemon: start while running refused (409); stop restores" '[ $a = 0 ] && [ $c = 409 ] && restored'
	post /rx/start > /dev/null; await "running receiving"; kill $D; wait $D; rc=$?; ok "daemon: start again, SIGTERM restores, exit 0" '[ $rc = 0 ] && restored'; }
t_daemon2() { [ -n "$REC" ] || return
	new daemon2; PORT=17812; dstart; await "running receiving"; kill $(cat $B/simpid); await "^error"; a=$?
	ok "daemon: image stops responding -> taken down, error shown" '[ $a = 0 ] && restored && st | grep -q "stopped responding"'
	post /rx/start > /dev/null; sleep 1.5; post /rx/stop > /dev/null; await "^off"; a=$?; ok "daemon: stop during start restores" '[ $a = 0 ] && restored'; kill $D; wait $D; }
t_daemon3() { [ -n "$REC" ] || return
	new daemon3; PORT=17813; dstart --vspa-seconds 3; await "running receiving"; await "^off" 120; a=$?; ok "daemon: time limit stops the run" '[ $a = 0 ] && restored'
	post /rx/start > /dev/null; await "running receiving"; kill -9 $D; wait $D 2>/dev/null; down; ok "daemon killed with -9: down (ExecStopPost) restores" restored; }

for t in normal badswap wedge runwedge owner hdz foreign dcs term kill9 tx txbusy never daemon daemon2 daemon3; do ( t_$t ) > $W/$t.log 2>&1 & done
wait
cat $W/*.log
if grep -qE "FAIL|timeout" $W/*.log; then echo "FPV_VSPA TEST FAILED (kept: $W)"; exit 1; fi
rm -rf "$W"; echo "FPV_VSPA TEST OK"
