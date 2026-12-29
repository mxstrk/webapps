#!/bin/sh
# SPDX-License-Identifier: MPL-2.0
# fpv_vspa.sh up|down|status: bring the fpvrxd VSPA image up on the board and take it down again (root, on the board).
# fpvrxd --vspa runs it (src/vspa_ctl.cpp), and the systemd unit runs `down` once more after the daemon has gone
# (ExecStopPost), so a crash or a lost radio lease also ends on the stock image.
#
#   up      lease check -> rfnm_qec out -> helper in -> image registered -> RX-only clock plan (11.52 MS/s, DCS 184.32)
#           -> swap_in -> DMEM verify (again on a mismatch) -> RX LPF -> [TX test card] -> ring -> gates + start.
#           On any failure or SIGTERM it takes everything down again and exits 1.
#   down    park -> TX RF off -> swap_back -> rfnm_qec in -> helper out. Undoes only what $STATE says `up` did,
#           so it is a no-op when nothing is up (it never touches another project's image).
#
# Progress lines start with "STEP ", the reason of a failure with "ERROR ".
# The radio lease itself is appd's: `up` only checks the owner, nobody here changes it.
#
# env: FPV_FC (2437e6)  FPV_VSPA_GAIN (20)  FPV_VSPA_ANTENNA (embedded; card 1)  FPV_VSPA_RXLPF (40 MHz)
#      FPV_OWNER (fpv; "any" = no lease check)  FPV_TX_CARD (cs16 at 23.04 MS/s: bench test, the card is transmitted
#      from card 0 SMA_A at power index 0 = about -4 dBm; needs TX_ALLOWED=1 in board.conf)
set -u
HERE=$(cd "$(dirname "$0")" && pwd)
S=/sys/bus/pci/devices/0000:01:00.0/la9310sysfs
F=/sys/kernel/fpv_vspa
T=/sys/kernel/rfnm_primary/tx0
R=/sys/kernel/rfnm_secondary/rx0
FW=/lib/firmware
RUN=/run
QEC=/rfnm/kernel/rfnm_qec.ko
QMODEL=/rfnm/calib/rfnm_qec.model
BOARDCONF=/rfnm/board.conf
FPVRXD=${FPVRXD:-$HERE/../fpvrxd}
IMG="python3 $HERE/fpv_img.py"
w() { echo "$1" > "$2"; }                 # every sysfs write
klog() { dmesg | sed -n "/$MARK/,\$p"; }   # kernel log since this step's marker
mark() { MARK="FPV-VSPA-$$-$1"; echo "$MARK" > /dev/kmsg; }
# desk test (tools/fpv_vspa_test.sh): replaces paths and the functions above
[ -n "${FPV_VSPA_TESTLIB:-}" ] && . "$FPV_VSPA_TESTLIB"

STATE=$RUN/fpv_vspa.state
SLOT=rfnm/fpv/fpv-run.eld
E=$FW/$SLOT
step() { echo "STEP $*"; }
die() { echo "ERROR $*"; exit 1; }
did() { echo "$1" >> $STATE; }
has() { grep -qx "$1" $STATE 2>/dev/null; }
mod() { lsmod | grep -q "^$1 "; }
status_has() { grep -q "$1" $F/status 2>/dev/null; }
wait_log() {   # PATTERN TENTHS: wait for a kernel line since the marker
  i=0
  while [ $i -lt "$2" ]; do klog | grep -q "$1" && return 0; sleep 0.1; i=$((i + 1)); done
  return 1
}

# RX-only librfnm session: sets the clock plan and card 1's RX RF. It is ended with SIGTERM, so that its teardown sends the
# all-off stream word and the core is idle for the swap. After a kill -9 the word stays applied and about every second
# swap loads over a live core (seen on a board: 4 of 4 clean this way, 2 of 4 before). The
# teardown also switches card 1's RX off; `up` switches it on again after the swap. Any stock apply also resets a chip
# with a wedged image, so this is the recovery, too.
PLAN=""
plan() {
  mark plan
  env -u FPV_FS -u FPV_FC -u FPV_GAIN -u FPV_AGC -u FPV_ANTENNA "$FPVRXD" --fs 11.52e6 --fc $FC --gain $GAIN --agc 0 \
    --antenna $ANT --rx-channel 1 --port 7699 > /dev/null 2> $RUN/fpv_vspa.plan.err < /dev/null &
  PLAN=$!
  ok=0
  wait_log "stream: -> applied tx <0> .*rx: <0 0 1 0> dcs 1 " 150 && ok=1
  sleep 2
  kill $PLAN 2>/dev/null
  i=0; while kill -0 $PLAN 2>/dev/null && [ $i -lt 80 ]; do sleep 0.1; i=$((i + 1)); done
  kill -9 $PLAN 2>/dev/null
  wait $PLAN 2>/dev/null
  PLAN=""
  [ $ok = 1 ] || { echo "ERROR clock plan: no RX-only stream on card 1 ($(tail -1 $RUN/fpv_vspa.plan.err 2>/dev/null))"; return 1; }
  # no reclock in this session: the DCS was already right, the last one ever logged must say so
  dcs=$(dmesg | grep "reclocking dcs" | tail -1 | sed 's/.* to \([0-9]*\) kHz.*/\1/')
  [ "$dcs" = 184320 ] || { echo "ERROR clock plan: DCS is ${dcs:-unknown} kHz, not 184320"; return 1; }
  wait_log "rx producer standing down" 100 || { echo "ERROR clock plan: no 'rx producer standing down' after the session"; return 1; }
  sleep 1
}

swap_back() {   # park first: a running core cannot be swapped back
  for t in 1 2 3; do
    status_has "running_has_10 1" || return 0
    $IMG park $E 2>/dev/null | grep -q "^PARKED" || $IMG park $E --force 2>/dev/null | grep -q "^PARKED" || echo "park: try $t not confirmed"
    w 1 $F/swap_back 2>/dev/null && return 0
    sleep 2
  done
  return 1
}

down() {
  [ -f $STATE ] || return 0
  rc=0
  if has tx; then step "transmitter off"; w off $T/enable; w 1 $T/apply; fi
  if has rx; then w off $R/enable; w 1 $R/apply; fi
  if has swap && [ -e $F/status ]; then
    step "stock image back"
    if ! swap_back; then
      step "image does not park: reset through a stock session"
      plan
      status_has "running_has_10 0" || rc=1
    fi
  fi
  if [ $rc != 0 ]; then
    # rfnm_qec must not run against the foreign image, and $STATE stays so that `down` can be repeated
    echo "ERROR the stock image could not be restored (helper: $(cat $F/status)); run down again or reboot"
    return 1
  fi
  if has qec && ! mod rfnm_qec; then
    step "IQ correction back"
    m=$(grep -Ex 'init_eps_q20=-?[0-9]+ init_phi_q20=-?[0-9]+ init_tau_q20=-?[0-9]+' $QMODEL 2>/dev/null)
    insmod $QEC $m || { [ -n "$m" ] && insmod $QEC; } || { echo "ERROR insmod $QEC failed"; rc=1; }
  fi
  if has helper && mod fpv_vspa; then rmmod fpv_vspa || { echo "ERROR rmmod fpv_vspa failed"; rc=1; }; fi
  [ $rc = 0 ] && rm -f $STATE
  return $rc
}

up_exit() {
  trap : INT TERM      # not '': ignored signals are inherited, the plan session must still take SIGTERM
  [ -n "$PLAN" ] && kill -9 $PLAN 2>/dev/null
  [ $UP = 1 ] && return
  down
  exit 1
}

up() {
  FC=$(awk "BEGIN{printf \"%.0f\", ${FPV_FC:-2437e6}}")
  GAIN=${FPV_VSPA_GAIN:-20}; ANT=${FPV_VSPA_ANTENNA:-embedded}; LPF=${FPV_VSPA_RXLPF:-40}; CARD=${FPV_TX_CARD:-}; OWNER=${FPV_OWNER:-fpv}
  SRC=$HERE/fpv-img-rx.eld; TXOPT=""
  if [ -n "$CARD" ]; then
    SRC=$HERE/fpv-img.eld; TXOPT=--tx
    [ -f "$CARD" ] || die "no TX card $CARD"
    grep -qE "^TX_ALLOWED=['\"]?1['\"]?[[:space:]]*$" $BOARDCONF 2>/dev/null || die "TX test: board.conf does not say TX_ALLOWED=1"
  fi
  [ -f "$SRC" ] || die "no image $SRC"
  [ -f "$HERE/fpv_vspa.ko" ] || die "no helper module $HERE/fpv_vspa.ko"
  [ -x "$FPVRXD" ] || die "no fpvrxd at $FPVRXD"
  [ -f $QEC ] || die "no $QEC (needed to restore)"
  mod la9310rfnm || die "RFNM driver not loaded"
  mod hdz_vspa && die "the HDZ-B image is in use (hdz_vspa loaded)"
  [ "$OWNER" = any ] || {
    # while appd starts the unit the lease may still be in transition: then "to" is the coming owner
    o=$(curl -s -m 3 http://127.0.0.1:7683/api/v1/state | python3 -c 'import json,sys
r = json.load(sys.stdin)["radio"]
print((r.get("transition") or {}).get("to") or r.get("owner") or "nobody")' 2>/dev/null)
    [ "$o" = "$OWNER" ] || die "the radio belongs to '${o:-unknown}', not to $OWNER"
  }
  if [ -f $STATE ]; then step "cleaning up an earlier run"; down || exit 1; fi
  mod fpv_vspa && die "fpv_vspa is loaded, but not by this script: somebody else runs an fpv image"
  UP=0
  trap up_exit EXIT
  trap 'exit 1' INT TERM
  : > $STATE

  if mod rfnm_qec; then step "IQ correction out"; did qec; rmmod rfnm_qec || die "rmmod rfnm_qec failed"; fi
  did helper
  insmod $HERE/fpv_vspa.ko || die "insmod fpv_vspa.ko failed"
  # Registry entries are keyed by file name and stay until reboot; of equal rank the first one wins. So
  # both builds go through one file of our own, and any other caps-10 image registered since boot is refused.
  mkdir -p $FW/rfnm/fpv
  cp "$SRC" $E && w $SLOT $S/vspa_register || die "registering the image failed"
  [ "$(grep ' caps 10 ' $S/vspa_registry | sed 's/.*csum \([0-9a-f]*\).*/\1/' | sort -u | wc -l)" = 1 ] ||
    die "another image with caps 10 is registered: reboot first"

  step "clock plan"
  plan || exit 1
  good=0
  for t in 1 2 3; do
    step "loading the VSPA image (try $t)"
    mark swap$t
    did swap
    # A refused swap (EBUSY) logs its own "standing down" 1 s later. Let it pass and set a new marker, or the wait below
    # takes it for the edge of the good swap and TX comes on too early.
    for k in 1 2 3 4 5 6; do
      w 1 $F/swap_in 2>/dev/null && break
      wait_log "standing down" 30; sleep 0.5; mark swap$t.$k
    done
    if status_has "running_has_10 1" && $IMG verify $E | grep -q "MATCH; probe magic [0-9a-f]* OK"; then good=1; break; fi
    # a swap over a live core damages the image's tables; after a clean swap_back the core is idle and the next is good. If it does not come out, a new stock session resets the chip.
    if swap_back; then
      sleep 2
    else
      plan || exit 1
      status_has "running_has_10 0" || die "the damaged image does not come out again"
    fi
  done
  [ $good = 1 ] || die "the image never loaded intact"
  wait_log "standing down" 80      # this edge parks every TX channel: TX RF only after it
  sleep 0.5
  did rx
  w on $R/enable; w $LPF $R/rfic_lpf_bw; w 1 $R/apply
  if [ -n "$CARD" ]; then
    step "transmitter on (test card)"
    did tx
    w off $T/enable; w 1 $T/apply; w sma_a $T/path; w $FC $T/freq; w 0 $T/power; w 20 $T/rfic_lpf_bw; w on $T/enable
    [ "$(cat $T/power)" = 0 ] || die "tx0 power index is not 0"
    w 1 $T/apply
  fi
  step "starting the receiver"
  $IMG prep $E ${CARD:+--card "$CARD"} | grep -q "^ring:" || die "ring setup failed"
  $IMG start $E $TXOPT --iqswap --quiet > /dev/null || die "start failed"
  UP=1
  step "running"
}

case "${1:-}" in
  up|down) exec 9> $RUN/fpv_vspa.lock; flock -w 90 9 || die "another fpv_vspa.sh is still running" ;;
esac
case "${1:-}" in
  up) UP=1; up ;;
  down) FC=2437000000; GAIN=20; ANT=${FPV_VSPA_ANTENNA:-embedded}; trap : INT TERM; down ;;
  status) if [ -f $STATE ]; then echo "up: $(tr '\n' ' ' < $STATE)"; else echo "down"; fi; cat $F/status 2>/dev/null; true ;;
  *) echo "usage: fpv_vspa.sh up|down|status" >&2; exit 2 ;;
esac
