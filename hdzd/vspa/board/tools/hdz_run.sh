#!/bin/sh
# SPDX-License-Identifier: MPL-2.0
#
# hdz_run.sh: one HDZ-B VSPA image run on the board, start to restore. Run ON THE BOARD as root.
#
#   usage: hdz_run.sh SECONDS TAG [LOOP.cs16 [POWER]]
#     SECONDS   record time of `hdz_img.py run`
#     TAG       name for the dmesg marker and the output files ($HDZ_OUT/TAG.*)
#     LOOP      TX loop for card 0 (format: hdz_img.py TX_FMT); omitted = RX-only (no TX RF, no comparator 11)
#     POWER     rfnm_primary/tx0 power index, default 0 (~ -4 dBm conducted, P ~ power - 4 dBm);
#               refused above 4 (hard limit 0 dBm conducted)
#   env: FC (2442000000), ANT (RX path of card 1: embedded | sma_a), GAIN (RX card 1, 20), RX_LPF (40 MHz), TX_LPF (30 MHz), INJECT (T_HI:T_LO:F:P0, TRACK
#        without ACQ), HOSTACQ (default on for an eld without ACQ and without INJECT: start RUN (state ACQ), then
#        `hdz_img.py hostacq` = raw dump -> $D/hdz_acqdump -> runtime inject + taps, then the records; HOSTACQ_OPT
#        extra hostacq options, e.g. "--lat 400 --samples 480000"; $D/hdz_acqdump = tools/hdz_acqdump,
#        board build), STARTOPT (extra `hdz_img.py run` options, e.g. "--iqswap"), HDZ_CLOCK ($HDZ_DIR/hdz_clock),
#        HDR=1 (per-symbol headers -> TAG.live/hdr.bin), REACQ=1 (re-acquire on lock loss), JPEG_EVERY (60), LATEST_EVERY (30),
#        HDZ_DIR (folder of this script), HDZ_OUT ($HDZ_DIR/out), LEASE=0 (appd already holds the radio lease: do not touch it)
#
# Clock plan: an RX-only librfnm session at 6.75 MS/s on card 1 (DCS 108 MHz, rx_dcs 1 -> ADC 54 MSps; the DAC stays at
# the boot default DCS/2 = 54 MSps) is opened by hdz_clock (src/clock_session.cpp) and killed
# with kill -9 (no teardown apply). librfnm then left the card-1 RX LPF at suggested_lpf_bw(6.75 MS/s) ~ 13 MHz, which
# cuts HDZ-B (23.4 MHz occupied): it is widened to RX_LPF through /sys/kernel/rfnm_secondary/rx0 BEFORE the swap.
# The script stops before the swap unless dmesg shows the reclock to 108000 kHz (or a previous one) and an applied
# stream word with rx <0 0 1 0> dcs 1, and refuses to go on if the LPF apply produced a new stream word.
#
# Leaves: image parked and swapped back (apm-stock), TX RF off, rfnm_qec re-inserted with the parameters it had,
# hdz_vspa removed, radio lease free.
set -u
[ "${1:-}" = restore ] && set -- 0 restore      # `hdz_run.sh restore`: only the restore step (after a kill -9)
SEC=${1:?usage: hdz_run.sh SECONDS TAG [LOOP.cs16 [POWER]]}; TAG=${2:?TAG}; LOOP=${3:-}; POWER=${4:-0}
ANT=${ANT:-embedded}; FC=${FC:-2442000000}; GAIN=${GAIN:-20}; RX_LPF=${RX_LPF:-40}; TX_LPF=${TX_LPF:-30}
D=${HDZ_DIR:-$(cd "$(dirname "$0")" && pwd)}; O=${HDZ_OUT:-$D/out}; mkdir -p $O
S=/sys/bus/pci/devices/0000:01:00.0/la9310sysfs; F=/sys/kernel/hdz_vspa
# Originals live in $D/elds; /lib/firmware/rfnm/hdz/ holds only registry slot copies (see "registry" below).
E=$D/elds/hdz-img.eld; [ -z "$LOOP" ] && E=$D/elds/hdz-img-rx.eld
P="python3 $D/hdz_img.py"; T=/sys/kernel/rfnm_primary/tx0; R=/sys/kernel/rfnm_secondary/rx0
HDZ_CLOCK=${HDZ_CLOCK:-$D/hdz_clock}
log() { echo "[hdz_run $(date +%T)] $*"; }
die() { log "STOP: $*"; exit 1; }

case "$ANT" in embedded|sma_a) ;; *) die "ANT must be embedded or sma_a";; esac
case "$POWER" in ''|*[!0-9]*) die "POWER must be an index 0..4";; esac
[ "$POWER" -le 4 ] || die "POWER $POWER > 4: above the 0 dBm conducted hard limit"
[ "$TX_LPF" -ge 25 ] || die "TX_LPF $TX_LPF < 25 MHz cuts HDZ-B"
[ -f "$E" ] || die "no $E"
HOSTACQ=${HOSTACQ:-0}
if ! python3 $D/hdz_img.py addr $E | grep -q "^ACQ *built in"; then
  if [ -z "${INJECT:-}" ]; then
    HOSTACQ=1
    [ -x $D/hdz_acqdump ] || die "$E has no ACQ: needs INJECT=T_HI:T_LO:F:P0 or $D/hdz_acqdump (host-assisted ACQ)"
  fi
fi
[ -z "$LOOP" ] || [ -f "$LOOP" ] || die "no TX loop $LOOP"
[ -x "$HDZ_CLOCK" ] || die "no hdz_clock at $HDZ_CLOCK"

# ---- restore: runs on every exit after this point (park first: a running core cannot be swapped back) ----
QPARAMS=""; Q=""; SWAPPED=0
restore() {
  set +e
  log "restore"
  if [ $SWAPPED = 1 ]; then
    $P park $E 2>&1 | grep -E "^PARKED|^NOT PARKED|refus|gate" ; true
    $P park $E --force 2>/dev/null | grep -E "^PARKED|^NOT PARKED" ; true   # no-op if already parked
  fi
  echo off > $T/enable; echo 1 > $T/apply; log "TX RF off (enable $(cat $T/enable))"
  if [ $SWAPPED = 1 ]; then echo 1 > $F/swap_back; log "swap_back rc=$? ($(cat $F/status))"; fi
  # reload exactly as /rfnm/scripts/load_drivers does (NOT a `find` hit: that picked /rfnm/kernel/bak-pre39/, an old
  # backup, on 2026-12-20; and the read-back parameters are not insmod-able: `model` has spaces, tx_write is write-only)
  if [ -n "$Q" ] && ! lsmod | grep -q '^rfnm_qec'; then
    QM=$(grep -Ex 'init_eps_q20=-?[0-9]+ init_phi_q20=-?[0-9]+ init_tau_q20=-?[0-9]+' /rfnm/calib/rfnm_qec.model 2>/dev/null)
    insmod /rfnm/kernel/rfnm_qec.ko $QM || { [ -n "$QM" ] && insmod /rfnm/kernel/rfnm_qec.ko; }
    log "insmod /rfnm/kernel/rfnm_qec.ko $QM rc=$?"
  fi
  lsmod | grep -q '^hdz_vspa' && { rmmod hdz_vspa; log "rmmod hdz_vspa rc=$?"; }
  [ "${LEASE:-1}" = 0 ] || { curl -s -X POST -d '{"owner":"none"}' 127.0.0.1:7683/api/v1/radio; echo; }
  log "dmesg tail:"; dmesg | sed -n "/HDZ-$TAG/,\$p" | grep -E "BOOTED|hdz_vspa|swap|rfnm_qec|reclock|stream: -> applied" | tail -12
}
if [ "$TAG" = restore ]; then
  LEASE=0; lsmod | grep -q '^hdz_vspa' || { lsmod | grep -q '^rfnm_qec' && exit 0; }
  Q=/rfnm/kernel/rfnm_qec.ko; grep -q "running_has_20 1" $F/status 2>/dev/null && SWAPPED=1; E=/lib/firmware/rfnm/hdz/hdz-run.eld; restore; exit 0
fi
trap restore EXIT
trap 'exit 1' INT TERM

# ---- 1. radio free, rfnm_qec out (parameters noted), helper in, image registered ----
[ "${LEASE:-1}" = 0 ] || { curl -s -X POST -d '{"owner":"none"}' 127.0.0.1:7683/api/v1/radio; echo; sleep 2; }
log "radio owner after release: $(curl -s 127.0.0.1:7683/api/v1/radio)"
Q=/rfnm/kernel/rfnm_qec.ko; [ -f $Q ] || die "no $Q"
if lsmod | grep -q '^rfnm_qec'; then
  for p in /sys/module/rfnm_qec/parameters/*; do [ -r "$p" ] && QPARAMS="$QPARAMS $(basename $p)=$(cat $p 2>/dev/null)"; done   # record only
  echo "$Q$QPARAMS" > $O/$TAG.qec_params
  rmmod rfnm_qec || die "rmmod rfnm_qec failed"
  log "rfnm_qec out (was: $Q$QPARAMS)"
fi
lsmod | grep -q '^rfnm_qec' && die "rfnm_qec still loaded"
lsmod | grep -q '^hdz_vspa' || insmod $D/hdz_vspa.ko || die "insmod hdz_vspa.ko"
# Registry: entries are keyed by firmware file name and stay until reboot; for caps 0x20 the tie-break is rank, then
# registration ORDER, so after an RX-only run (hdz-img-rx registered first) a later TX run booted hdz-img-rx
# (2026-12-20, verify 216 words / 6 words differ). Fix: every caps-20 entry of rfnm/hdz gets a copy of $E and is
# re-registered (same name = blob replaced in place), plus the slot hdz-run.eld on a fresh boot.
mkdir -p /lib/firmware/rfnm/hdz
# The registry shows the image's stamped NAME, not its file name (a slot file overwritten with another image keeps
# its file name but shows the new stamp), so go by file: every rfnm/hdz/*.eld gets the bytes of $E and is re-registered.
for n in $(ls /lib/firmware/rfnm/hdz/ 2>/dev/null | sed -n 's/\.eld$//p') hdz-run; do
  cp $E /lib/firmware/rfnm/hdz/$n.eld && echo rfnm/hdz/$n.eld > $S/vspa_register || die "register $n"
done
for n in $(awk '/ caps 20 /{for(i=1;i<NF;i++) if($(i+1)=="abi") print $i}' $S/vspa_registry); do
  case "$n" in hdz-*) ;; *) die "foreign caps-20 image '$n' in the registry";; esac
done
[ "$(grep ' caps 20 ' $S/vspa_registry | awk '{print $NF}' | sort -u | wc -l)" = 1 ] || die "caps-20 registry entries differ: $(grep ' caps 20 ' $S/vspa_registry | tr '\n' '|')"
E=/lib/firmware/rfnm/hdz/hdz-run.eld        # verify/prep/run against the slot copy (same bytes)
log "registry: $(grep ' caps 20 ' $S/vspa_registry | tr '\n' '|')"
echo "HDZ-$TAG" > /dev/kmsg

# ---- 2. clock plan: RX-only 6.75 MS/s on card 1, then kill -9 ----
# NEVER open RX on card 0 or any TX in a librfnm session here: a session with TX and RX both on card 0 reset the
# board (watchdog). The image's TX on card 0 is driven only through sysfs tx0 + the VSPA, below.
$HDZ_CLOCK --fs 6.75e6 --fc $FC --gain $GAIN --antenna $ANT --rx-channel 1 \
  > /dev/null 2> $O/$TAG.plan.err < /dev/null & PID=$!
sleep 7
M=$(dmesg | sed -n "/HDZ-$TAG/,\$p")
ST=$(echo "$M" | grep "stream: -> applied" | tail -1)
RC=$(echo "$M" | grep "reclocking dcs" | tail -1)
[ -n "$RC" ] || RC=$(dmesg | grep "reclocking dcs" | tail -1)          # no reclock now: DCS already 108 before
kill -9 $PID 2>/dev/null; wait $PID 2>/dev/null
log "plan: $RC"
log "plan: $(echo "$ST" | cut -c1-160)"
echo "$RC" | grep -q "to 108000 kHz" || die "DCS is not 108000 kHz (last reclock: '${RC:-none}')"
echo "$ST" | grep -qE "rx: <0 0 1 0> dcs 1 " || die "stream word is not card 1 with rx_dcs 1 ('$ST')"
echo "$ST" | grep -qE "applied tx <[^>]*1" && die "the librfnm session opened TX ('$ST'): RX on card 1 only"
for i in $(seq 20); do dmesg | sed -n "/HDZ-$TAG/,\$p" | grep -q "rx producer standing down" && break; sleep 0.5; done
dmesg | sed -n "/HDZ-$TAG/,\$p" | grep -q "rx producer standing down" || die "no 'rx producer standing down' after kill -9"
sleep 1

# ---- 3. card-1 RX LPF wide (librfnm left ~13 MHz for 6.75 MS/s), before the swap ----
log "rx0 before: $(for x in enable path freq gain rfic_lpf_bw rfic_dc_i rfic_dc_q adc_id; do printf '%s=%s ' $x $(cat $R/$x 2>/dev/null); done)"
NST=$(dmesg | grep -c "stream: -> applied")
echo $RX_LPF > $R/rfic_lpf_bw
# analog RX DC trim (RFIC), optional: RX_DC=I:Q (with rfnm_qec out the card-1 ADC carries ~ +4170 LSB DC, 2026-12-20)
if [ -n "${RX_DC:-}" ]; then echo ${RX_DC%%:*} > $R/rfic_dc_i; echo ${RX_DC##*:} > $R/rfic_dc_q; fi
echo 1 > $R/apply
sleep 1
log "rx0 after:  $(for x in enable path freq gain rfic_lpf_bw rfic_dc_i rfic_dc_q adc_id; do printf '%s=%s ' $x $(cat $R/$x 2>/dev/null); done)"
[ "$(cat $R/rfic_lpf_bw)" = "$RX_LPF" ] || die "rx0 rfic_lpf_bw did not take $RX_LPF"
[ "$(dmesg | grep -c 'stream: -> applied')" = "$NST" ] || die "the rx0 sysfs apply sent a stream word (plan may have changed)"

# ---- 4. swap in on the idle core (retry), verify the load-time tables (mandatory) ----
ok=0
for t in 1 2 3; do
  for i in $(seq 20); do $P regs 2>/dev/null | grep -qE "STATUS +[0-9a-f]{5}[13579bdf]" || break; sleep 0.5; done
  for i in 1 2 3 4 5 6 7 8; do
    NR=$(dmesg | sed -n "/HDZ-$TAG/,\$p" | grep -c "rx producer standing down")
    echo 1 > $F/swap_in 2>/dev/null && { log "swap_in ok at try $i"; break; }
    # a refused swap logs its own stand-down ~1 s later: let it pass, else the wait after the good swap takes it for
    # the real edge, TX goes on too early and is parked again
    for j in 1 2 3 4 5 6; do
      sleep 0.5; [ "$(dmesg | sed -n "/HDZ-$TAG/,\$p" | grep -c "rx producer standing down")" -gt "$NR" ] && break
    done
  done
  grep -qE "running_has_(10|20) 1" $F/status || die "SWAP FAILED ($(cat $F/status))"
  SWAPPED=1
  dmesg | sed -n "/HDZ-$TAG/,\$p" | grep "pre-GO regs" | tail -1
  if $P verify $E; then ok=1; break; fi
  log "verify failed (try $t): park --force, swap back, retry"
  $P park $E --force 2>&1 | tail -1; echo 1 > $F/swap_back; SWAPPED=0; sleep 2
done
[ $ok = 1 ] || die "VERIFY NEVER PASSED"
# swap_in restarts the stream state machine; ~1 s later its "rx producer standing down" runs "tx idle park", which
# switches OFF a tx0 enabled before that edge. Wait for that line AFTER the last swap_in.
NSD=$(dmesg | sed -n "/HDZ-$TAG/,\$p" | grep -c "rx producer standing down")
for i in $(seq 10); do
  [ "$(dmesg | sed -n "/HDZ-$TAG/,\$p" | grep -c "rx producer standing down")" -gt "$NSD" ] && break; sleep 0.5
done
log "post-swap stand-down seen: $(dmesg | sed -n "/HDZ-$TAG/,\$p" | grep -c 'rx producer standing down') (before wait $NSD)"
$P show $E --n 1 | head -4

# ---- 5. TX RF on card 0 (only with a loop), ring + loop, run ----
TXOPT=""
if [ -n "$LOOP" ]; then
  echo off > $T/enable; echo 1 > $T/apply
  echo sma_a > $T/path; echo ${TX_FC:-$FC} > $T/freq; echo $POWER > $T/power; echo $TX_LPF > $T/rfic_lpf_bw
  echo on > $T/enable; echo 1 > $T/apply
  log "tx0: $(for x in enable path freq power rfic_lpf_bw dac_id; do printf '%s=%s ' $x $(cat $T/$x); done)"
  [ "$(cat $T/power)" -le 4 ] || die "tx0 power reads $(cat $T/power) > 4"
  TXOPT="--tx"
fi
$P prep $E ${LOOP:+--loop $LOOP} ${INJECT:+--inject $INJECT} | tail -3
if [ "$HOSTACQ" = 1 ]; then
  # RUN without INJECT: RX runs, state ACQ, no TRACK; the host acquires from a raw dump and injects at run time.
  # The trap parks on any exit (a running core cannot be swapped back).
  $P start $E $TXOPT ${STARTOPT:-} | grep -E "gate|image:|rx:" || true
  $P hostacq $E --out $O/$TAG.dump.cs16 --taps --acqdump $D/hdz_acqdump ${HOSTACQ_OPT:-} 2>&1 || log "hostacq failed"
  $P show $E --n 3 2>&1 | grep -E " tx:|per s|cycles" || true      # rates: RX MSps, DAC MSps, ccnt MHz
  if [ -x $D/hdz_rxrec ] && [ "${PYREC:-0}" = 0 ]; then
    # C ring reader (live: frame sync + info on every frame, picture every 6th, JPEG every 60th + latest.jpg)
    mkdir -p $O/$TAG.live
    # TRACK state once per second (t_int, f, symbols: timing drift = t_int - t_inject - 1056 x symbols)
    ( i=0; while [ $i -lt $((SEC - 1)) ]; do echo "T $(date +%s.%N)"; $P show $E --n 1 2>&1 | grep -E "rx chain|image:| rx:"; sleep 1; i=$((i + 1)); done ) > $O/$TAG.live/track.log & TPID=$!
    # REACQ=1: stopgap for lock loss (no timing anchor on the VSPA yet): two status lines without lock -> hostacq again
    RPID=; : > $O/$TAG.live/status.log
    if [ "${REACQ:-0}" = 1 ]; then
      ( while sleep 1; do
          [ "$(tail -n 2 $O/$TAG.live/status.log | grep -c 'lock no')" = 2 ] || continue
          echo "REACQ $(date +%T)"
          $P hostacq $E --out $O/$TAG.re.cs16 --taps --acqdump $D/hdz_acqdump ${HOSTACQ_OPT:-} 2>&1 | cut -c1-300
          sleep 4
        done ) > $O/$TAG.live/reacq.log 2>&1 & RPID=$!
    fi
    $D/hdz_rxrec --ring --seconds $SEC --psnr --quiet ${HDR:+--hdr $O/$TAG.live/hdr.bin} --jpeg-every ${JPEG_EVERY:-60} --latest-every ${LATEST_EVERY:-30} --out $O/$TAG.live 2>&1 | tee $O/$TAG.live/status.log | tail -4
    # end the helpers with their children: a hostacq still running must not write to the DSP after the swap back
    KIDS=$(for i in $TPID $RPID; do pgrep -P $i; done)
    kill $TPID $RPID $KIDS 2>/dev/null; wait $TPID $RPID 2>/dev/null
    for i in $KIDS; do for j in 1 2 3 4 5 6 7 8 9 10; do kill -0 $i 2>/dev/null || break; sleep 0.2; done; done
  else
    $P records $E --out $O/$TAG.rec --seconds $SEC 2>&1 | grep -vE "^\s*$"
  fi
  $P stop $E 2>&1 | grep -E "image:|rx chain| tx:|v2:|cycles" || true
  # the live follower laps (Python cannot keep up with ~13.5 MB/s): also take the ring's last <slots> records
  # (8 192 = ~19 frames contiguous) after the stop
  $P records $E --out $O/$TAG.snap.rec --snapshot 2>&1 | tail -1
else
  $P run $E $TXOPT ${INJECT:+--inject-on} ${STARTOPT:-} --out $O/$TAG.rec --seconds $SEC 2>&1 | grep -vE "^\s*$"
fi

# ---- 6. decode on the A53 (records are 528 B back to back) ----
if [ -x $D/hdz_rxrec ]; then
  [ -f $O/$TAG.rec ] && { mkdir -p $O/$TAG.jpg; $D/hdz_rxrec --rec $O/$TAG.rec --psnr --jpeg-every 10 --out $O/$TAG.jpg 2>&1 | tail -1; }
  [ -f $O/$TAG.snap.rec ] && { mkdir -p $O/$TAG.snap.jpg; $D/hdz_rxrec --rec $O/$TAG.snap.rec --psnr --jpeg-every 1 --out $O/$TAG.snap.jpg 2>&1 | tail -1; }
fi
log "done; restore follows"
