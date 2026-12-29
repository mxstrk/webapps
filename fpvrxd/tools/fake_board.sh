# SPDX-License-Identifier: MPL-2.0
# Sourced by fpv_vspa.sh through FPV_VSPA_TESTLIB: a pretended board under $B (tools/fpv_vspa_test.sh).
# Files: mods (loaded modules), img (stock|fpv|fpv-bad|hdz), wedged (image does not park), dmesg, trace, owner, dcs.
# Faults: ebusy (the next swap_in is refused), bad_swaps (number of damaged swaps to come), bad_dcs, wedge_on_bad, never_back.
S=$B/sysfs; F=$B/fpv; T=$B/tx0; R=$B/rx0; FW=$B/fw; RUN=$B/run; QEC=$B/rfnm_qec.ko; QMODEL=$B/qec.model; BOARDCONF=$B/board.conf
HERE=$B/app; FPVRXD=$B/app/fake_rxd; IMG="fake_img"
export B
tr_() { echo "$*" >> $B/trace; }
klogw() { echo "[1.0] $*" >> $B/dmesg; }
dmesg() { cat $B/dmesg; }
mark() { MARK="FPV-VSPA-$$-$1"; klogw "$MARK"; }
lsmod() { sed 's/$/ 1 0/' $B/mods; }
curl() { echo "{\"radio\":{\"owner\":\"$(cat $B/owner)\"}}"; }
insmod() { m=$(basename $1 .ko); tr_ "insmod $m $(cat $B/img)"; shift; [ $m = rfnm_qec ] && echo "$*" > $B/qec_args; echo $m >> $B/mods; fake_status; }
rmmod() { tr_ "rmmod $1"; grep -vx $1 $B/mods > $B/mods.n; mv $B/mods.n $B/mods; [ $1 = fpv_vspa ] && rm -f $F/status; true; }
fake_status() {
	case $(cat $B/img) in fpv*) a=1; b=0 ;; *) a=0; b=1 ;; esac
	grep -qx fpv_vspa $B/mods && echo "last x rc 0 us 0 running_has_10 $a running_has_03 $b" > $F/status
	true
}
standdown() {   # 1 s after every swap attempt; that edge parks an enabled transmitter
	(sleep 1; klogw "RFNM: rx producer standing down, no live consumer"
	 if [ "$(cat $T/enable)" = on ]; then echo parked > $T/enable; tr_ "tx idle park"; fi) 9>&- > /dev/null 2>&1 &
}
w() {
	case $2 in
	$F/swap_in)
		tr_ swap_in
		if [ -e $B/ebusy ]; then rm $B/ebusy; standdown; return 1; fi
		n=$(cat $B/bad_swaps)
		if [ $n -gt 0 ]; then echo $((n - 1)) > $B/bad_swaps; echo fpv-bad > $B/img; [ -e $B/wedge_on_bad ] && touch $B/wedged
		else echo fpv > $B/img; fi
		fake_status; standdown ;;
	$F/swap_back)
		if [ -e $B/wedged ] || [ ! -e $B/parked ]; then tr_ "swap_back EBUSY"; return 1; fi
		tr_ swap_back; echo stock > $B/img; rm -f $B/parked; fake_status ;;
	$S/vspa_register) echo "vspa registry[9]: fpv-img abi 1 caps 10 rank 90 x (1 bytes, csum $(md5sum < $FW/$1 | cut -c1-8))" >> $S/vspa_registry ;;
	$T/enable) tr_ "tx $1"; echo "$1" > $2 ;;
	*) echo "$1" > $2 ;;
	esac
}
fake_img() {
	case $1 in
	verify) [ "$(cat $B/img)" = fpv ] && echo "verify: DMEM MATCH; probe magic 50565046 OK" || echo "verify: DMEM 362 WORDS DIFFER; probe magic 0 BAD" ;;
	prep) tr_ "prep"; echo "ring: record format 2" ;;
	start) tr_ "start $*"; touch $B/running
		[ -n "${FAKE_SIM:-}" ] && { $FAKE_SIM 9>&- > /dev/null 2>&1 & echo $! > $B/simpid; }; true ;;
	park) [ -e $B/wedged ] && { echo "NOT PARKED"; return; }
		tr_ park; rm -f $B/running; touch $B/parked; [ -e $B/simpid ] && kill $(cat $B/simpid) 2>/dev/null; rm -f $B/simpid; echo PARKED ;;
	esac
}
