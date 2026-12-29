#!/bin/sh
# SPDX-License-Identifier: MPL-2.0
# install.sh root@BOARD: install or update the app on a board. Run on the PC, in fpvrxd/, after the three builds in
# README.md ("Board build"). Starts nothing. Backs up the GUI's index.html once (index.html.prev-fpv); an existing
# fpv.conf and app.conf are kept.
set -eu
B=${1:?usage: ./install.sh root@BOARD}; A=/rfnm/apps/fpv; W=${WEBROOT:-/rfnm/spectrum/www}
SSH="ssh -o BatchMode=yes -o ConnectTimeout=6"; CP="scp -q -o BatchMode=yes"
VS="vspa/board/tools/fpv_vspa.sh vspa/board/tools/fpv_img.py vspa/helper/fpv_vspa.ko vspa/board/build/fpv-img-rx.eld vspa/board/build/fpv-img.eld"
for f in fpvrxd $VS; do [ -f $f ] || { echo "missing: $f (README.md, Board build)"; exit 1; }; done
[ "$($SSH $B 'systemctl is-active rfnm-fpv' || true)" != active ] || { echo "rfnm-fpv is running: stop it first"; exit 1; }
$SSH $B "mkdir -p $A/vspa"
$CP fpvrxd app.json $B:$A/
$CP daemon/fpv.conf $B:$A/fpv.conf.new
$CP $VS $B:$A/vspa/
$CP daemon/rfnm-fpv.service $B:/etc/systemd/system/
$CP webgui/www/app_fpv.js $B:$W/
V=$(md5sum webgui/www/app_fpv.js | cut -c1-8)
$SSH $B "set -e
[ -e $A/fpv.conf ] || cp $A/fpv.conf.new $A/fpv.conf
rm $A/fpv.conf.new
chmod +x $A/fpvrxd $A/vspa/fpv_vspa.sh
$A/fpvrxd --gen $A/vspa/card2304.cs16 --seconds 0.08 --fs 23.04e6 --amplitude 0.25
[ -e $W/index.html.prev-fpv ] || cp -p $W/index.html $W/index.html.prev-fpv
if grep -q 'app_fpv.js' $W/index.html; then sed -i 's#app_fpv.js?v=[0-9a-z]*#app_fpv.js?v=$V#' $W/index.html
else sed -i 's#^\(.*<script src=\"apps.js\)#<script src=\"app_fpv.js?v=$V\"></script>\n\1#' $W/index.html; fi
grep -n 'app_fpv.js\|apps.js' $W/index.html
systemctl daemon-reload
curl -s -X POST 127.0.0.1:7683/api/v1/rescan; echo"
