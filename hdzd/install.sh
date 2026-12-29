#!/bin/sh
# SPDX-License-Identifier: MPL-2.0
# install.sh root@BOARD: install or update the app on a board. Run on the PC, in hdzd/, after the three builds in
# README.md ("Build"). Starts nothing. Backs up the GUI's index.html once (index.html.prev-hdz); an existing app.conf
# is kept.
set -eu
B=${1:?usage: ./install.sh root@BOARD}; A=/rfnm/apps/hdz; W=${WEBROOT:-/rfnm/spectrum/www}
SSH="ssh -o BatchMode=yes -o ConnectTimeout=6"; CP="scp -q -o BatchMode=yes"
VS="vspa/board/tools/hdz_run.sh vspa/board/tools/hdz_img.py hdz_clock tools/hdz_rxrec tools/hdz_acqdump tools/hdz_txloop"
for f in $VS vspa/helper/hdz_vspa.ko vspa/board/build/hdz-img.eld; do [ -f $f ] || { echo "missing: $f (README.md, Build)"; exit 1; }; done
[ "$($SSH $B 'systemctl is-active rfnm-hdz' || true)" != active ] || { echo "rfnm-hdz is running: stop it first"; exit 1; }
$SSH $B "mkdir -p $A/vspa/elds"
$CP app.json daemon/hdzd.py $B:$A/
$CP $VS vspa/helper/hdz_vspa.ko $B:$A/vspa/
$CP vspa/board/build/hdz-img.eld $B:$A/vspa/elds/
$CP daemon/rfnm-hdz.service $B:/etc/systemd/system/
$CP webgui/www/app_hdz.js $B:$W/
V=$(md5sum webgui/www/app_hdz.js | cut -c1-8)
$SSH $B "set -e
$A/vspa/hdz_txloop $A/vspa/loop_c.cs16 --conj
[ -e $W/index.html.prev-hdz ] || cp -p $W/index.html $W/index.html.prev-hdz
if grep -q 'app_hdz.js' $W/index.html; then sed -i 's#app_hdz.js?v=[0-9a-z]*#app_hdz.js?v=$V#' $W/index.html
else sed -i 's#^\(.*<script src=\"apps.js\)#<script src=\"app_hdz.js?v=$V\"></script>\n\1#' $W/index.html; fi
grep -n 'app_hdz.js\|apps.js' $W/index.html
systemctl daemon-reload
curl -s -X POST 127.0.0.1:7683/api/v1/rescan; echo"
