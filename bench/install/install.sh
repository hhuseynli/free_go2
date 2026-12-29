#!/bin/bash
# install.sh <folder with go2_brain>: only when he lies still; backup, copy, start
set -e; SRC=$1; R=unitree@$(bash "$(dirname "$0")/neo_addr.sh"); [ "$R" != unitree@ ] || exit 1; export RSYNC_RSH="ssh -o BatchMode=yes -o HostKeyAlias=${NEO:?his address}"; SSH="$RSYNC_RSH $R"
[ -f "$SRC/go2_brain/wander.py" ] || { echo "no go2_brain in $SRC"; exit 1; }
$SSH 'python3 -' < "$(dirname "$0")/lying.py" || { echo "NOT lying still: nothing done"; exit 1; }
$SSH 'B=~/backups/pre_sound_$(date +%Y%m%dT%H%M%S); mkdir -p $B/stt && rsync -a --exclude logs --exclude "*.log" --exclude __pycache__ --exclude faces ~/free_go2/go2_brain $B/ && cp ~/neptun/stt/stt_server.py $B/stt/ && cp -r ~/cert $B/cert && chmod 700 $B/cert && echo "backup $B $(du -sh $B | cut -f1)"'
rsync -rc -p --exclude __pycache__ --exclude logs --exclude '*.log' --exclude models --exclude maps --exclude dock --exclude showroom.env --exclude faces --exclude push --exclude work.json --exclude play.json --exclude login.json --exclude wifi_last.json $SRC/go2_brain/ $R:free_go2/go2_brain/
$SSH 'cd ~/free_go2/go2_brain; ./run_showroom.sh stop | tail -2; P=$(pgrep -f "[s]tt_server.py --host 127.0.0.1 --port 8769"); [ -n "$P" ] && kill $P; [ -f ~/cert/neo-ca.crt ] || ./make_cert.sh; sleep 1; timeout 60 ./run_showroom.sh < /dev/null 2>&1 | tail -15'
$SSH sync      # he may be switched off right after
