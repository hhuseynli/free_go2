#!/bin/bash
# A certificate of our own, so that the app also runs on https (needed to talk through the phone).   ./make_cert.sh
# Phones warn once, because nobody else vouches for it: open https://<IP>:8443, "Show details", "visit this website".
# The address in it is the present one on the Wi-Fi: run it again when that changes. The key stays on this computer.
cd "$(dirname "$0")"; umask 077
dir=$HOME/cert; ip=$(ip -4 route get 1.1.1.1 2>/dev/null | sed -n 's/.* src \([0-9.]*\).*/\1/p')
[ -n "$ip" ] || ip=$(ip -4 -o addr show wlan0 | sed -n 's/.*inet \([0-9.]*\).*/\1/p')
[ -n "$ip" ] || { echo "no Wi-Fi address"; exit 1; }
mkdir -p "$dir" || exit 1
conf=$(mktemp); printf '[req]\ndistinguished_name=d\nx509_extensions=e\nprompt=no\n[d]\nCN=Neo\n[e]\nsubjectAltName=IP:%s\nextendedKeyUsage=serverAuth\nbasicConstraints=critical,CA:FALSE\n' "$ip" > "$conf"
openssl req -x509 -newkey rsa:2048 -nodes -sha256 -days 820 -config "$conf" -keyout "$dir/neo.key" -out "$dir/neo.crt" 2>/dev/null; ok=$?
rm -f "$conf"; [ $ok = 0 ] || { echo "openssl failed"; exit 1; }
touch showroom.env
grep -q '^TLS_CERT=' showroom.env || printf 'TLS_CERT=%s\nTLS_KEY=%s\n' "$dir/neo.crt" "$dir/neo.key" >> showroom.env
echo "https://$ip:8443 after the next start"
