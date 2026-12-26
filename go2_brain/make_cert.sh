#!/bin/bash
# A certificate of our own, so that the app also runs on https (needed to talk through the phone).   ./make_cert.sh
# Phones: open http://<IP>:8080/setup, the steps are there (install and trust neo-ca.crt once).
# The address in it is the present one on the Wi-Fi: run it again when that changes. The key stays on this computer.
cd "$(dirname "$0")"; umask 077
dir=$HOME/cert; ip=$(ip -4 route get 1.1.1.1 2>/dev/null | sed -n 's/.* src \([0-9.]*\).*/\1/p')
[ -n "$ip" ] || ip=$(ip -4 -o addr show wlan0 | sed -n 's/.*inet \([0-9.]*\).*/\1/p')
[ -n "$ip" ] || { echo "no Wi-Fi address"; exit 1; }
mkdir -p "$dir" || exit 1
t=$(mktemp -d); trap 'rm -rf "$t"' EXIT
# An iPhone only trusts an authority, not a single certificate. Ours may vouch for this one address only, and its key is
# deleted right away: nobody can make another certificate with it.
printf '[req]\ndistinguished_name=d\nx509_extensions=e\nprompt=no\n[d]\nCN=Neo\n[e]\nbasicConstraints=critical,CA:TRUE,pathlen:0\nkeyUsage=critical,keyCertSign\nsubjectKeyIdentifier=hash\nnameConstraints=critical,permitted;IP:%s/255.255.255.255,permitted;DNS:neo.invalid\n' "$ip" > "$t/ca.conf"
printf 'subjectAltName=IP:%s\nextendedKeyUsage=serverAuth\nbasicConstraints=critical,CA:FALSE\nkeyUsage=critical,digitalSignature,keyEncipherment\nauthorityKeyIdentifier=keyid\n' "$ip" > "$t/ext"
openssl req -x509 -newkey rsa:2048 -nodes -sha256 -days 820 -config "$t/ca.conf" -keyout "$t/ca.key" -out "$t/ca.crt" 2>/dev/null &&
openssl req -newkey rsa:2048 -nodes -subj "/CN=Neo robot" -keyout "$t/neo.key" -out "$t/neo.csr" 2>/dev/null &&
openssl x509 -req -sha256 -days 800 -in "$t/neo.csr" -CA "$t/ca.crt" -CAkey "$t/ca.key" -set_serial "0x$(openssl rand -hex 12)" -extfile "$t/ext" -out "$t/neo.crt" 2>/dev/null &&
openssl verify -CAfile "$t/ca.crt" "$t/neo.crt" >/dev/null || { echo "openssl failed"; exit 1; }
cp "$t/neo.key" "$dir/neo.key" && cp "$t/neo.crt" "$dir/neo.crt" && cp "$t/ca.crt" "$dir/neo-ca.crt" || exit 1
touch showroom.env
grep -q '^TLS_CERT=' showroom.env || printf 'TLS_CERT=%s\nTLS_KEY=%s\n' "$dir/neo.crt" "$dir/neo.key" >> showroom.env
echo "https://$ip:8443 after the next start"
