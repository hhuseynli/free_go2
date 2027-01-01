#!/bin/bash
# Neo's app on a normal web address, for every phone, also from a Wi-Fi that keeps its devices apart (showroom). Once on the robot:
#   sudo ./remote_setup.sh try     a random address (https://....trycloudflare.com), new at every start. No account. To try it out
#   sudo ./remote_setup.sh         a fixed address: asks for the token of a tunnel made at Cloudflare, that leads to http://localhost:8080 (needs a domain there)
#   sudo ./remote_setup.sh address shows the random address of now
#   sudo ./remote_setup.sh undo    takes it away
# He only connects outwards. Everybody with the address sees the login page, and only STOP works without the password.
set -eu
[ "$(id -u)" = 0 ] || { echo "Run it with sudo: sudo ./remote_setup.sh"; exit 1; }
unit=/etc/systemd/system/neo-remote.service; bin=/usr/local/bin/cloudflared; key=/etc/neo-remote.token
address() { journalctl -u neo-remote --since "$(systemctl show -p ActiveEnterTimestamp --value neo-remote)" --no-pager | grep -oE "https://[a-z0-9-]+\.trycloudflare\.com" | grep -v "//api\." | tail -1; }
case "${1:-}" in
    undo) systemctl disable --now neo-remote 2>/dev/null || true; rm -f "$unit" "$bin" "$key"; systemctl daemon-reload; sync; echo "Taken away."; exit;;
    address) address; exit;;
    try|"") ;;
    *) echo "sudo ./remote_setup.sh [try|address|undo]"; exit 1;;
esac
dir=$(cd "$(dirname "$0")" && pwd)
[ -s "$dir/login.json" ] || { echo "First choose a password in the app, in his own Wi-Fi"; exit 1; }
# an older program would take everybody from the internet for a program on Neo, without a password
code=$(curl -s -m 5 -o /dev/null -w '%{http_code}' -H "Host: neo.example.com" http://127.0.0.1:8080/api/status || true)
[ "$code" = 401 ] || { echo "The running program does not ask the internet for the password (answer $code). Start the new version first"; exit 1; }
if [ ! -x "$bin" ]; then
    t=$(mktemp); trap 'rm -f "$t"' EXIT
    curl -fL --max-time 300 -o "$t" https://github.com/cloudflare/cloudflared/releases/latest/download/cloudflared-linux-arm64
    chmod 755 "$t"; "$t" --version; install -o root -g root -m 0755 "$t" "$bin"
fi
id neo-remote >/dev/null 2>&1 || useradd --system --no-create-home --shell /usr/sbin/nologin neo-remote
if [ "${1:-}" = try ]; then run="--url http://localhost:8080"; rm -f "$key"
else
    read -rsp "Token of the tunnel (nothing shows): " token; echo; [ ${#token} -gt 50 ] || { echo "That is not a token"; exit 1; }
    (umask 077; printf '%s' "$token" > "$key"); chown neo-remote "$key"; run="run --token-file $key"
fi
cat > "$unit" <<U
[Unit]
Description=Neo's app over the internet (Cloudflare Tunnel)
After=network-online.target
Wants=network-online.target
StartLimitIntervalSec=0
[Service]
User=neo-remote
ExecStart=$bin tunnel --no-autoupdate $run
Restart=always
RestartSec=10
NoNewPrivileges=yes
ProtectSystem=strict
ProtectHome=yes
PrivateTmp=yes
[Install]
WantedBy=multi-user.target
U
systemctl daemon-reload; systemctl enable neo-remote; systemctl restart neo-remote; sync
if [ "${1:-}" != try ]; then sleep 8; systemctl is-active neo-remote; echo "Done. Open the address you chose at Cloudflare"; exit; fi
for i in $(seq 30); do a=$(address || true); [ -n "$a" ] && { echo; echo "His address until the next start: $a"; exit; }; sleep 1; done
echo "No address yet. Look: journalctl -u neo-remote -n 30"; exit 1
