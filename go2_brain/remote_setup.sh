#!/bin/bash
# Reach Neo over the internet, also from a Wi-Fi that keeps its devices apart (showroom).   Once on the robot:   sudo ./remote_setup.sh
# Installs Tailscale: a private, encrypted network of your own devices. Nothing of Neo is open to the public. Every phone needs the Tailscale app, in the
# same account. Then: http://neo:8080, in every network. The password of the app stays.
#   sudo ./remote_setup.sh undo    takes him out of it and removes it
set -eu
[ "$(id -u)" = 0 ] || { echo "Run it with sudo: sudo ./remote_setup.sh"; exit 1; }
list=/etc/apt/sources.list.d/tailscale.list; key=/usr/share/keyrings/tailscale-archive-keyring.gpg
if [ "${1:-}" = undo ]; then
    tailscale logout 2>/dev/null || true
    apt-get remove -y tailscale; rm -f "$list" "$key"; sync; echo "Taken away."; exit
fi
[ $# = 0 ] || { echo "sudo ./remote_setup.sh   or   sudo ./remote_setup.sh undo"; exit 1; }
. /etc/os-release
[ -c /dev/net/tun ] || modprobe tun || { echo "This kernel has no tun device: stop here, tell Claude"; exit 1; }      # without it all visitors would look like programs on Neo
if ! command -v tailscale >/dev/null; then
    t=$(mktemp -d); trap 'rm -rf "$t"' EXIT
    for f in noarmor.gpg tailscale-keyring.list; do curl -fsS --max-time 60 "https://pkgs.tailscale.com/stable/$ID/$VERSION_CODENAME.$f" -o "$t/$f"; done
    install -m 0644 "$t/noarmor.gpg" "$key"; install -m 0644 "$t/tailscale-keyring.list" "$list"
    apt-get update -o Dir::Etc::sourcelist="$list" -o Dir::Etc::sourceparts=- -o APT::Get::List-Cleanup=0      # only this source: nothing else of his is updated
    apt-get install -y --no-install-recommends tailscale
fi
systemctl enable --now tailscaled
echo; echo "Open the address that comes now in a browser and log in with the account of your phone and PC:"
tailscale up --hostname=neo --accept-dns=false --accept-routes=false      # his own names and ways (to the Go2 computer, 192.168.123.x) stay as they are
sync; echo; echo "Done. His address: http://$(tailscale ip -4):8080   and with MagicDNS http://neo:8080"
