#!/bin/bash
# Once, on Neo: lets the app change his Wi-Fi network. Please read it first, it is short.
#   sudo ./wifi_setup.sh        installs it
#   sudo ./wifi_setup.sh hotspot   the same, and asks for a new password for his own network
#   sudo ./wifi_setup.sh phone     stores NEO-SETUP: open a hotspot with this name and password on a phone, and he joins it when he knows no other network here
#   sudo ./wifi_setup.sh undo   takes it away again (networks that were added stay stored)
#
# It puts two files on the robot:
#   /usr/local/sbin/neo-wifi    a copy of wifi_helper.py that only root can change
#   /etc/sudoers.d/neo-wifi     Neo's user may run exactly these four commands without a password:
#                               neo-wifi check | scan | use | join
#   /etc/systemd/system/neo-hotspot.service, and the network NEO-ROBOT in NetworkManager: when he is in no Wi-Fi for a minute he opens
#                               this one himself. Join it with a phone, open http://10.42.0.1:8080, choose a network under Wi-Fi.
# Neo's program gets no other right. The helper works on wlan0 only: it refuses the cable to his legs (eth0) and every network that is not
# Wi-Fi. A rule for NetworkManager itself (.pkla) would be shorter, but it cannot be limited to wlan0: it would open eth0 too.
set -eu
tool=/usr/local/sbin/neo-wifi; rule=/etc/sudoers.d/neo-wifi; unit=/etc/systemd/system/neo-hotspot.service
hot=/etc/NetworkManager/system-connections/neo-hotspot.nmconnection
[ "$(id -u)" = 0 ] || { echo "Run it with sudo: sudo ./wifi_setup.sh"; exit 1; }
if [ "${1:-}" = undo ]; then
    systemctl disable --now neo-hotspot 2>/dev/null || true
    rm -f "$unit" "$hot" /etc/NetworkManager/system-connections/neo-phone.nmconnection "$rule" "$tool"; systemctl daemon-reload; nmcli connection reload; echo "Taken away. The app can only look at the Wi-Fi now."; exit; fi
[ $# = 0 ] || [ "$*" = hotspot ] || [ "$*" = phone ] || { echo "sudo ./wifi_setup.sh   or   sudo ./wifi_setup.sh hotspot   or   sudo ./wifi_setup.sh phone   or   sudo ./wifi_setup.sh undo"; exit 1; }
user=${SUDO_USER:-}
[[ "$user" =~ ^[a-z_][a-z0-9_-]*$ ]] && [ "$user" != root ] || { echo "Run it with sudo as the user that runs Neo (unitree)"; exit 1; }
cd "$(dirname "$0")"
new=$(mktemp); trap 'rm -f "$new"' EXIT
echo "$user ALL=(root) NOPASSWD: NOLOG_INPUT: NOLOG_OUTPUT: $tool check, $tool scan, $tool use, $tool join" > "$new"
visudo -cqf "$new" || { echo "sudo does not like the rule. Nothing was changed"; exit 1; }
install -o root -g root -m 0755 wifi_helper.py "$tool"
install -o root -g root -m 0440 "$new" "$rule"
sync                                                  # switched off right after this, both files were empty once (2026-12-29)
[ -s "$tool" ] && [ -s "$rule" ] && "$tool" check >/dev/null && echo "Done. $user may change the Wi-Fi network of wlan0 now. Undo: sudo ./wifi_setup.sh undo"
if [ "${1:-}" = phone ]; then
    [ -t 0 ] || { echo "Nobody can type a password here"; exit 1; }
    while :; do
        read -rsp "Choose a password for NEO-SETUP (8 to 63 letters, nothing shows): " a; echo
        read -rsp "Once more: " b; echo
        [ "$a" = "$b" ] || { echo "Not the same"; continue; }
        printf '%s' "$a" | "$tool" phone-setup && break
    done
    sync; echo "NEO-SETUP is stored. Give your phone's hotspot exactly this name and this password."; exit 0
fi
# his own network. Not with the MediaTek adapter he has (mt76x2u, kernel 5.10.104-tegra): the whole Jetson freezes in the second a phone joins, until
# the watchdog starts it again. Measured twice on 2026-12-30, the second time with disable_usb_sg=1. Opening and closing it alone is harmless
drv=$(basename "$(readlink -f /sys/class/net/wlan0/device/driver 2>/dev/null)")
if [ "$drv" = mt76x2u ]; then
    systemctl disable --now neo-hotspot 2>/dev/null || true; sync
    echo "His own network NEO-ROBOT stays off: with this Wi-Fi adapter the robot freezes when a phone joins it"; exit 0
fi
if [ ! -s "$hot" ] || [ "${1:-}" = hotspot ]; then
    [ -t 0 ] || { echo "His own network: not set up, nobody can type a password here"; exit 0; }
    command -v dnsmasq >/dev/null || { echo "His own network: not set up, dnsmasq is missing (sudo apt install dnsmasq-base)"; exit 1; }
    while :; do
        read -rsp "Choose a password for his own network NEO-ROBOT (8 to 63 letters, nothing shows): " a; echo
        read -rsp "Once more: " b; echo
        [ "$a" = "$b" ] || { echo "Not the same"; continue; }
        printf '%s' "$a" | "$tool" hotspot-setup && break
    done
    unset a b
fi
cat > "$unit" <<END
[Unit]
Description=Neo opens his own Wi-Fi when he is in no other one
After=NetworkManager.service

[Service]
ExecStart=$tool hotspot
Restart=always
RestartSec=10

[Install]
WantedBy=multi-user.target
END
systemctl daemon-reload; systemctl enable -q neo-hotspot; systemctl restart neo-hotspot; sync
echo "His own network is ready: without Wi-Fi for a minute he opens NEO-ROBOT. Then open http://10.42.0.1:8080"
