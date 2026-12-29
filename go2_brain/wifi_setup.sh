#!/bin/bash
# Once, on Neo: lets the app change his Wi-Fi network. Please read it first, it is short.
#   sudo ./wifi_setup.sh        installs it
#   sudo ./wifi_setup.sh undo   takes it away again (networks that were added stay stored)
#
# It puts two files on the robot:
#   /usr/local/sbin/neo-wifi    a copy of wifi_helper.py that only root can change
#   /etc/sudoers.d/neo-wifi     Neo's user may run exactly these four commands without a password:
#                               neo-wifi check | scan | use | join
# Neo's program gets no other right. The helper works on wlan0 only: it refuses the cable to his legs (eth0) and every network that is not
# Wi-Fi. A rule for NetworkManager itself (.pkla) would be shorter, but it cannot be limited to wlan0: it would open eth0 too.
set -eu
tool=/usr/local/sbin/neo-wifi; rule=/etc/sudoers.d/neo-wifi
[ "$(id -u)" = 0 ] || { echo "Run it with sudo: sudo ./wifi_setup.sh"; exit 1; }
if [ "${1:-}" = undo ]; then rm -f "$rule" "$tool"; echo "Taken away. The app can only look at the Wi-Fi now."; exit; fi
[ $# = 0 ] || { echo "sudo ./wifi_setup.sh   or   sudo ./wifi_setup.sh undo"; exit 1; }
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
