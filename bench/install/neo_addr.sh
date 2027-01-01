# neo_addr.sh: prints the address at which Neo answers now. His ssh key is checked, so it is never another machine.
for a in ${NEO:?his address} 192.168.123.18; do
  timeout 6 ssh -o BatchMode=yes -o ConnectTimeout=3 -o HostKeyAlias=${NEO:?his address} unitree@$a true 2>/dev/null && { echo $a; exit 0; }
done; echo "Neo does not answer" >&2; exit 1
