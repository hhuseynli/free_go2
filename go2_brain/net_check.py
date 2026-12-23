"""Read-only Jetson network safety check for NEO-T-36 (no robot motion).

WhatsApp alerts (PR #3) need the Jetson online, but the robot network must
stay isolated: Go2 DDS has no authentication (CVE-2026-27509). The intended
setup (Dec 14 research):

- Robot interface (default eth0) static on 192.168.123.x with NO gateway.
- Internet interface (default wlan0) holds the only default route.
- net.ipv4.ip_forward = 0.
- The robot interface is not part of a bridge (no br0 hotspot sharing).

This script only reads `ip -j route`, `ip -j addr`, `ip -j link` and
/proc/sys/net/ipv4/ip_forward. It changes nothing and never talks to the robot.

    python3 net_check.py                       # eth0 robot, wlan0 internet
    python3 net_check.py --robot-iface eth0 --net-iface wlan0
    python3 net_check.py --json

Exit code 0 when every check passes, 1 when any check fails, 2 when
`ip` cannot be run.
"""
import argparse
import ipaddress
import json
import subprocess
import sys
from dataclasses import dataclass, asdict

ROBOT_SUBNET = ipaddress.ip_network("192.168.123.0/24")
FORWARD_PATH = "/proc/sys/net/ipv4/ip_forward"


@dataclass
class Check:
    name: str
    ok: bool
    detail: str

    def __str__(self):
        return "[%s] %s: %s" % ("PASS" if self.ok else "FAIL", self.name, self.detail)


def default_routes(routes):
    return [r for r in routes if r.get("dst") == "default"]


def iface_ipv4(addrs, iface):
    for a in addrs:
        if a.get("ifname") != iface:
            continue
        return [ai["local"] for ai in a.get("addr_info", [])
                if ai.get("family") == "inet" and "local" in ai]
    return None  # interface missing


def check_all(routes, addrs, links, ip_forward, robot_iface="eth0", net_iface="wlan0"):
    """Pure function: takes parsed `ip -j` output, returns a list of Check."""
    out = []

    ips = iface_ipv4(addrs, robot_iface)
    if ips is None:
        out.append(Check("robot iface present", False, "%s not found" % robot_iface))
    else:
        in_subnet = [ip for ip in ips if ipaddress.ip_address(ip) in ROBOT_SUBNET]
        out.append(Check("robot iface on 192.168.123.x", bool(in_subnet),
                         "%s has %s" % (robot_iface, ", ".join(ips) or "no IPv4")))

    defaults = default_routes(routes)
    robot_defaults = [r for r in defaults if r.get("dev") == robot_iface]
    out.append(Check("no default route on robot iface", not robot_defaults,
                     "found via %s" % robot_defaults[0].get("gateway", "?") if robot_defaults
                     else "none on %s" % robot_iface))

    net_defaults = [r for r in defaults if r.get("dev") == net_iface]
    other = [r.get("dev") for r in defaults if r.get("dev") not in (net_iface, robot_iface)]
    if net_defaults and not other:
        detail = "only via %s" % net_iface
    elif not defaults:
        detail = "no default route at all (alerts cannot reach the internet)"
    else:
        detail = "default routes on: %s" % ", ".join(r.get("dev", "?") for r in defaults)
    out.append(Check("default route only via internet iface",
                     bool(net_defaults) and not other and not robot_defaults, detail))

    out.append(Check("ip_forward is 0", ip_forward == 0,
                     "net.ipv4.ip_forward = %s" % ip_forward))

    master = None
    for ln in links:
        if ln.get("ifname") == robot_iface:
            master = ln.get("master")
    out.append(Check("robot iface not bridged", master is None,
                     "master is %s" % master if master else "no bridge master"))
    return out


def _ip_json(*args):
    res = subprocess.run(["ip", "-j", *args], capture_output=True, text=True, check=True)
    return json.loads(res.stdout or "[]")


def read_forward(path=FORWARD_PATH):
    try:
        with open(path) as f:
            return int(f.read().strip())
    except (OSError, ValueError):
        return None


def main(argv=None):
    ap = argparse.ArgumentParser(description="Read-only Jetson network safety check")
    ap.add_argument("--robot-iface", default="eth0")
    ap.add_argument("--net-iface", default="wlan0")
    ap.add_argument("--json", action="store_true")
    a = ap.parse_args(argv)
    try:
        routes, addrs, links = _ip_json("route"), _ip_json("addr"), _ip_json("link")
    except (OSError, subprocess.CalledProcessError, ValueError) as e:
        print("cannot run 'ip -j' (iproute2 missing?): %s" % e)
        return 2
    checks = check_all(routes, addrs, links,
                       read_forward(), a.robot_iface, a.net_iface)
    if a.json:
        print(json.dumps([asdict(c) for c in checks], indent=2))
    else:
        for c in checks:
            print(c)
        print("\nIf UFW is on, DDS needs: sudo ufw allow in on %s from 192.168.123.0/24"
              % a.robot_iface)
    return 0 if all(c.ok for c in checks) else 1


if __name__ == "__main__":
    sys.exit(main())
