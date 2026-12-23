import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import net_check as nc  # noqa: E402

GOOD_ROUTES = [
    {"dst": "default", "gateway": "10.0.0.1", "dev": "wlan0"},
    {"dst": "10.0.0.0/24", "dev": "wlan0"},
    {"dst": "192.168.123.0/24", "dev": "eth0"},
]
GOOD_ADDRS = [
    {"ifname": "eth0", "addr_info": [{"family": "inet", "local": "192.168.123.18"}]},
    {"ifname": "wlan0", "addr_info": [{"family": "inet", "local": "10.0.0.42"}]},
]
GOOD_LINKS = [{"ifname": "eth0"}, {"ifname": "wlan0"}]


def by_name(checks):
    return {c.name: c for c in checks}


class NetCheckTest(unittest.TestCase):
    def test_good_setup_passes(self):
        checks = nc.check_all(GOOD_ROUTES, GOOD_ADDRS, GOOD_LINKS, 0)
        self.assertTrue(all(c.ok for c in checks), [str(c) for c in checks])

    def test_default_route_on_robot_iface_fails(self):
        routes = GOOD_ROUTES + [{"dst": "default", "gateway": "192.168.123.1", "dev": "eth0"}]
        c = by_name(nc.check_all(routes, GOOD_ADDRS, GOOD_LINKS, 0))
        self.assertFalse(c["no default route on robot iface"].ok)
        self.assertFalse(c["default route only via internet iface"].ok)

    def test_no_default_route_fails_with_hint(self):
        routes = [r for r in GOOD_ROUTES if r["dst"] != "default"]
        c = by_name(nc.check_all(routes, GOOD_ADDRS, GOOD_LINKS, 0))
        self.assertFalse(c["default route only via internet iface"].ok)
        self.assertIn("no default route", c["default route only via internet iface"].detail)

    def test_extra_default_on_other_iface_fails(self):
        routes = GOOD_ROUTES + [{"dst": "default", "gateway": "172.16.0.1", "dev": "usb0"}]
        c = by_name(nc.check_all(routes, GOOD_ADDRS, GOOD_LINKS, 0))
        self.assertFalse(c["default route only via internet iface"].ok)

    def test_ip_forward_on_fails(self):
        c = by_name(nc.check_all(GOOD_ROUTES, GOOD_ADDRS, GOOD_LINKS, 1))
        self.assertFalse(c["ip_forward is 0"].ok)

    def test_ip_forward_unreadable_fails(self):
        c = by_name(nc.check_all(GOOD_ROUTES, GOOD_ADDRS, GOOD_LINKS, None))
        self.assertFalse(c["ip_forward is 0"].ok)

    def test_bridged_robot_iface_fails(self):
        links = [{"ifname": "eth0", "master": "br0"}, {"ifname": "wlan0"}]
        c = by_name(nc.check_all(GOOD_ROUTES, GOOD_ADDRS, links, 0))
        self.assertFalse(c["robot iface not bridged"].ok)

    def test_robot_iface_wrong_subnet_fails(self):
        addrs = [{"ifname": "eth0", "addr_info": [{"family": "inet", "local": "10.1.1.5"}]},
                 GOOD_ADDRS[1]]
        c = by_name(nc.check_all(GOOD_ROUTES, addrs, GOOD_LINKS, 0))
        self.assertFalse(c["robot iface on 192.168.123.x"].ok)

    def test_missing_robot_iface_fails(self):
        c = by_name(nc.check_all(GOOD_ROUTES, GOOD_ADDRS[1:], GOOD_LINKS, 0, robot_iface="eth0"))
        self.assertFalse(c["robot iface present"].ok)

    def test_custom_iface_names(self):
        routes = [{"dst": "default", "gateway": "10.0.0.1", "dev": "wlP1p1s0"}]
        addrs = [{"ifname": "enP8p1s0", "addr_info": [{"family": "inet", "local": "192.168.123.99"}]}]
        checks = nc.check_all(routes, addrs, [], 0, robot_iface="enP8p1s0", net_iface="wlP1p1s0")
        self.assertTrue(all(c.ok for c in checks), [str(c) for c in checks])

    def test_read_forward(self):
        import tempfile
        with tempfile.NamedTemporaryFile("w", delete=False) as f:
            f.write("0\n")
        try:
            self.assertEqual(nc.read_forward(f.name), 0)
        finally:
            os.unlink(f.name)
        self.assertIsNone(nc.read_forward("/nonexistent/ip_forward"))

    def test_main_exit_codes(self):
        data = {"route": GOOD_ROUTES, "addr": GOOD_ADDRS, "link": GOOD_LINKS}
        orig_ip, orig_fwd = nc._ip_json, nc.read_forward
        nc._ip_json = lambda what: data[what]
        try:
            nc.read_forward = lambda: 0
            self.assertEqual(nc.main(["--json"]), 0)
            nc.read_forward = lambda: 1
            self.assertEqual(nc.main([]), 1)

            def boom(what):
                raise FileNotFoundError("ip")
            nc._ip_json = boom
            self.assertEqual(nc.main([]), 2)
        finally:
            nc._ip_json, nc.read_forward = orig_ip, orig_fwd


if __name__ == "__main__":
    unittest.main()
