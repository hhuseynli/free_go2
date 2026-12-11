"""
Office gesture allow-list for Go2 B (NEO-T-37). Pure policy, no SDK import, so it is testable
without the robot.

Rules:
  - Only names in POSTURE, OFFICE or DEMO can ever reach SportClient. Everything else is refused
    in code, not only hidden in the panel. BLOCKED lists the dangerous ones by name so the
    refusal message is explicit (flips, jumps, handstand, free/agile modes).
  - All actions only from MANUAL (same rule app.py already had).
  - DEMO actions (dances) are off unless the app was started with --demo-gestures AND the
    request carries confirm=true (the panel asks first).
  - If the installed unitree_sdk2py has no method for a name (older SDK, or firmware without
    that action), call_action returns NO_METHOD instead of crashing.

SportClient API IDs for reference (unitree_sdk2_python go2/sport/sport_api.py):
  Sit 1009, RiseSit 1010, Hello 1016, Stretch 1017, Content 1020, Dance1 1022, Dance2 1023,
  Heart 1036.
"""

# name used by the panel and API  ->  SportClient method name
POSTURE = {
    "standup": "StandUp",
    "standdown": "StandDown",
    "balancestand": "BalanceStand",
    "recovery": "RecoveryStand",
}
OFFICE = {
    "hello": "Hello",
    "stretch": "Stretch",
    "heart": "Heart",
    "content": "Content",
    "sit": "Sit",
    "risesit": "RiseSit",
}
DEMO = {
    "dance1": "Dance1",
    "dance2": "Dance2",
}
BLOCKED = {
    "frontflip", "backflip", "leftflip", "frontjump", "frontpounce", "handstand",
    "freewalk", "freebound", "freejump", "freeavoid", "walkupright", "crossstep",
    "scrape", "moonwalk", "bound",
}

UNKNOWN = -1     # not on any list, or blocked
NO_METHOD = -2   # allowed, but the installed SDK has no such method


def method_name(name):
    """SportClient method for an allowed name, else None."""
    name = (name or "").lower()
    if name in BLOCKED:
        return None
    return POSTURE.get(name) or OFFICE.get(name) or DEMO.get(name)


def check(name, mode, demo_enabled=False, confirmed=False):
    """
    Decide whether an action request may be sent. Returns (ok, error_message).
    Does not look at dry-run: app.py handles that after this check passes.
    """
    key = (name or "").lower()
    if key in BLOCKED:
        return False, f"'{name}' is blocked in the office"
    if method_name(key) is None:
        return False, f"unknown action '{name}'"
    if mode != "MANUAL":
        return False, "Switch to MANUAL first"
    if key in DEMO:
        if not demo_enabled:
            return False, "demo gestures are off (start with --demo-gestures)"
        if not confirmed:
            return False, "demo gesture needs confirmation"
    return True, ""


def call_action(sport, name):
    """Call the SportClient method for an allowed name. Returns the SDK code or UNKNOWN/NO_METHOD."""
    meth = method_name(name)
    if meth is None:
        return UNKNOWN
    fn = getattr(sport, meth, None)
    if fn is None:
        return NO_METHOD
    return fn()


def panel_list(demo_enabled=False):
    """Names the panel may show, in display order."""
    names = list(POSTURE) + list(OFFICE)
    if demo_enabled:
        names += list(DEMO)
    return names
