"""Error codes in words, for the alerts in the app. Computes only. An unknown code is shown as its number, never dropped.

GO2: what the Unitree app shows. Table from github.com/legion1581/unitree_webrtc_connect (MIT). The app gets it over its own
connection. We read the motors' part from LowState.motor_state[i].reserve[0]: 0 on a healthy Go2, but that a fault really
shows up there has NOT been seen yet. The number is in the text so that it can be compared with the Unitree app.
RPC: answers to our own commands, names from unitree_sdk2py."""
import heat

SOURCE = {100: "Communication firmware malfunction", 200: "Communication firmware malfunction", 300: "Motor malfunction", 400: "LiDAR malfunction",
          500: "UWB malfunction", 600: "Motion control"}
GO2 = {
    100: {0x1: "DDS message timeout", 0x2: "Distribution switch abnormal", 0x10: "Battery communication error", 0x20: "Remote control communication error",
          0x40: "MCU communication error", 0x80: "Motor communication error"},
    200: {0x1: "Rear left fan jammed", 0x2: "Rear right fan jammed", 0x4: "Front fan jammed"},
    300: {0x1: "Overcurrent", 0x2: "Overvoltage", 0x4: "Driver overheating", 0x8: "Undervoltage", 0x10: "Winding overheating", 0x20: "Encoder abnormal",
          0x100: "Motor communication interrupted"},
    400: {0x1: "Motor speed abnormal", 0x2: "Point cloud data abnormal", 0x4: "Serial port data abnormal", 0x10: "Dirty lens"},
    500: {0x1: "UWB serial port does not open", 0x2: "Robot information not available"},
    600: {0x4: "Overheating protection", 0x8: "Low battery protection"},
}
RPC = {-1: "it refused, or the command failed", 3001: "unknown error", 3102: "could not be sent", 3103: "command not registered", 3104: "no answer in time",
       3105: "answer does not match", 3106: "wrong data", 3107: "no permission to control", 3201: "the robot could not answer", 3202: "internal error in the robot",
       3203: "this robot does not know the command", 3204: "wrong parameter", 3205: "somebody else has control", 3206: "no permission to control",
       3207: "somebody else has control", 4101: "wrong path", 4201: "the robot took too long", 4202: "motion service is not ready"}
CARD = {"exit_blocked": "something is in front of the slot", "unreachable": "it does not answer", "timeout": "it did not finish", "busy": "it is busy",
        "empty": "no cards left", "no_card_out": "a card is stuck", "restarted": "it had no power for a moment"}


def go2(source, code, where=""):
    """One text for each bit that is set."""
    names, out = GO2.get(source, {}), []
    for b in range(max(int(code).bit_length(), 1)):
        bit = 1 << b
        if code & bit:
            out.append("%s %d-%X: %s%s" % (SOURCE.get(source, "Go2 error"), source, bit, names.get(bit, "unknown code"), " (%s)" % where if where else ""))
    return out


def refused(name, code):
    return "He did not do '%s': %s (code %s)" % (name, RPC.get(code, "unknown code"), code)


def active(motors, lidar, battery):
    """-> {kind: text} of what is wrong now. Each may be None: no data."""
    out = {}
    for i, code in enumerate(motors or []):
        for t in go2(300, code, heat.NAMES[i]) if code else ():
            out["motor%d:%s" % (i, t.split(":")[0])] = t
    for t in go2(400, lidar) if lidar else ():
        out["lidar:" + t.split(":")[0]] = t
    if battery and battery[0]:
        out["bat:%s" % battery[0]] = "Battery alarm %s: %s" % (battery[0], battery[1] or "no description")
    return out
