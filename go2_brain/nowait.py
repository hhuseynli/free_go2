"""Commands to the Go2 without waiting for its answer. While it does a trick it answers nothing, not even StopMove, until
the trick is over: on 2026-12-23 every Hello, Stretch and Heart held up the control loop for 3 s, and came back as
"code 3104" although the robot did them."""
import threading

TIMEOUT = 3104             # unitree_sdk2py RPC_ERR_CLIENT_API_TIMEOUT: no answer in time. That is not a refusal
WAIT = 0.25                # s: a refusal comes at once


def call(fn, *args, wait=WAIT, log=lambda m: print(m, flush=True), refused=None):
    """Sends it now. The answer if it comes within 'wait' s, otherwise 0; a later refusal is only logged."""
    lock, out, late = threading.Lock(), [], []

    def run():
        try:
            code = fn(*args)
        except Exception as e:  # noqa: BLE001
            code = -1
            print("command failed:", e, flush=True)
        with lock:
            out.append(0 if code == TIMEOUT else code)
            tell = bool(late) and out[0] != 0
        if tell:
            log("The robot refused %s after all (code %s)" % (getattr(fn, "__name__", "a command"), code))
            if refused is not None:
                refused(code)
    th = threading.Thread(target=run, daemon=True)
    th.start()
    th.join(wait)
    with lock:
        if out:
            return out[0]
        late.append(True)
    return 0
