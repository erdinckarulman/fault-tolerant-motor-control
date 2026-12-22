"""
A08 shared code for Device 1 and Device 2: link constants, UDP/JSON link,
packet error counter, device status and settings file.

Self-test (no hardware needed): python3 a08_common.py
"""
import json
import os
import shutil
import socket
import time

# ---------------- Wi-Fi link (A08-LINK) ----------------
D1_IP, D2_IP = "10.0.8.1", "10.0.8.2"
D1_PORT, D2_PORT = 5005, 5006   # each device listens on its own port
CYCLE_S = 0.05                  # 50 ms cycle on both devices
LINK_OK_S = 0.5                 # no data for 0,5 s -> link not OK (flowchart v3.4)
LINK_FAULT_S = 10.0             # no data for 10 s -> link fault
CONNECT_ATTEMPTS = 30           # start-up: 30 attempts x 1 s
BUILD = "v0.8-2026-12-21"


class Link:
    """One UDP socket per device; messages are JSON objects."""

    def __init__(self, my_port, peer):
        self.peer = peer
        self.bad_frames = 0
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        # no SO_REUSEADDR: a second copy of the program must fail here, not share the port (two copies, 14.12.2026)
        self.sock.bind(("0.0.0.0", my_port))
        self.sock.setblocking(False)

    def send(self, msg):
        try:
            self.sock.sendto(json.dumps(msg, separators=(",", ":")).encode(), self.peer)
        except OSError:
            pass                        # link down: the link supervision of the caller reacts

    def receive(self):
        """All messages waiting in the socket (empty list if none)."""
        msgs = []
        while True:
            try:
                data = self.sock.recv(2048)
            except OSError:             # BlockingIOError = nothing left to read
                return msgs
            try:
                msg = json.loads(data)
            except ValueError:
                msg = None
            if isinstance(msg, dict):
                msgs.append(msg)
            else:
                self.bad_frames += 1


class SeqCounter:
    """Packet errors from the sender's seq: lost, duplicate or out-of-order frames."""

    def __init__(self):
        self.last = None
        self.errors = 0

    def check(self, seq):
        """True if the frame is new and should be used."""
        if self.last is None or seq == 0 or seq < self.last - 100:
            self.last = seq             # first frame or peer restarted (seq starts at 0 again)
            return True
        if seq > self.last:
            self.errors += seq - self.last - 1
            self.last = seq
            return True
        self.errors += 1                # duplicate or older than the last one
        return False


_cpu_prev = None
_total = {"file": os.path.expanduser("~/.a08_uptime.json"), "before": None, "boot": None, "saved": 0.0}


def total_uptime(session_s):
    """Uptime summed over all sessions (boots). File: {"boot", "before", "last"}; saved at most once a minute."""
    t = _total
    boot = int(time.time() - session_s) // 10      # boot time in 10 s steps (stable against rounding)
    if t["before"] is None:
        try:
            with open(t["file"]) as f:
                d = json.load(f)
            t["before"] = d["before"] if d["boot"] == boot else d["before"] + d["last"]
        except (OSError, ValueError, KeyError):
            t["before"] = 0.0
        t["boot"] = boot
    if time.monotonic() - t["saved"] > 60 or t["saved"] == 0.0:
        t["saved"] = time.monotonic()
        try:
            with open(t["file"], "w") as f:
                json.dump({"boot": t["boot"], "before": t["before"], "last": session_s}, f)
        except OSError:
            pass
    return int(t["before"] + session_s)


def read_status():
    """CPU and RAM in %, temperature in degC, disk in %, uptime (session and total) in s, build ID."""
    global _cpu_prev
    with open("/proc/stat") as f:
        vals = [int(x) for x in f.readline().split()[1:]]
    idle, total = vals[3] + vals[4], sum(vals)
    cpu = 0.0
    if _cpu_prev and total > _cpu_prev[1]:
        cpu = 100.0 * (1.0 - (idle - _cpu_prev[0]) / (total - _cpu_prev[1]))
    _cpu_prev = (idle, total)
    mem = {}
    with open("/proc/meminfo") as f:
        for line in f:
            key, val = line.split(":", 1)
            mem[key] = int(val.split()[0])
    try:
        with open("/sys/class/thermal/thermal_zone0/temp") as f:
            temp = int(f.read()) / 1000.0
    except OSError:
        temp = None
    du = shutil.disk_usage("/")
    with open("/proc/uptime") as f:
        uptime = float(f.read().split()[0])
    return {
        "cpu": round(cpu, 1),
        "ram": round(100.0 * (1.0 - mem["MemAvailable"] / mem["MemTotal"]), 1),
        "temp": temp,
        "disk_free_gb": round(du.free / 1e9, 2),
        "uptime": int(uptime),
        "uptime_total": total_uptime(uptime),
        "build": BUILD,
    }


def log_error(msg, path="~/a08_data/a08_errors.log"):
    """Fault event: printed and always appended to the error log (also while CSV logging is off)."""
    print(msg, flush=True)
    path = os.path.expanduser(path)
    try:
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "a") as f:
            f.write(time.strftime("%Y-%m-%d %H:%M:%S  ") + msg + "\n")
    except OSError:
        pass                            # a full or read-only card must not stop the motor control


def load_settings(path, defaults):
    """Defaults updated with the JSON file; defaults only if the file is missing."""
    settings = dict(defaults)
    path = os.path.expanduser(path)
    try:
        with open(path) as f:
            settings.update(json.load(f))   # a broken file raises: better than wrong calibration
    except FileNotFoundError:
        print(f"settings: {path} not found, using defaults")
    return settings


if __name__ == "__main__":
    c = SeqCounter()
    assert c.check(0) and c.check(1) and c.errors == 0
    assert c.check(4) and c.errors == 2          # 2 and 3 lost
    assert not c.check(3) and c.errors == 3      # out of order
    assert not c.check(4) and c.errors == 4      # duplicate
    assert c.check(0) and c.last == 0            # peer restarted
    print("a08_common self-test OK")
